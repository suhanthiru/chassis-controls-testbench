from collections import deque
from ctypes import POINTER, Structure, byref, c_bool, c_uint8, c_uint16, c_uint32, c_uint64
from math import floor

from .core import Frame, Output


EPOCH_MS = 65510
FRAME_TYPES = 3


class CANFrame(Structure):
    _fields_ = [("id", c_uint16), ("dlc", c_uint8), ("data", c_uint8 * 8)]


class Slot(Structure):
    _fields_ = [("sample", Frame), ("captured_ms", c_uint64), ("counter", c_uint8), ("seen", c_uint8)]


class GatewayStats(Structure):
    _fields_ = [(name, c_uint32) for name in (
        "received", "duplicates", "stale", "malformed", "expired_slots", "evicted_slots",
        "published", "incomplete_polls",
    )]


class Gateway(Structure):
    _fields_ = [("slots", Slot * 4), ("last_capture_ms", c_uint64), ("next_sequence", c_uint32),
                ("has_published", c_bool), ("stats", GatewayStats)]


def bind_sil(core):
    codec = core.library
    codec.sil_gateway_init.argtypes = [POINTER(Gateway)]
    codec.sil_gateway_init.restype = None
    codec.sil_encode_sample.argtypes = [POINTER(Frame), c_uint64, c_uint8, POINTER(CANFrame)]
    codec.sil_encode_sample.restype = c_bool
    codec.sil_gateway_receive.argtypes = [POINTER(Gateway), POINTER(CANFrame), c_uint64]
    codec.sil_gateway_receive.restype = c_bool
    codec.sil_gateway_take.argtypes = [POINTER(Gateway), c_uint64, POINTER(Frame)]
    codec.sil_gateway_take.restype = c_bool
    codec.sil_encode_torque.argtypes = [POINTER(Output), c_uint8, POINTER(CANFrame)]
    codec.sil_encode_torque.restype = c_bool
    codec.sil_decode_torque.argtypes = [POINTER(CANFrame), POINTER(c_uint8), POINTER(Output)]
    codec.sil_decode_torque.restype = c_bool
    return codec


def scalar_values(sample):
    return {
        "vx_mps": sample.vx_mps, "vy_mps": sample.vy_mps, "yaw_radps": sample.yaw_radps,
        "steer_rad": sample.steer_rad, "demand_nm": sample.demand_nm, "wheel_radps": tuple(sample.wheel_radps),
    }


class DeterministicCAN:
    """Serialize and reassemble frames in memory at the simulated tick boundary."""

    def __init__(self, core, profile="nominal", start_tick=170, end_tick=192):
        if profile not in ("nominal", "drop_and_late", "bad_length"):
            raise ValueError(f"Unknown transport impairment {profile}")
        self.codec = bind_sil(core)
        self.profile = profile
        self.start_tick = start_tick
        self.end_tick = end_tick
        self.gateway = Gateway()
        self.codec.sil_gateway_init(byref(self.gateway))
        self.frames = (CANFrame * FRAME_TYPES)()
        self.output_frame = CANFrame()
        self.decoded = Output()
        self.counter = c_uint8()
        self.history = deque(maxlen=8)
        self.max_error = {name: 0.0 for name in (
            "vx_mps", "vy_mps", "yaw_radps", "steer_rad", "demand_nm", "wheel_radps", "torque_nm",
        )}
        self.command_frames = 0
        self.injected_ticks = 0
        self.delay_packets = 0

    def receive(self, frame, tick, when):
        source = scalar_values(frame)
        expected_mask = frame.wheel_valid_mask
        now_ms = EPOCH_MS + round(when * 1000)
        captured_ms = EPOCH_MS + floor(frame.captured_s * 1000 + 1e-8)
        if not self.codec.sil_encode_sample(byref(frame), captured_ms, tick & 255, self.frames):
            raise ValueError("Sensor sample exceeds the declared DBC signal range")
        self.history.append(CANFrame.from_buffer_copy(self.frames[1]))
        inject = self.profile != "nominal" and self.start_tick <= tick < self.end_tick

        # Vary delivery order and inject benign duplicates in the synthetic stream.
        order = (2, 0, 1) if tick % 2 == 0 else (1, 2, 0)
        for index in order:
            packet = self.frames[index]
            if inject and index == 1:
                if self.profile == "drop_and_late":
                    if len(self.history) == self.history.maxlen:
                        self.codec.sil_gateway_receive(byref(self.gateway), byref(self.history[0]), now_ms)
                        self.delay_packets += 1
                    continue
                packet.dlc = 7
            self.codec.sil_gateway_receive(byref(self.gateway), byref(packet), now_ms)
            if index == 2 and tick % 19 == 0:
                self.codec.sil_gateway_receive(byref(self.gateway), byref(packet), now_ms)
        if inject:
            self.injected_ticks += 1

        if self.codec.sil_gateway_take(byref(self.gateway), now_ms, byref(frame)):
            frame.captured_s -= EPOCH_MS / 1000.0
            if abs(round(frame.captured_s * 1000) - (captured_ms - EPOCH_MS)) > 0:
                raise RuntimeError("Gateway published the wrong capture group on the synchronous replay")
            if frame.wheel_valid_mask != expected_mask:
                raise RuntimeError("Gateway changed the wheel validity mask")
            received = scalar_values(frame)
            for signal, intended in source.items():
                observed = received[signal]
                if signal == "wheel_radps":
                    error = max(abs(wheels[0] - wheels[1]) for wheels in zip(observed, intended))
                else:
                    error = abs(observed - intended)
                self.max_error[signal] = max(self.max_error[signal], error)
        else:
            frame.wheel_valid_mask = 0
        return inject

    def commands(self, output, tick):
        if (not self.codec.sil_encode_torque(byref(output), tick & 255, byref(self.output_frame))
                or not self.codec.sil_decode_torque(byref(self.output_frame), byref(self.counter),
                                                   byref(self.decoded))):
            raise RuntimeError("Torque command failed its DBC round trip")
        if (self.counter.value != tick & 255 or self.decoded.health != output.health
                or self.decoded.reject_flags != output.reject_flags):
            raise RuntimeError("Torque command status changed in transport")
        self.command_frames += 1
        self.max_error["torque_nm"] = max(self.max_error["torque_nm"], *(
            abs(pair[0] - pair[1]) for pair in zip(output.torque_nm, self.decoded.torque_nm)
        ))
        return tuple(self.decoded.torque_nm)

    def statistics(self):
        return {
            **{f"can_{name}": getattr(self.gateway.stats, name) for name, _ in GatewayStats._fields_},
            **{f"max_can_error_{name}": value for name, value in self.max_error.items()},
            "can_command_frames": self.command_frames,
            "can_injected_ticks": self.injected_ticks,
            "can_late_packets_injected": self.delay_packets,
        }
