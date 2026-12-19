from ctypes import byref, c_uint8
from math import ceil, floor
from pathlib import Path
from random import Random
import re
import unittest

from bench.core import Frame, Output, Core
from bench.sil_transport import CANFrame, bind_sil


ROOT = Path(__file__).resolve().parents[1]
SIGNAL = re.compile(
    r"SG_ (\w+) : (\d+)\|(\d+)@1([+-]) \(([-0-9.]+),([-0-9.]+)\)"
)


def dbc_contract():
    """Read the subset of the checked-in DBC used by the independent byte oracle."""
    blocks = {}
    current = None
    for line in (ROOT / "configs/chassis_sil.dbc").read_text().splitlines():
        if line.startswith("BO_ "):
            current = int(line.split()[1])
            blocks[current] = {}
        match = SIGNAL.search(line)
        if match:
            name, start, width, sign, factor, offset = match.groups()
            blocks[current][name] = int(start), int(width), sign, float(factor), float(offset)
    return blocks


def dbc_bytes(contract, identifier, values):
    accum = 0
    for label, value in values.items():
        start, width, sign, factor, offset = contract[identifier][label]
        scaled = (value - offset) / factor
        raw = floor(scaled + 0.5) if scaled >= 0 else ceil(scaled - 0.5)
        floor_code = -(2 ** (width - 1)) if sign == "-" else 0
        ceiling_code = 2 ** (width - 1) - 1 if sign == "-" else 2 ** width - 1
        if not floor_code <= raw <= ceiling_code:
            raise ValueError(f"Oracle signal out of range: {label}")
        accum += (raw % (2 ** width)) * (2 ** start)
    return accum.to_bytes(8, byteorder="little")


class DBCConformanceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.codec = bind_sil(Core(ROOT / "build/libchassis.so"))
        cls.contract = dbc_contract()

    def test_encoder_matches_dbc_bytes_on_1024_frames(self):
        rng = Random(899)
        frame = Frame()
        packets = (CANFrame * 3)()
        cmd = CANFrame()
        counter = c_uint8()
        decoded = Output()
        corners = ("FrontLeft", "FrontRight", "RearLeft", "RearRight")
        for index in range(256):
            timestamp = 65310 + 7 * index
            frame.vx_mps = rng.uniform(-4.0, 42.0)
            frame.vy_mps = rng.uniform(-15.0, 15.0)
            frame.yaw_radps = rng.uniform(-3.0, 3.0)
            frame.steer_rad = rng.uniform(-0.56, 0.56)
            frame.demand_nm = rng.uniform(-5000.0, 5000.0)
            frame.wheel_valid_mask = rng.randrange(16)
            for wheel in range(4):
                frame.wheel_radps[wheel] = rng.uniform(-0.9, 254.6)
            self.assertTrue(self.codec.sil_encode_sample(byref(frame), timestamp, index, packets))
            common = {"Counter": index, "CaptureMs16": timestamp % 65536}
            motion = common | {"Vx": frame.vx_mps, "Vy": frame.vy_mps, "YawRate": frame.yaw_radps}
            wheels = common | dict(zip(corners, frame.wheel_radps))
            demand = common | {"Steering": frame.steer_rad, "DriverTorque": frame.demand_nm,
                               "ValidWheelMask": frame.wheel_valid_mask}
            for packet, identifier, values in zip(packets, (1121, 1122, 1123), (motion, wheels, demand)):
                self.assertEqual(packet.id, identifier)
                self.assertEqual(packet.dlc, 8)
                self.assertEqual(bytes(packet.data), dbc_bytes(self.contract, identifier, values))
            output = Output()
            output.health = rng.randrange(3)
            output.reject_flags = rng.randrange(16)
            for wheel in range(4):
                output.torque_nm[wheel] = rng.uniform(-1230.0, 1230.0)
            self.assertTrue(self.codec.sil_encode_torque(byref(output), index, byref(cmd)))
            command_signals = dict(zip(corners, map(int, output.torque_nm))) | {
                "Health": output.health, "RejectFlags": output.reject_flags, "Counter": index,
            }
            self.assertEqual(bytes(cmd.data), dbc_bytes(self.contract, 1124, command_signals))
            self.assertTrue(self.codec.sil_decode_torque(byref(cmd), byref(counter), byref(decoded)))
            self.assertEqual(counter.value, index)
            self.assertEqual(decoded.health, output.health)
            self.assertEqual(decoded.reject_flags, output.reject_flags)
            for observed, intended in zip(decoded.torque_nm, output.torque_nm):
                self.assertEqual(observed, int(intended))


if __name__ == "__main__":
    unittest.main()
