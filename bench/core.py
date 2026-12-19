from ctypes import CDLL, POINTER, Structure, byref, c_bool, c_double, c_int, c_uint32
from pathlib import Path


STRATEGIES = {"passthrough": 0, "slip": 1, "coordinated": 2}
WAITING, ACTIVE, DEGRADED = range(3)
ALL_WHEELS = 15
Wheels = c_double * 4


class Calibration(Structure):
    _fields_ = [
        ("sample_period_s", c_double),
        ("radius_m", c_double),
        ("track_m", c_double),
        ("front_axle_m", c_double),
        ("rear_axle_m", c_double),
        ("slip_speed_floor_mps", c_double),
        ("max_wheel_torque_nm", c_double),
        ("torque_slew_nmps", c_double),
        ("slip_target", c_double),
        ("slip_p_nm", c_double),
        ("slip_i_nmps", c_double),
        ("yaw_gain_nm_per_radps", c_double),
        ("yaw_moment_limit_nm", c_double),
        ("reference_mu", c_double),
        ("understeer_factor_s2_m2", c_double),
        ("max_age_s", c_double),
        ("recovery_frames", c_uint32),
    ]


class Frame(Structure):
    _fields_ = [
        ("captured_s", c_double), ("vx_mps", c_double), ("vy_mps", c_double),
        ("yaw_radps", c_double), ("steer_rad", c_double), ("demand_nm", c_double),
        ("wheel_radps", Wheels), ("sequence", c_uint32), ("wheel_valid_mask", c_uint32),
    ]


class Output(Structure):
    _fields_ = [
        ("torque_nm", Wheels), ("slip", Wheels), ("yaw_reference_radps", c_double),
        ("health", c_uint32), ("reject_flags", c_uint32),
    ]


class ControllerState(Structure):
    _fields_ = [
        ("calibration", Calibration),
        ("integral", Wheels), ("prior_torque_nm", Wheels), ("last_sample_s", c_double),
        ("last_sequence", c_uint32), ("healthy_frames", c_uint32), ("has_sample", c_uint32),
        ("health", c_uint32), ("strategy", c_int), ("last_demand_direction", c_int),
    ]


class Core:
    def __init__(self, library: Path):
        self.library = CDLL(str(library.resolve()))
        self.library.cc_init.argtypes = [POINTER(ControllerState), POINTER(Calibration), c_int]
        self.library.cc_init.restype = c_bool
        self.library.cc_step.argtypes = [POINTER(ControllerState), POINTER(Frame), c_double,
                                         POINTER(Output)]
        self.library.cc_step.restype = None
        self.library.cc_yaw_reference.argtypes = [POINTER(Calibration), c_double, c_double]
        self.library.cc_yaw_reference.restype = c_double

    def controller(self, config: dict, strategy: str):
        key_set = {name for name, _ in Calibration._fields_}
        if set(config) != key_set:
            raise ValueError(f"Calibration fields missing or unexpected: {sorted(set(config) ^ key_set)}")
        return Controller(self.library, Calibration(**config), STRATEGIES[strategy])


class Controller:
    def __init__(self, library, calibration, strategy):
        self.calibration = calibration
        self.library = library
        self.state = ControllerState()
        self.frame = Frame()
        self.output = Output()
        if not library.cc_init(byref(self.state), byref(self.calibration), strategy):
            raise ValueError("Controller rejected calibration")

    def step(self, now_s: float) -> Output:
        self.library.cc_step(byref(self.state), byref(self.frame), now_s, byref(self.output))
        return self.output

    def yaw_reference(self, vx: float, steer: float) -> float:
        return self.library.cc_yaw_reference(byref(self.calibration), vx, steer)
