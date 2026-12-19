from dataclasses import dataclass
from math import atan2, cos, exp, hypot, sin


GRAVITY = 9.81


@dataclass(frozen=True)
class Vehicle:
    mass_kg: float = 1680.0
    yaw_inertia_kg_m2: float = 2590.0
    wheel_inertia_kg_m2: float = 1.75
    radius_m: float = 0.327
    front_axle_m: float = 1.26
    rear_axle_m: float = 1.54
    track_m: float = 1.60
    slip_speed_floor_mps: float = 2.0
    longitudinal_stiffness_n: float = 28_000.0
    cornering_stiffness_n: float = 43_000.0
    actuator_lag_s: float = 0.028
    drag_n_per_mps2: float = 0.34
    motor_full_speed_radps: float = 140.0
    motor_cutoff_radps: float = 230.0

    def __post_init__(self):
        for value in (self.mass_kg, self.yaw_inertia_kg_m2, self.wheel_inertia_kg_m2,
                      self.radius_m, self.front_axle_m, self.rear_axle_m, self.track_m,
                      self.slip_speed_floor_mps, self.longitudinal_stiffness_n,
                      self.cornering_stiffness_n, self.actuator_lag_s):
            if value <= 0:
                raise ValueError("Physical scales and actuator lag must be positive")
        if not 0 < self.motor_full_speed_radps < self.motor_cutoff_radps:
            raise ValueError("Motor torque roll-off must precede cutoff speed")


@dataclass
class VehicleState:
    vx_mps: float
    vy_mps: float
    yaw_radps: float
    wheel_radps: list[float]
    actual_torque_nm: list[float]


def initial_state(vehicle: Vehicle, speed_mps: float) -> VehicleState:
    return VehicleState(speed_mps, 0.0, 0.0, [speed_mps / vehicle.radius_m] * 4, [0.0] * 4)


def wheel_motion(state: VehicleState, vehicle: Vehicle, wheel: int, steer_rad: float):
    x = vehicle.front_axle_m if wheel < 2 else -vehicle.rear_axle_m
    y = vehicle.track_m / 2 if wheel % 2 == 0 else -vehicle.track_m / 2
    angle = steer_rad if wheel < 2 else 0.0
    cosine, sine = cos(angle), sin(angle)
    local_x = state.vx_mps - state.yaw_radps * y
    local_y = state.vy_mps + state.yaw_radps * x
    return (x, y, cosine, sine,
            cosine * local_x + sine * local_y, -sine * local_x + cosine * local_y)


def slip_ratio(wheel_mps: float, contact_mps: float, floor_mps: float) -> float:
    return (wheel_mps - contact_mps) / max(abs(wheel_mps), abs(contact_mps), floor_mps)


def wheel_slips(state: VehicleState, vehicle: Vehicle, steer_rad: float) -> tuple[float, ...]:
    return tuple(
        slip_ratio(vehicle.radius_m * state.wheel_radps[wheel],
                   wheel_motion(state, vehicle, wheel, steer_rad)[4], vehicle.slip_speed_floor_mps)
        for wheel in range(4)
    )


def static_corner_loads(vehicle: Vehicle) -> tuple[float, ...]:
    wheelbase = vehicle.front_axle_m + vehicle.rear_axle_m
    pair_weight = vehicle.mass_kg * GRAVITY / 2
    front_load = pair_weight * vehicle.rear_axle_m / wheelbase
    rear_load = pair_weight * vehicle.front_axle_m / wheelbase
    return front_load, front_load, rear_load, rear_load


def tire_force(kappa, alpha_rad, normal_load_n, mu, vehicle):
    longitudinal = vehicle.longitudinal_stiffness_n * kappa
    lateral = -vehicle.cornering_stiffness_n * alpha_rad
    magnitude = hypot(longitudinal, lateral)
    limit = mu * normal_load_n
    if magnitude > limit:
        factor = limit / magnitude
        return longitudinal * factor, lateral * factor
    return longitudinal, lateral


def advance(state, vehicle, steer_rad, command_nm, road_mu, dt_s):
    """Step the forward-motion plant using explicit Euler and exact ZOH actuator lag."""
    loads = static_corner_loads(vehicle)
    force_x = -vehicle.drag_n_per_mps2 * state.vx_mps * abs(state.vx_mps)
    force_y = 0.0
    moment = 0.0
    next_wheel_speeds = []
    lag_fraction = 1.0 - exp(-dt_s / vehicle.actuator_lag_s)
    for wheel, normal in enumerate(loads):
        x, y, cosine, sine, contact_x, contact_y = wheel_motion(state, vehicle, wheel, steer_rad)
        slip = slip_ratio(vehicle.radius_m * state.wheel_radps[wheel],
                          contact_x, vehicle.slip_speed_floor_mps)
        alpha = atan2(contact_y, max(abs(contact_x), vehicle.slip_speed_floor_mps))
        longitudinal, lateral = tire_force(slip, alpha, normal, road_mu[wheel], vehicle)
        body_x = cosine * longitudinal - sine * lateral
        body_y = sine * longitudinal + cosine * lateral
        force_x += body_x
        force_y += body_y
        moment += x * body_y - y * body_x
        applied = state.actual_torque_nm[wheel]
        wheel_delta = (applied - longitudinal * vehicle.radius_m) * dt_s / vehicle.wheel_inertia_kg_m2
        next_wheel_speeds.append(max(0.0, state.wheel_radps[wheel] + wheel_delta))
        # A simple high-speed torque limit keeps unloaded wheels from spinning without bound.
        available_fraction = ((vehicle.motor_cutoff_radps - state.wheel_radps[wheel]) /
                              (vehicle.motor_cutoff_radps - vehicle.motor_full_speed_radps))
        request = command_nm[wheel]
        if request > 0.0:
            request *= max(0.0, min(1.0, available_fraction))
        state.actual_torque_nm[wheel] += lag_fraction * (request - applied)

    vx, vy, yaw = state.vx_mps, state.vy_mps, state.yaw_radps
    state.vx_mps = max(0.0, vx + dt_s * (force_x / vehicle.mass_kg + yaw * vy))
    state.vy_mps = vy + dt_s * (force_y / vehicle.mass_kg - yaw * vx)
    state.yaw_radps += dt_s * moment / vehicle.yaw_inertia_kg_m2
    state.wheel_radps[:] = next_wheel_speeds
