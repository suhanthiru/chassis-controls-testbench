from bisect import bisect_right
from dataclasses import dataclass
from random import Random

from .core import ACTIVE, ALL_WHEELS, DEGRADED
from .plant import Vehicle, advance, initial_state, wheel_slips


SLIP_EXPOSURE_THRESHOLD = 0.18


@dataclass(frozen=True)
class Replay:
    name: str
    duration_s: float
    speed_mps: float
    demand: list
    steer: list
    road: list
    fault: list | None = None
    actuator_lag_s: float = 0.028

    def __post_init__(self):
        if self.duration_s <= 0.0 or self.speed_mps < 0.0 or self.actuator_lag_s <= 0.0:
            raise ValueError("Invalid replay duration, initial speed, or actuator lag")
        for points, width in ((self.demand, 2), (self.steer, 2), (self.road, 3)):
            if not points or points[0][0] != 0.0 or any(len(p) != width for p in points):
                raise ValueError("Replay curves must start at zero and have the stated dimensions")
            if any(a[0] >= b[0] for a, b in zip(points, points[1:])):
                raise ValueError("Replay curve timestamps must increase strictly")
        if any(value < 0 for row in self.road for value in row[1:]):
            raise ValueError("Friction coefficients cannot be negative")
        if self.fault:
            kind, start, stop = self.fault
            if kind not in ("stale", "dropout") or not 0 <= start < stop <= self.duration_s:
                raise ValueError("Unrecognized fault or invalid fault interval")


def interpolate(points, when):
    index = bisect_right(points, when, key=lambda point: point[0]) - 1
    if index >= len(points) - 1:
        return points[-1][1]
    t0, value0 = points[index]
    t1, value1 = points[index + 1]
    return value0 + (value1 - value0) * (when - t0) / (t1 - t0)


def road_at(points, when, scale):
    index = bisect_right(points, when, key=lambda point: point[0]) - 1
    _, left, right = points[index]
    return left * scale, right * scale, left * scale, right * scale


def simulate(core, calibration, strategy, replay, seed, plant_step_s, save_trace=False, transport=None):
    rng = Random(seed)
    change_mass = rng.uniform(0.94, 1.06)
    change_friction = rng.uniform(0.93, 1.07)
    change_lag = rng.uniform(0.87, 1.13)
    vehicle = Vehicle(mass_kg=1680.0 * change_mass, yaw_inertia_kg_m2=2590.0 * change_mass,
                      radius_m=calibration["radius_m"], track_m=calibration["track_m"],
                      front_axle_m=calibration["front_axle_m"],
                      rear_axle_m=calibration["rear_axle_m"],
                      slip_speed_floor_mps=calibration["slip_speed_floor_mps"],
                      actuator_lag_s=replay.actuator_lag_s * change_lag)
    state = initial_state(vehicle, replay.speed_mps)
    controller = core.controller(calibration, strategy)
    interval = calibration["sample_period_s"]
    substeps = round(interval / plant_step_s)
    if substeps < 1 or abs(interval - substeps * plant_step_s) > 1e-9:
        raise ValueError("Controller period must be an integer multiple of the plant step")
    count = round(replay.duration_s / interval)
    if count <= 0:
        raise ValueError("Replay must have at least one control sample")

    trace = []
    max_slip = 0.0
    slip_samples = 0
    yaw_sq_sum = 0.0
    demand_error_sum = 0.0
    demand_sum = 0.0
    degraded_samples = 0
    health_transitions = 0
    faults_with_torque = 0
    reject_count = 0
    last_health = None
    first_fault_tick = None
    first_zero_tick = None
    first_restored_tick = None
    active_after_fault_tick = None
    for tick in range(count):
        when = tick * interval
        demand = interpolate(replay.demand, when)
        steer = interpolate(replay.steer, when)
        friction = road_at(replay.road, when, change_friction)
        frame = controller.frame
        frame.captured_s = max(0.0, when - rng.uniform(0.0002, 0.0027))
        frame.sequence = tick
        frame.wheel_valid_mask = ALL_WHEELS
        frame.vx_mps = state.vx_mps + rng.gauss(0.0, 0.014)
        frame.vy_mps = state.vy_mps + rng.gauss(0.0, 0.009)
        frame.yaw_radps = state.yaw_radps + rng.gauss(0.0, 0.0025)
        frame.steer_rad = steer
        frame.demand_nm = demand
        for wheel, rate in enumerate(state.wheel_radps):
            frame.wheel_radps[wheel] = rate + rng.gauss(0.0, 0.055)

        sensor_fault = bool(replay.fault and replay.fault[1] <= when < replay.fault[2])
        if sensor_fault:
            if replay.fault[0] == "stale":
                frame.captured_s = max(0.0, frame.captured_s - 0.090)
            else:
                frame.wheel_valid_mask &= ~(1 << 2)
        bus_fault = transport.receive(frame, tick, when) if transport is not None else False
        fault = sensor_fault or bus_fault
        output = controller.step(when)
        command = transport.commands(output, tick) if transport is not None else tuple(output.torque_nm)
        if fault:
            if first_fault_tick is None:
                first_fault_tick = tick
            if any(command):
                faults_with_torque += 1
            elif first_zero_tick is None:
                first_zero_tick = tick
        elif first_fault_tick is not None:
            if first_restored_tick is None:
                first_restored_tick = tick
            if active_after_fault_tick is None and output.health == ACTIVE:
                active_after_fault_tick = tick
        if output.health == DEGRADED:
            degraded_samples += 1
        if last_health is not None and output.health != last_health:
            health_transitions += 1
        last_health = output.health
        if output.reject_flags:
            reject_count += 1

        slips = wheel_slips(state, vehicle, steer)
        slip = max(abs(value) for value in slips)
        max_slip = max(slip, max_slip)
        slip_samples += slip > SLIP_EXPOSURE_THRESHOLD
        yaw_target = controller.yaw_reference(state.vx_mps, steer)
        yaw_error = state.yaw_radps - yaw_target
        yaw_sq_sum += yaw_error * yaw_error
        actual = sum(state.actual_torque_nm)
        demand_error_sum += abs(demand - actual)
        demand_sum += abs(demand)
        if save_trace:
            trace.append({
                "time_s": when, "request_Nm": demand, "plant_torque_Nm": actual,
                "command_Nm": sum(command), "command_fl_Nm": command[0],
                "command_fr_Nm": command[1], "command_rl_Nm": command[2],
                "command_rr_Nm": command[3], "slip_fl": slips[0], "slip_fr": slips[1],
                "slip_rl": slips[2], "slip_rr": slips[3], "max_abs_slip": slip,
                "yaw_rad_s": state.yaw_radps, "yaw_reference_rad_s": yaw_target,
                "speed_m_s": state.vx_mps, "health": output.health, "reject_flags": output.reject_flags,
                "frame_age_ms": 1000.0 * (when - frame.captured_s), "injected_fault": int(fault),
            })
        for substep in range(substeps):
            advance(state, vehicle, steer, command, friction, plant_step_s)

    stats = {
        "peak_slip": max_slip,
        "slip_exposure_s": slip_samples * interval,
        "yaw_rmse_rad_s": (yaw_sq_sum / count) ** 0.5,
        "request_error_pct": 100.0 * demand_error_sum / demand_sum if demand_sum else 0.0,
        "end_speed_m_s": state.vx_mps,
        "rejected_samples": reject_count,
        "degraded_samples": degraded_samples,
        "health_transitions": health_transitions,
        "fault_ticks_commanded": faults_with_torque,
        "fault_cutoff_delay_ms": (1000 * interval * (first_zero_tick - first_fault_tick)
                                   if first_fault_tick is not None and first_zero_tick is not None else None),
        "rejoin_after_restored_ms": (1000 * interval * (active_after_fault_tick - first_restored_tick)
                                    if active_after_fault_tick is not None else None),
    }
    if transport is not None:
        stats.update(transport.statistics())
    return stats, trace
