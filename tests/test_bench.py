import json
from math import hypot
from pathlib import Path
import unittest

from bench.core import ACTIVE, DEGRADED, Core
from bench.plant import Vehicle, advance, initial_state, static_corner_loads, tire_force, wheel_slips
from bench.scenario import Replay, interpolate, simulate


ROOT = Path(__file__).resolve().parents[1]


class PlantTests(unittest.TestCase):
    def test_stationary_equilibrium(self):
        vehicle = Vehicle()
        state = initial_state(vehicle, 0.0)
        for _ in range(100):
            advance(state, vehicle, 0.0, (0.0,) * 4, (0.9,) * 4, 0.001)
        self.assertEqual(state, initial_state(vehicle, 0.0))
        self.assertEqual(wheel_slips(state, vehicle, 0.0), (0.0,) * 4)

    def test_linear_launch_and_lateral_symmetry(self):
        vehicle = Vehicle()
        state = initial_state(vehicle, 0.0)
        for _ in range(600):
            advance(state, vehicle, 0.0, (200.0,) * 4, (0.9,) * 4, 0.001)
        self.assertGreater(state.vx_mps, 0.0)
        self.assertEqual(state.vy_mps, 0.0)
        self.assertAlmostEqual(state.yaw_radps, 0.0, places=13)
        self.assertAlmostEqual(state.wheel_radps[0], state.wheel_radps[1], places=12)
        self.assertAlmostEqual(state.wheel_radps[2], state.wheel_radps[3], places=12)

    def test_tire_force_limits_and_signs(self):
        vehicle = Vehicle()
        loads = static_corner_loads(vehicle)
        self.assertAlmostEqual(sum(loads), vehicle.mass_kg * 9.81)
        force = tire_force(0.7, 0.25, loads[0], 0.35, vehicle)
        self.assertGreater(force[0], 0.0)
        self.assertLess(force[1], 0.0)
        self.assertAlmostEqual(hypot(*force), 0.35 * loads[0])
        self.assertEqual(tire_force(0.7, 0.25, loads[0], 0.0, vehicle), (0.0, 0.0))

    def test_planar_turn_mirror(self):
        vehicle = Vehicle()
        left, right = initial_state(vehicle, 9.0), initial_state(vehicle, 9.0)
        for _ in range(350):
            advance(left, vehicle, 0.09, (160.0,) * 4, (0.83,) * 4, 0.001)
            advance(right, vehicle, -0.09, (160.0,) * 4, (0.83,) * 4, 0.001)
        self.assertGreater(left.yaw_radps, 0.0)
        self.assertAlmostEqual(left.yaw_radps, -right.yaw_radps, places=12)
        self.assertAlmostEqual(left.vx_mps, right.vx_mps, places=12)
        self.assertAlmostEqual(left.vy_mps, -right.vy_mps, places=12)

    def test_unloaded_propulsion_remains_within_plant_speed_range(self):
        vehicle = Vehicle()
        state = initial_state(vehicle, 0.0)
        for _ in range(2600):
            advance(state, vehicle, 0.0, (1200.0,) * 4, (0.0,) * 4, 0.001)
        self.assertLess(max(state.wheel_radps), 1.1 * vehicle.motor_cutoff_radps)
        self.assertEqual(state.vx_mps, 0.0)


class ReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.core = Core(ROOT / "build/libchassis.so")
        config = json.loads((ROOT / "configs/calibration.json").read_text())
        cls.config = config["base"] | config["candidates"]["moderate"]

    def run_case(self, fault=None):
        replay = Replay("integration", 1.4, 5.0, [[0, 0], [0.12, 1700]], [[0, 0]],
                        [[0, 0.28, 0.86]], fault=fault)
        return simulate(self.core, self.config, "coordinated", replay, 997, 0.001, True)

    def test_run_is_reproducible(self):
        self.assertEqual(self.run_case(), self.run_case())

    def test_limits_and_finite_outputs(self):
        stats, trace = self.run_case()
        self.assertGreater(stats["peak_slip"], 0.0)
        for row in trace:
            self.assertLessEqual(abs(row["command_Nm"]), abs(row["request_Nm"]) + 1e-9)
            for corner in ("fl", "fr", "rl", "rr"):
                self.assertLessEqual(abs(row[f"command_{corner}_Nm"]), self.config["max_wheel_torque_nm"])

    def test_sensor_fault_disables_demand_then_recovers(self):
        for name in ("stale", "dropout"):
            with self.subTest(name=name):
                stats, trace = self.run_case([name, 0.63, 0.88])
                self.assertEqual(stats["fault_ticks_commanded"], 0)
                self.assertEqual(stats["fault_cutoff_delay_ms"], 0)
                self.assertEqual(stats["rejoin_after_restored_ms"], 40)
                self.assertEqual(trace[63]["health"], DEGRADED)
                self.assertGreater(trace[63]["plant_torque_Nm"], 0)
                self.assertEqual(trace[63]["command_Nm"], 0)
                self.assertEqual(trace[92]["health"], ACTIVE)

    def test_replay_curve_and_invalid_geometry(self):
        self.assertEqual(interpolate([[0, 0], [2, 100]], 0.5), 25)
        with self.assertRaises(ValueError):
            Replay("bad order", 1.0, 0.0, [[0, 10], [0, 20]], [[0, 0]], [[0, 0.8, 0.8]])
        with self.assertRaises(ValueError):
            Vehicle(yaw_inertia_kg_m2=-1.0)


if __name__ == "__main__":
    unittest.main()
