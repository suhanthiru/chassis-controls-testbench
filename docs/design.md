# Chassis model and controller

## Signal flow

```mermaid
flowchart LR
    R["Replay schedule"] --> P["Two-track plant"]
    P --> F["Timestamped frame"]
    F --> C["C11 controller"]
    C --> P
```

The replay controls demand, steering, friction, and fault timing. The sampled sensor frame also receives seeded measurement noise and capture jitter. The controller has no access to ground-truth friction. During a stale injection the harness alters the timestamp, and during dropout it clears one wheel validity bit. The resulting frames exercise the observed-data guard independently of the plant.

## Plant

Vehicle body axes point forward and left, with positive yaw counterclockwise. The corner order is front left, front right, rear left, rear right. Contact point velocity in body coordinates is `(u - r*y, v + r*x)`. On the front axle, the tire frame is rotated by the steering angle. Wheel slip divides the difference between circumferential and contact speed by the larger of the two magnitudes and a 2 m/s floor. Under opposing wheel and contact directions this signed ratio can have magnitude above one.

Longitudinal tire force starts as stiffness times slip. Lateral tire force opposes the slip angle. The friction-circle limiter bounds their combined magnitude by road coefficient times static corner load. Body acceleration includes the lateral and longitudinal Coriolis terms. Each wheel integrates net applied torque less tire force times radius. The simulated motor has first-order lag and a simple upper-speed torque roll-off. Wheel speeds and longitudinal body speed are constrained to forward motion. Static loads and the tire cap are deliberate simplifications.

The nominal plant step is 1 ms and the control period is 10 ms. The benchmark also includes a 0.5 ms check. Plant dynamics use explicit Euler with the actuator lag advanced under a zero-order hold. Wheel speed clamp, torque sign, yaw sign, force limit, and straight-line symmetry are covered with simple fixtures.

## Control modes and allocation

- **Pass-through** divides the signed driver request across four wheels, then applies the common command bounds and sensor-health guard.
- **Slip-only** trims each wheel's requested magnitude with a PI term based on signed excess slip. It clamps the integrator against remaining authority and resets the accumulated state when demand direction changes or input becomes invalid.
- **Coordinated** adds yaw feedback to that slip loop. The reference is the bicycle-model yaw rate with an understeer term and a nominal friction bound. A proportional yaw error produces a bounded moment request. The allocator shifts torque magnitude between left and right wheels where slip leaves reserve. When the receiving wheel has limited reserve, it can lower donor torque without transferring all of it. This can improve yaw tracking at the cost of leaving some driver request unmet.

The commanded sum of absolute torques cannot exceed driver demand, and each wheel has a torque magnitude limit. A normally active output also has a slew limit. A drop in requested torque or invalid sensing can override the slew to reduce torque immediately. Simulated delivered torque decays with actuator lag.

## Sensor transition checks

| Condition | Observable | Controller behavior | Regression |
|---|---|---|---|
| Valid start | Five consecutive current frames | Enables control on the fifth frame | Native state test |
| Stale or future packet | Capture time outside valid clock range | Clears integration and issues zero torque | Native age test, stale replay |
| Duplicate or out-of-order frame | Capture time or sequence stops advancing | Degrades until five valid frames arrive | Native order and wrap test |
| Wheel observation absent | Wheel validity mask lacks any required corner | Issues zero torque | Native mask test, dropout replay |
| Non-finite reading | Value falls outside the usable numeric range | Issues zero torque | Native invalid-value test |
| Sensor frame restored | Five monotonically advancing valid frames | Rejoins at bounded slew | Native recovery test, both fault replays |

Sequence numbers use unsigned serial order and accept ordinary 32-bit wrap. A start of a truly new frame stream should start fresh controller state. The benchmark's timestamps share one monotonic simulated clock.

## Benchmark method

`configs/scenarios.json` contains separate tuning and holdout cases and seed lists. Each seed varies mass and yaw inertia together, friction, actuator lag, capture jitter, and measurement noise. Controller types see identical replay inputs and noise realizations for a given pair, while their vehicle states evolve independently.

Yaw RMSE averages squared error between measured plant yaw rate and a bounded ideal reference formed from each plant's speed and steering. Peak slip is the largest absolute wheel slip across a replay. Slip exposure counts samples whose worst wheel exceeds 0.18. Delivered torque tracking error is the sum of per-sample absolute difference between driver request and actual motor torque, divided by the sum of absolute requests. The report averages each metric across runs with equal weight. These choices leave speed loss and demand error visible when a calibration trades acceleration for yaw control.

The native host benchmark measures the active C function using monotonic clock intervals around each call. It includes timer overhead, excludes sensor and plant code, and uses the compiler flags from the default host build. Machine, repeats, and percentiles are available in the run metadata.
