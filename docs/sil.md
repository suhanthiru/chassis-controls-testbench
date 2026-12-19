# CAN software-in-the-loop contract

The emulator models a fixed set of four 11-bit CAN frame identifiers with 8-byte payloads. The isolated testbench has no bus device, sockets, vehicle endpoints, or equipment. It hands frame objects between an encoder, a bounded C receiver, a controller, and a decoder in memory. Processing time excludes arbitration, retransmission, CRC, wire propagation, and electrical effects.

## Signals

| ID | Direction | Payload |
|---|---|---|
| 0x461 | Plant to controller | Longitudinal velocity, lateral velocity, yaw rate, sample counter, capture timestamp |
| 0x462 | Plant to controller | Four wheel angular velocities, sample counter, capture timestamp |
| 0x463 | Plant to controller | Steering, driver torque request, wheel-validity mask, sample counter, capture timestamp |
| 0x464 | Controller to plant | Four motor torque commands, health, rejection flags, output counter |

[DBC](../configs/chassis_sil.dbc) defines every scale, offset, signedness, and little-endian bit range. The input codec rounds to the nearest representable unit and rejects values outside the encoding domain. The output codec truncates signed torque toward zero so a numerical conversion cannot increase requested magnitude. Unsigned wheel values use an offset of −1 rad/s for small negative near-zero observations in the forward-motion model.

## Receiver invariants

- Three input types must share both the same 16-bit capture timestamp and the same 8-bit rolling counter to form a group. Out-of-order types can complete a group. Duplicate types do not update it.
- A four-slot receiver retains recent incomplete groups. Age is evaluated at receive time and again before publication. A newer complete group can be published while an older group is incomplete, which retires all earlier captures. A native test demonstrates that a wheel packet from one group cannot complete another group's observation.
- A monotonic 64-bit simulation clock reconstructs the 16-bit timestamp by elapsed millisecond age. Age above 35 ms, future values in that short age window, invalid lengths, and unsupported frame identifiers are rejected. The model assumes packet age is far below the timestamp wrap period. It exercises ordinary 16-bit timestamp and 8-bit counter rollover.
- If no fresh, new group is ready, the controller receives an invalid observation and requests zero torque. After the first complete restored observation, five valid frames including that first frame are required before activation. At a 10 ms period, that is a 40 ms interval from the first restored frame to the fifth.

## Benchmark

The experiment holds the first project calibration fixed and uses five new seeds. It pairs the same nine scenario definitions and noise sequence across direct float and in-memory CAN paths. The 45 paired results use predeclared absolute limits of 0.02 rad/s yaw-rate RMSE, 0.06 peak slip ratio and two percentage points of delivered torque tracking error. They include the original sensor-fault scenarios.

Four scenarios each have two additional transport-impairment profiles per seed. A 22-tick missing-wheel period is paired with the delayed arrival of an older wheel packet. The second profile supplies a complete set of packet identifiers with an invalid wheel-frame length. Normal traffic intentionally varies packet order and repeats a request packet periodically. The recorder separately counts rejected frames, stale groups, emitted commands, and recovery delay. Bus impairments are confined to the synthetic transport.

`make sil-benchmark` writes results and metadata under `results/sil/`. `make sil-plot` renders the first split-friction replay. The native fixture times three encoder outputs through gateway ingestion, decode, a C11 controller step, and command round trip. This provides host compute evidence for the serialized control path. It cannot establish real bus latency, hard real-time deadlines, or vehicle safety performance.
