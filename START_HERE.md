# Start Here - Phase 0 MicroDrone, RCOS Fall 2026

## Scope and current status

Phase 0 builds an open-source, repeatable software foundation for a future
microdrone platform. Physical flight and hardware integration are outside this
semester's synthetic milestone. The broader product concept includes a golf-cart
dock; the current runtime uses a stationary pad.

The repository now has runnable modules and an integrated synthetic coordinator.
This guide defines scope and handoff criteria; it is not a claim that every
acceptance requirement has been completed.

| Workstream | Implemented foundation | Integration boundary |
| --- | --- | --- |
| CV | Prescribed observations; image ingestion; ArUco detection and pose; persistent marker tracking; publication; synthetic benchmarks and visual playback | The coordinator consumes bird fixtures, not pixel-based `PerceptionUpdate` |
| Motion | Validated commands, kinematic vehicle state, acknowledgements, waypoint execution, logging | No PX4 adapter or flight dynamics |
| Navigation | Tracking standoff targets and waypoint geometry | The coordinator does not yet dispatch a Navigation target in `TRACKING` |
| Safety | Permissions, command checks, overrides, launch/return timeouts, operator-abort inhibition, events | Decisions use synthetic snapshots |
| Docking | Return requests, approach/search/alignment/descent, timeout and landing checks | Alignment is synthetic, not marker-derived |
| State machine | Pure mission transitions and a 10 Hz coordinator with scenario injection | Owns mission state, scheduling, and shared context |

CV remains a sensing subsystem. It does not decide whether to follow a target,
dock, abort, or select deterrence. Bird recognition, YOLO, and Kalman prediction
are not prerequisites for this handoff. Marker detection and pose estimation are
already implemented Phase 0 capabilities, not deferred detector stubs.

## Architecture and documentation ownership

- [Root README](README.md): installation and first runnable command.
- [Integration contract](INTEGRATION_README.md): subsystem diagram, ownership,
  eight mission states, simulation time, frames, and target shared behavior.
- Module guides below: implemented APIs, limitations, and module-specific commands.
- [CI guide](docs/CI.md): workflow coverage, dependencies, and local test commands.

The coordinator owns mission state; Navigation returns geometry, Docking owns its
subordinate phases, Safety grants permissions and overrides, and Motion executes
approved commands. Preserve existing mission-state names. Do not introduce a
second mission loop or silently substitute evaluation truth for sensor estimates.

The [engineering packet](docs/STUDENT%20ENGINEERING%20PACKET%20V3.pdf) provides
broader historical context, not current runtime instructions. This guide does not
resolve ownership or licensing agreements. The repository includes an
[MIT license](LICENSE.md); dependencies and assets retain their own licenses.

## Semester handoff criteria

- A second teammate reproduces setup, the integrated demo, and module checks.
- Shared interfaces document producers, consumers, units, timestamps, validity,
  and failure behavior; implemented and proposed paths are distinguished.
- Repeatable tests cover nominal operation, absence/staleness, unsafe commands,
  docking failures, emergencies, and operator events.
- CI runs the maintained suites when their dependencies change; known coverage
  gaps remain explicit until corrected.
- Logs and benchmark artifacts explain outcomes without entering version control.
- Outstanding integration decisions have owners and acceptance evidence.

Use the [integration acceptance scenarios](INTEGRATION_README.md#11-integration-sequence-and-definition-of-done)
for detailed review. These are acceptance targets, not a statement that every
scenario has passed. Synthetic results do not establish physical-flight safety.

## Phase 1 preparation

Gazebo, PX4 SITL, and ROS 2 are future integration work. The candidate environment
and validation steps are in the [simulation guide](simulation/README.md); no
verified repository launcher or compatible version set is supplied yet.

Phase 1 should connect simulated sensors and vehicle feedback through explicit
clock/frame adapters, then validate command transport and failure handling.
Keep simulator truth separate from estimates. Physical camera calibration,
hardware deployment, and field validation require further work. Gazebo setup
must not become a dependency of the existing offline Phase 0 tests.

## Module guides

- [Computer Vision](cv/README.md)
- [Motion Engine](motion_engine/README.md)
- [Navigation](navigation/README.md)
- [Safety Layer](safety_layer/README.md)
- [Docking](docking/README.md)
- [State machine and coordinator](state_machine/README.md)
- [Simulation](simulation/README.md)
- [Shared logging](universal_log/README.md)
