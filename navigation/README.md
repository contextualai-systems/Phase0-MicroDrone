# Navigation — Phase 0

[Phase 0 scope: Start Here](../START_HERE.md) · [Shared integration contract](../INTEGRATION_README.md) · [Motion Engine](../motion_engine/README.md)

Navigation decides **where** the drone should go. It turns tracking geometry
and route points into complete `Pose` targets. It never calls Motion and
never changes mission state: the coordinator
([`state_machine/run_loop.py`](../state_machine/run_loop.py)) takes the pose,
sends it through Safety, and Motion flies it.

```text
tracking geometry / route points ──► Navigation ──► Pose
                                                     │
                     coordinator builds a Command ◄──┘
                     Safety checks it ──► Motion flies it ──► DroneState
```

## Contents

- [Quick start](#quick-start)
- [What is implemented](#what-is-implemented)
- [Frames and units](#frames-and-units)
- [Tracking: `standoff_target`](#tracking-standoff_target)
- [Routes: `build_route`](#routes-build_route)
- [Status in the synthetic loop](#status-in-the-synthetic-loop)
- [Phase 0 goals](#phase-0-goals)
- [Open questions](#open-questions)

## Quick start

From the repository root:

```bash
py -3 -m pytest tests/test_navigation.py motion_engine/tests/test_waypoints.py
```

(`python3` instead of `py -3` on macOS/Linux.) `tests/test_navigation.py` is
not part of any CI workflow yet, so run it locally before you push a
Navigation change.

```python
from motion_engine.contracts import Pose
from navigation import build_route, standoff_target

here = Pose(0.0, 0.0, 12.0, 0.0)

t = standoff_target(here, bearing_deg=0.0, distance_m=40.0, standoff_m=15.0)
t.pose      # Pose(25.0, 0.0, 12.0, 0.0): 15 m short of the target, facing it
t.decision  # "close_to_standoff"

route = build_route([(20, 0), (20, 15), (0, 15)], altitude_m=5.0)
# [Pose(20, 0, 5, 0), Pose(20, 15, 5, 90), Pose(0, 15, 5, 180)]
```

## What is implemented

| File | What it does |
|---|---|
| [`tracking.py`](tracking.py) | `standoff_target(...)` turns synthetic tracking geometry (bearing and range to the target) into the pose Motion flies as `TRACK_TARGET`. Moved here out of `MotionStub`, so Motion never sees a bird |
| [`routes.py`](routes.py) | `build_route(...)` turns a list of points into waypoint poses, facing the direction of travel, for Motion's [`WaypointExecutor`](../motion_engine/waypoints.py) |
| [`__init__.py`](__init__.py) | Exports `standoff_target`, `StandoffTarget` and `build_route` |

Both functions are pure: they take poses and numbers and return poses. They
do not read the clock, log, or keep state.

## Frames and units

Navigation uses the shared frame from INTEGRATION_README §4, the same one
Motion uses:

- **Position:** local ENU, metres, origin at the pad, x east, y north,
  z up (ground at z = 0).
- **Yaw and bearing:** degrees, 0 = east, counter-clockwise positive.
  Output yaw is wrapped to [0, 360).
- **Poses** are `motion_engine.contracts.Pose(x, y, z, yaw_deg)`.

## Tracking: `standoff_target`

```python
standoff_target(vehicle, bearing_deg, distance_m,
                standoff_m=15.0, altitude_m=None, tolerance_m=None) -> StandoffTarget
```

Returns the pose `standoff_m` short of a target that is `distance_m` away
from `vehicle` along world-frame `bearing_deg`. The pose faces the target.

| Parameter | Meaning |
|---|---|
| `vehicle` | Current vehicle `Pose` (from Motion's `DroneState.pose`) |
| `bearing_deg` | World-frame bearing from the vehicle to the target (0 = east, CCW +) |
| `distance_m` | Range to the target, ≥ 0 |
| `standoff_m` | Distance to keep from the target, ≥ 0. Default 15 m (`DEFAULT_STANDOFF_M`, INTEGRATION_README §5 "Tracking standoff") |
| `altitude_m` | Altitude of the returned pose. `None` keeps the vehicle's current altitude |
| `tolerance_m` | How close counts as "already at the standoff". `None` uses the shared arrival tolerance, `safety_layer.config.POSITION_ARRIVAL_TOLERANCE_M` |

It returns a frozen `StandoffTarget`:

| Field | Meaning |
|---|---|
| `pose` | The proposed `Pose` |
| `travel_m` | Signed distance to move along the bearing, `distance_m - standoff_m`. Negative means backing away |
| `decision` | `close_to_standoff` (`travel_m` > tolerance), `back_off_to_standoff` (`travel_m` < -tolerance) or `hold_standoff` (within tolerance). Constants in `navigation.tracking` |

**Errors.** Raises `ValueError` for non-finite or non-numeric input, or a
negative `distance_m` or `standoff_m`. Unavailable or invalid geometry is the
caller's validity check: hold, don't guess.

## Routes: `build_route`

```python
build_route(points, altitude_m=None, start=None,
            face_direction_of_travel=True) -> List[Pose]
```

Turns points into complete waypoint poses. Navigation (or the mission layer)
decides which points to visit; this only fills in altitude and heading.

- **Points** can be `(x, y)`, `(x, y, z)` or `Pose`.
  - `(x, y)` needs `altitude_m`.
  - `(x, y, z)` and `Pose` keep their z, unless `altitude_m` is given, which
    overrides every waypoint's z.
- **Heading.** With `face_direction_of_travel=True` (the default), each
  waypoint's yaw points along the leg that reaches it, from `start` (or from
  the first waypoint if `start` is `None`) or the previous waypoint, so the
  camera faces where the drone is going. A zero-length leg keeps the previous
  heading. With `False`, `Pose` yaw is kept and tuples get yaw 0.
- **Errors.** Raises `ValueError` for an empty route, a 2-D point without
  `altitude_m`, or a point that is not one of the three shapes.
- **Limits are not checked here.** `WaypointExecutor.load()` validates the
  whole route against the geofence and ceiling (the same limits Safety
  uses) before anything flies. See
  [Waypoint executor](../motion_engine/README.md#waypoint-executor-motion_enginewaypointspy).

## Status in the synthetic loop

| Capability | Code | Wired into `state_machine/run_loop.py`? |
|---|---|---|
| Tracking standoff pose | `standoff_target` | No. In `TRACKING` the coordinator sends nothing yet, so Motion's last `HOVER` expires into a hold |
| Waypoint routes | `build_route` + Motion's `WaypointExecutor` | No. Deferred by INTEGRATION_README §2 (see [Open questions](#open-questions)) |
| Return to pad | Docking's proposed target, sent by the coordinator as `DESCEND_TO_DOCK` | Yes, but owned by Docking and the state machine, not Navigation |

Wiring either piece in is a coordinator change only: call the function,
build a `Command`, and send it through `check_for_motion()` and
`motion.submit()` like any other command.

## Phase 0 goals

The original workstream brief. Parts of it are now covered by other modules,
noted in *italics*.

### Purpose

Maintain the application's view of vehicle state and manage a simple waypoint
mission with return-to-pad behavior. Use PX4 estimated state initially;
custom state estimation is not required.

*In the synthetic loop, vehicle state is Motion's
[`DroneState`](../motion_engine/README.md#dronestate-contract) and mission
state belongs to the state machine.*

### Inputs and outputs

- Inputs: timestamped PX4 state, mission configuration, safety status,
  docking progress.
- Outputs: motion targets, docking requests, mission state, and transition
  logs.
- State includes position, velocity, orientation, frame, timestamp, flight
  mode, and validity.
- Keep estimated state, command targets, and simulator ground truth
  distinct. Ground truth is useful for evaluation.

### First tasks

1. Define state and target contracts with motion, CV, docking, and safety.
2. Record telemetry with explicit units and coordinate frames.
3. Test mission transitions using fake telemetry.
4. Execute a small waypoint route in simulation.
5. Hand control to docking on return and handle completion or abort.

Candidate states: `IDLE`, `TAKEOFF`, `WAYPOINT`, `RETURN`, `ALIGN`, `LAND`,
`ABORT`. Agree which module owns each transition; docking owns its internal
alignment/descent sequence.

### Acceptance evidence

The mission follows a configured route and returns to the pad area. Logs
explain every state change. Invalid or stale telemetry produces a defined
response rather than continued use of old state.

## Open questions

- **Are waypoint missions in this milestone?** The candidate waypoint
  mission states above (`TAKEOFF`, `WAYPOINT`, ...) are deferred by
  [INTEGRATION_README §2](../INTEGRATION_README.md), but START_HERE's
  semester demo includes waypoints. This is open for Jeff and the team.
- **Who calls `standoff_target` in `TRACKING`?** Until the coordinator does,
  tracking has no movement target.
- **CI.** Should `tests/test_navigation.py` join a workflow (for example
  `motion-ci.yml`, with `navigation/**` in its paths)?
