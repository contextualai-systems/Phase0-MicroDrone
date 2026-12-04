# Navigation — Phase 0

[Phase 0 scope: Start Here](../START_HERE.md)

## Purpose and ownership

Navigation generates target geometry. The state-machine coordinator owns mission
state and dispatch; Safety checks commands and Motion executes them. Navigation
does not call Motion or change mission state.

The [integration contract](../INTEGRATION_README.md#2-universal-state-ownership)
defines the eight existing mission states. A separate waypoint mission with
`TAKEOFF`, `WAYPOINT`, `RETURN`, `ALIGN`, or `LAND` states is not implemented.
Waypoint geometry/execution utilities do not establish another mission machine.

`run_loop.py` currently sends no command in `TRACKING`: connecting Navigation's
standoff target to that coordinator path remains integration work.

## Implemented

Navigation decides *where* to go; Motion executes. Nothing here calls Motion
or changes mission state.

| File | What it does |
|---|---|
| [`tracking.py`](tracking.py) | `standoff_target(vehicle_pose, bearing_deg, distance_m, standoff_m=15)` turns synthetic tracking geometry into the pose Motion flies as `TRACK_TARGET` (moved out of `MotionStub`) |
| [`routes.py`](routes.py) | `build_route(points, altitude_m, start)` turns a list of points into waypoint poses, facing the direction of travel, for Motion's [`WaypointExecutor`](../motion_engine/waypoints.py) |

```bash
python -m pytest tests/test_navigation.py motion_engine/tests/test_waypoints.py
```

Run from the repository root in the environment described in the [CI guide](../docs/CI.md).
