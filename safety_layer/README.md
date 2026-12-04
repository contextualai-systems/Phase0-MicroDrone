# Safety Layer — Phase 0

[Phase 0 scope: Start Here](../START_HERE.md) ·
[Integration contract](../INTEGRATION_README.md)

## What this does

Safety is the referee. Each tick it says what the drone is allowed to do.
Nothing moves unless Safety permits it.

Safety does **not** move the drone, choose mission states, or decide when to
come home. It grants or refuses permission, and always says why.

Phase 0 is fully synthetic — no drone, no PX4, no hardware. Passing tests show
the software behaves as specified, not that a real drone would be safe.

## The two checks

| Function | Question it answers |
|---|---|
| `assess(snapshot, now_ns)` | Is `launch` / `tracking` / `approach` / `descent` / `hold` allowed right now? |
| `check_command(command, assessment, now_ns)` | Is this specific order safe to send? |

An unsafe order gets a **replacement**, never a silent refusal — withholding a
command would leave the drone flying toward its old target. These run at steps
3 and 7 of each tick.

| Where the drone is | Normal replacement | In an emergency |
|---|---|---|
| In the air | `HOVER` (`LAND` if even hold is blocked) | `EMERGENCY_LAND` |
| On the ground | `DISARM` (motors off) | `DISARM` |

"On the ground" means fresh vehicle data says `grounded` and not `airborne`
(`SafetyAssessment.grounded`). If Safety isn't sure, it assumes the drone is
flying, because turning the motors off in the air is a crash (Motion refuses
it anyway). If an order already *is* the emergency response — an
`EMERGENCY_LAND` in the air, or a `DISARM` on the ground — it passes through
unchanged instead of being swapped for an identical copy.

What the order check looks at, in order: is it well formed (Motion's own
`validate()`), has it expired, is its kind of action permitted right now, is
its destination inside the geofence and under the ceiling, are its speed caps
no higher than our limits, and — for `SET_VELOCITY` — is the speed itself
within limits (sideways 5 m/s, up/down 2 m/s, spin 90 °/s, or the order's own
lower cap). The speed rule is the same one Motion uses, and a test checks
that the two always agree.

## How decisions are made

First level that applies wins:

1. **Emergency** — airborne with critical battery, unknown position/battery,
   lost signal, bad weather, or a trip home that has run 60 s or more
   (`context.return_started_ns`, kept through retries) → land in place,
   replace any order.
2. **Abort** — operator stop, rejected command, or a takeoff climb still
   going 10 s after launch (`launch_timeout`) → cancel target; hold still
   allowed. The launch timer (`context.launch_started_ns`) only counts while
   `context.launch_phase` is `climbing`, so it can never abort a later trip
   home. Docking's own timeouts (30 s per attempt, 5 s search) abort through
   Docking's `abort` phase instead, and the 60 s return deadline caps the
   whole trip home.
3. **Restrictions** — block only what the hazard affects:

   | Hazard | Blocks |
   |---|---|
   | Low battery (≤20%) | launch, tracking |
   | Drone past the 150 m fence or above the 30 m ceiling, in flight | launch, tracking |
   | People nearby / cart moving | launch, tracking, approach, descent |
   | Camera failure | launch, tracking |
   | Missing pad data | approach, descent |
   | Bad alignment | descent |
   | Unknown position | everything |
   | Operator stop not yet acknowledged | launch, tracking |

   The operator stop itself (`context.operator_abort`) is a one-tick abort.
   Until it is acknowledged (`context.operator_abort_unacknowledged`), launch
   and tracking stay blocked with `operator_abort_unacknowledged`, so the
   drone comes home, lands, and doesn't take off again (contract section 7:
   "requires an explicit acknowledgement before a grounded restart"). Docking
   turns the blocked tracking into a return request, the same way it does for
   low battery.

4. **Launch checks** (on the ground only) — takeoff also needs:

   | Needs | Reason code if not |
   |---|---|
   | Drone on the ground | `not_grounded` |
   | Motors off | `motors_armed` |
   | Sitting on the pad (within 0.25 m) | `not_on_pad` |
   | Signal OK | `comm_loss` |
   | Safe weather | `weather_hazard` |
   | Battery 40% or more | (no code; see `battery_recovered`) |

   In the air, bad weather and lost signal are emergencies. On the ground the
   drone just waits on the pad until they clear, instead of taking off into a
   storm and having to land again straight away. These reasons only appear on
   the ground, so they never get mixed into Docking's reasons for coming home.
   Whether there is a bird to chase is the state machine's call, not Safety's.

5. **Proceed** — permit the rest.

The fence and ceiling are checked twice: on each order's destination, and on
where the drone actually is (`geofence_breach`, `altitude_ceiling`). Being
outside makes the drone come home; it is not an emergency landing. This choice
still needs team agreement. A battery percent outside 0-100, or not a number,
counts as `stale_battery`.

**Anything unknown counts as unsafe.** Missing, invalid, or stale (>0.5 s) data
blocks whatever depends on it. A grounded emergency inhibits launch rather than
landing; holding survives an abort, because holding is how the drone stops.

## Files

`config.py` (all threshold numbers) · `safety_policy.py` (situation check) ·
`command_check.py` (order check) · `contracts.py` (`SafetyEvent`, the
report format)

```
python -m unittest tests.test_safety_policy tests.test_command_check tests.test_safety_event -v
```

Simulation time is passed in as `now_ns`; nothing here reads the real clock.

## Safety owns

Battery thresholds, freshness, timeouts, and movement limits. Docking asks
whether to return; Safety decides whether returning is permitted.

## SafetyEvent

`SafetyEvent` ([`contracts.py`](contracts.py)) is Safety's report for one tick:
what the drone may do, what Safety did with each order, and why. It is one of
the six shared formats for Phase 0, next to Motion's `Command` and
`DroneState`, CV's `DetectionResult` and the state machine's
`MissionStatus`. It records decisions; it never makes them.

This is a draft. Field names need team agreement.

### Purpose

Give every module, the shared log and the tests Safety's decisions in one
fixed format, so nobody re-derives safety rules or invents their own record,
and so a run can be reconstructed later from the log.

### Publisher and subscribers

- **Publisher:** Safety. The coordinator (`run_loop.py`) builds it each tick
  with `SafetyEvent.from_checks(assessment, [(order, decision), ...])` after
  calling `assess()` and `check_command()`. Every tick's event is in
  `run_world(...)["safety_events"]`.
- **Shared log:** `run_world(..., safety_logger=UniversalLogSink())` writes
  events as `module="safety"`, `event="safety_event"`, with the event's
  `to_dict()` as `fields`. Running `python -m state_machine.run_loop` does
  this unless you pass `--no-log`. `SafetyEvent.worth_logging()` decides
  which ticks are written: the first tick, every tick where an order was
  replaced, and every tick where Safety's answer changed (contract section
  10: log every override; unchanged holds may be summarized).
- **Subscribers:** the shared log (`universal_log`), the state machine and
  Docking (which already read the same permissions from `SafetyAssessment`),
  and tests.

### Fields

| Field | Type | Meaning |
|---|---|---|
| `timestamp_ns` | int | Simulation time of this tick |
| `permissions` | dict | `launch`, `tracking`, `approach`, `descent`, `hold`: each true or false |
| `emergency` | bool | Land in place now |
| `abort` | bool | Cancel the current action and hold (disarm if grounded) |
| `battery_low` | bool | 20% or less |
| `battery_critical` | bool | 10% or less |
| `battery_recovered` | bool | 40% or more, enough to launch again |
| `reasons` | list of str | Every active reason code, most serious first (e.g. `critical_battery`, `cart_moving`) |
| `commands` | list | One entry per order checked this tick (empty if none) |
| `schema_version` | int | Always 1 |
| `clock` | str | Always `"simulation"` |
| `synthetic` | bool | Always true |
| `source` | str | Always `"safety"` |

Each `commands` entry:

| Field | Type | Meaning |
|---|---|---|
| `requested_id` / `requested_kind` | str | The order that was asked for, e.g. `TRACK_TARGET` |
| `allowed` | bool | True if it was sent unchanged |
| `sent_id` / `sent_kind` | str | What actually went to Motion, e.g. `HOVER` if replaced |
| `reasons` | list of str | Why it was replaced; empty if allowed |

### Units

All times are integer nanoseconds on the simulation clock. Order kinds are
Motion's uppercase names (`HOVER`). Reasons are lowercase codes.

### Update rate

10 Hz: one event per 0.1 s tick. A launch tick has two `commands` (ARM and
TAKEOFF); a tick with nothing to send has none.

### Validation rules

`SafetyEvent.validate()` returns a problem code, or `None` if the event is
fine. `tests/test_safety_event.py` checks every tick of every demo against
these rules.

- `permissions` has exactly the five actions, each a real true/false.
- An emergency allows nothing, not even hold.
- `emergency` and `abort` are never both true (emergency outranks abort).
- `battery_critical` implies `battery_low`.
- An emergency or abort always has at least one reason.
- An allowed order is sent unchanged with no reasons; a replaced order has a
  different `sent_id` and at least one reason.

### Example payload

Tick 50 of `full_cycle` (5000 ms), the same tick as the `MissionStatus`
example: low battery and a moving cart, so only hold is allowed, and the
state machine's hover goes through.

```json
{
  "timestamp_ns": 5000000000,
  "permissions": {"launch": false, "tracking": false, "approach": false, "descent": false, "hold": true},
  "emergency": false,
  "abort": false,
  "battery_low": true,
  "battery_critical": false,
  "battery_recovered": false,
  "reasons": ["low_battery", "cart_moving"],
  "commands": [
    {"requested_id": "sm-1", "requested_kind": "HOVER", "allowed": true,
     "sent_id": "sm-1", "sent_kind": "HOVER", "reasons": []}
  ],
  "schema_version": 1,
  "clock": "simulation",
  "synthetic": true,
  "source": "safety"
}
```

### Open questions

- None right now.

## Not done yet

- A drone whose climb keeps timing out will land, recharge and try again,
  over and over. A limit on repeated failed launches (or requiring a reset
  first) would need the state machine team.
- Weather words are a guess (`clear` and `cloudy` are safe). The demos only
  send `clear` and `storm`; needs the simulation team to confirm the full list.
- The `vehicle` section now matches Motion's `DroneState` contract
  (`motion_engine/contracts.py`). The other sections (`battery`,
  `environment`, `dock`, `context`) still come from the run loop directly and
  have no shared contract yet.
