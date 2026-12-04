# Safety Layer (Phase 0)

[Start Here](../START_HERE.md) · [Integration contract](../INTEGRATION_README.md)

Safety is the **referee**. Ten times a second it says what the drone may do,
and why. It does not fly the drone or pick what to do next.

Phase 0 is all pretend: no real drone. Passing tests does not prove that a
real drone would be safe.

## Two checks

1. **What is allowed right now?** `assess()` answers yes or no for `launch`
   (take off), `tracking` (follow a bird), `approach` (fly over the pad),
   `descent` (go down) and `hold` (stay still).
2. **Is this order OK?** `check_command()` looks at one order, like "fly
   there". It must be complete, fresh, allowed right now, and aimed inside
   the limits, with safe speeds.

A bad order is **swapped** for a safe one, never just dropped:

| Drone is | Usual swap | In an emergency |
|---|---|---|
| Flying | `HOVER` (stay still), or `LAND` if it can't | `EMERGENCY_LAND` |
| On the ground | `DISARM` (motors off) | `DISARM` |

If the order is already the right emergency order, it goes through.

## What Safety does about problems

The most serious problem wins.

**1. Emergency: land right here.** Only while flying:
- battery at 10% or less
- Safety can't tell where the drone is or how full the battery is
- radio signal lost, or bad weather
- the trip home has taken 60 seconds, counting retries

**2. Abort: stop and hold still.**
- a person presses stop
- an order was rejected
- takeoff is still climbing after 10 seconds

**3. Limits: block only some actions.**

| Problem | Blocked |
|---|---|
| Battery at 20% or less | launch, tracking |
| Flying more than 150 m away, or higher than 30 m | launch, tracking |
| Person nearby, or the cart is moving | launch, tracking, approach, descent |
| Camera broken | launch, tracking |
| Landing pad location unknown | launch, approach, descent |
| Drone not lined up with the pad | descent |
| Drone position unknown | everything |
| Surroundings or battery information missing | launch, tracking, approach, descent |
| Stop pressed and not yet OK'd | launch, tracking |

When tracking is blocked in flight, the drone usually heads home.

**4. Otherwise: go ahead.**

## Before takeoff

The drone must be on the pad (within 0.25 m) with motors off, battery 40% or
more, a working signal and `clear` or `cloudy` weather.

## When in doubt, say no

Information that is missing, impossible, or more than half a second old is not
trusted. Examples: a 150% battery, or a position that is not a number.

## Files

| File | What is in it |
|---|---|
| `config.py` | all the limit numbers |
| `safety_policy.py` | "what is allowed?" |
| `command_check.py` | "is this order OK?" |
| `contracts.py` | the report (`SafetyEvent`) |

Top speeds: 5 m/s sideways, 2 m/s up or down, 90 degrees per second turning.

Run the tests from the main project folder:

```
python -m unittest tests.test_safety_policy tests.test_command_check tests.test_safety_event tests.test_safety_flights -v
```

## SafetyEvent

The report Safety writes every tick (0.1 seconds). It records decisions; it
does not make them. It is a draft: the team still needs to agree on the names.

| Field | Meaning |
|---|---|
| `timestamp_ns` | pretend time, in billionths of a second |
| `permissions` | true or false for each of the five actions |
| `emergency` | land now |
| `abort` | stop and hold (motors off if on the ground) |
| `battery_low` / `battery_critical` | 20% or less / 10% or less |
| `battery_recovered` | 40% or more |
| `reasons` | short codes for why, most serious first |
| `commands` | each order checked this tick (can be empty) |
| `schema_version`, `clock`, `synthetic`, `source` | always `1`, `"simulation"`, `true`, `"safety"` |

Each item in `commands` has `requested_id`, `requested_kind` (what was asked),
`allowed`, `sent_id`, `sent_kind` (what was really sent) and `reasons`.

```json
{"timestamp_ns": 5000000000,
 "permissions": {"launch": false, "tracking": false, "approach": false, "descent": false, "hold": true},
 "emergency": false, "abort": false,
 "battery_low": true, "battery_critical": false, "battery_recovered": false,
 "reasons": ["low_battery", "cart_moving"],
 "commands": [{"requested_id": "sm-1", "requested_kind": "HOVER", "allowed": true,
               "sent_id": "sm-1", "sent_kind": "HOVER", "reasons": []}],
 "schema_version": 1, "clock": "simulation", "synthetic": true, "source": "safety"}
```

**Who uses it:** `run_loop.py` builds it with `SafetyEvent.from_checks()` and
keeps every one in `safety_events`. The shared log saves the first one, any
with a swapped order, and any where the answer changed
(`python -m state_machine.run_loop`; add `--no-log` to turn this off).

**Rules** (`SafetyEvent.validate()` checks them):
- all five permissions are true or false
- an emergency allows nothing, and is never also an abort
- critical battery also counts as low battery
- an emergency or abort has at least one reason
- an allowed order is unchanged with no reasons; a swapped one has a new ID
  and at least one reason

## Still to do

- Agree with the team: is "come home" right when past the distance or height
  limit? After getting home, the drone may take off again.
- From far away, the flight home can pass Docking's 30-second limit, so it has
  to try a second time.
- Limit repeated failed takeoffs (needs the state machine team).
- Ask the simulation team for the full list of weather words.
- Agree on fixed formats for battery, surroundings and pad information.
