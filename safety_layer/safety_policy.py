"""The safety referee.

Every tick (10 times per pretend second), this looks at what's happening
right now and says which actions the drone is allowed to do.

It checks problems in order of how bad they are. The first matching level
decides the response:

    1. Emergency    -> something is really wrong, land immediately
    2. Abort        -> cancel what we're doing and stop in place
    3. Restrictions -> only block the actions the problem actually affects
    4. Proceed      -> everything else is fine, go ahead

Safety does NOT move the drone and does NOT decide what the drone should do
next. It only says what is allowed. Other people's code decides the rest.

The current time is passed in, not looked up, so tests always get the same
answers no matter how fast the computer runs.
"""

import math
from dataclasses import dataclass, field
from typing import Dict, List, Tuple

from safety_layer import config


# The five things the drone might want to do, which we answer yes/no for.
ACTIONS = ("launch", "tracking", "approach", "descent", "hold")


@dataclass(frozen=True)
class SafetyAssessment:
    """Safety's answer for one moment in time.

    "frozen" means nobody can change the answer after it's made,
    so the log always shows what safety really said.
    """

    permissions: Dict[str, bool]     # for each action: True = allowed, False = blocked
    emergency: bool = False          # True = land right now
    abort: bool = False              # True = cancel what we're doing and stop
    battery_low: bool = False        # battery is getting low
    battery_critical: bool = False   # battery is nearly dead
    battery_recovered: bool = False  # battery is charged enough to take off
    # True only when fresh data clearly says the drone is sitting on the
    # ground. Defaults to False ("assume it's flying"), because telling a
    # flying drone to turn its motors off would make it fall.
    grounded: bool = False
    reasons: Tuple[str, ...] = field(default_factory=tuple)  # short words explaining why
    timestamp_ns: int = 0            # what time this answer was given

    def allows(self, action: str) -> bool:
        """Is this action allowed? Unknown actions are treated as a no."""
        return self.permissions.get(action, False)


def _fresh(section, now_ns) -> bool:
    """Can we trust this piece of information?

    It has to be there, marked as good, and recent. Old information is
    dangerous: the drone could have moved since then.
    """
    # Is it missing, or marked as broken?
    if not isinstance(section, dict) or not section.get("valid"):
        return False

    stamp = section.get("timestamp_ns")

    # No time on it, or a time in the future? Something is wrong with it.
    if not isinstance(stamp, int) or stamp > now_ns:
        return False

    # Finally: is it recent enough?
    age_ns = now_ns - stamp
    return age_ns <= config.MAX_OBSERVATION_AGE_S * config.NS_PER_S


def _timer_reached(started_ns, now_ns, limit_ns) -> bool:
    """Has a timer that started at started_ns reached its limit?

    started_ns is None when the timer isn't running. The limit counts as
    reached at exactly limit_ns, not just after it (Section 5: "Timers
    trigger at or beyond their limit").
    """
    # Not running, or the time isn't a proper whole number.
    if not isinstance(started_ns, int) or isinstance(started_ns, bool):
        return False
    # A start time in the future is broken, so don't trust it.
    if started_ns > now_ns:
        return False
    return now_ns - started_ns >= limit_ns


def _return_deadline_passed(started_ns, now_ns) -> bool:
    """Has the trip home been going for 60 seconds or more?"""
    return _timer_reached(started_ns, now_ns, config.RETURN_DEADLINE_NS)


# Launch phases (from the run loop's MissionStatus) during which the takeoff
# is still in progress. "complete" and "none" mean there's no launch to time.
LAUNCH_IN_PROGRESS = ("arming", "climbing")


def _launch_timed_out(context, now_ns) -> bool:
    """Has the takeoff climb been going for 10 seconds or more?

    Only counts while the launch is actually in progress. Once the climb
    finishes, or the drone leaves the launch for any reason, the timer no
    longer applies, so an old launch timer can never abort a later trip
    home (Section 7).
    """
    if context.get("launch_phase") not in LAUNCH_IN_PROGRESS:
        return False
    return _timer_reached(context.get("launch_started_ns"), now_ns, config.LAUNCH_TIMEOUT_NS)


def _valid_percent(percent) -> bool:
    """Is this a battery reading that could be real?

    It has to be a number from 0 to 100. True/False and "not a number" don't
    count, and neither does anything out of range (Section 4 of the contract).
    """
    if isinstance(percent, bool) or not isinstance(percent, (int, float)):
        return False
    return 0 <= percent <= 100  # also False for "not a number" and infinity


def _position_known(vehicle) -> bool:
    """Can we read where the drone is? x, y and z must all be real numbers."""
    pose = vehicle.get("pose")
    if not isinstance(pose, dict):
        return False
    return all(
        isinstance(n, (int, float)) and not isinstance(n, bool) and math.isfinite(n)
        for n in (pose.get("x"), pose.get("y"), pose.get("z"))
    )


def _on_pad(vehicle, dock) -> bool:
    """Is the drone sitting on the landing pad?

    "On the pad" means within the same 0.25 m Docking uses to confirm a
    landing. Missing or broken numbers count as not on the pad.
    """
    pose = vehicle.get("pose") or {}
    pad = dock.get("pad_pose") or {}
    numbers = (pose.get("x"), pose.get("y"), pad.get("x"), pad.get("y"))
    if not all(isinstance(n, (int, float)) and not isinstance(n, bool) for n in numbers):
        return False
    distance = math.hypot(pose["x"] - pad["x"], pose["y"] - pad["y"])
    return distance <= config.DOCK_ALIGNMENT_TOLERANCE_M


def _position_problems(vehicle) -> List[str]:
    """Has the drone itself gone past the fence or above the ceiling?

    check_command() stops orders that aim outside the limits. This looks at
    where the drone actually is, which drift or a speed order can change.
    The fence is centred on the pad at (0, 0), as in check_command().
    """
    pose = vehicle["pose"]  # already checked by _position_known()
    problems = []
    if math.hypot(pose["x"], pose["y"]) > config.GEOFENCE_RADIUS_M:
        problems.append("geofence_breach")
    if pose["z"] > config.ALTITUDE_CEILING_M:
        problems.append("altitude_ceiling")
    return problems


def _launch_problems(vehicle, environment, dock, vehicle_ok, environment_ok, dock_ok) -> List[str]:
    """What's stopping a takeoff right now? Only asked while on the ground.

    Each check only runs when its information can be trusted. If it can't,
    the drone is blocked anyway and the "stale" or "missing" reason already
    explains why, so we don't pile on guesses made from bad data.
    """
    problems = []
    if vehicle_ok:
        if vehicle.get("grounded") is not True:
            problems.append("not_grounded")
        if vehicle.get("armed") is not False:
            # Motors already spinning on the ground: something else is going on.
            problems.append("motors_armed")
        if dock_ok and not _on_pad(vehicle, dock):
            problems.append("not_on_pad")
    if environment_ok:
        # In the air these are emergencies. On the ground the drone simply
        # waits on the pad until they clear, instead of taking off into a
        # storm and having to land again straight away.
        if environment.get("comm_ok") is not True:
            problems.append("comm_loss")
        if environment.get("weather") not in config.SAFE_WEATHER:
            problems.append("weather_hazard")
    return problems


def assess(snapshot: dict, now_ns: int) -> SafetyAssessment:
    """Look at what's happening and decide what the drone may do.

    snapshot: everything we know right now, in the team's shared format
    now_ns:   the current pretend time

    Big rule: if we don't know something, we say no. We never guess that
    things are fine.
    """
    reasons = []      # short words explaining our answer
    blocked = set()   # actions we are NOT allowing
    emergency = False
    abort = False

    # Pull out the parts we care about. If a part is missing we use an
    # empty box instead, so the code below doesn't crash.
    vehicle = snapshot.get("vehicle") or {}          # where the drone is
    battery = snapshot.get("battery") or {}          # how much charge is left
    environment = snapshot.get("environment") or {}  # people, cart, weather, camera, signal
    dock = snapshot.get("dock") or {}                # the landing pad
    context = snapshot.get("context") or {}          # what the drone is up to

    # Can we trust each piece?
    vehicle_fresh = _fresh(vehicle, now_ns)
    # Fresh data with no readable position still means we don't know where it is.
    vehicle_ok = vehicle_fresh and _position_known(vehicle)
    # A reading that can't be real is treated the same as no reading at all.
    percent = battery.get("percent")
    battery_ok = _fresh(battery, now_ns) and _valid_percent(percent)
    environment_ok = _fresh(environment, now_ns)
    dock_ok = _fresh(dock, now_ns)

    # Is the drone currently in the air? Rules are different on the ground.
    flight_active = bool(context.get("flight_active"))

    # Is it actually sitting on the ground? This is a stricter question than
    # "not flying": the motors may still be on (just landed, or about to take
    # off). We only say yes when fresh data clearly says so.
    grounded = (
        vehicle_fresh
        and vehicle.get("grounded") is True
        and vehicle.get("airborne") is not True
    )

    # Work out the battery situation once, so we don't repeat ourselves.
    battery_critical = battery_ok and percent <= config.BATTERY_CRITICAL_PCT
    battery_low = battery_ok and percent <= config.BATTERY_LOW_PCT
    battery_recovered = battery_ok and percent >= config.BATTERY_RECOVERED_PCT

    # ---------- LEVEL 1: EMERGENCY ----------
    # Only while flying. On the ground there's nothing to land, we just
    # don't let it take off.
    if flight_active:
        if battery_critical:
            emergency = True
            reasons.append("critical_battery")
        if not vehicle_ok:
            # We don't know where it is anymore.
            emergency = True
            reasons.append("stale_vehicle")
        if not battery_ok:
            # We don't know how much charge is left.
            emergency = True
            reasons.append("stale_battery")
        if environment.get("comm_ok") is not True:
            # Nobody can send it orders anymore.
            emergency = True
            reasons.append("comm_loss")
        if environment_ok and environment.get("weather") not in config.SAFE_WEATHER:
            emergency = True
            reasons.append("weather_hazard")
        # The trip home has a 60-second limit, counted from the first time it
        # started. Retries don't reset it, so a drone that can never line up
        # with the pad lands where it is instead of retrying forever.
        if _return_deadline_passed(context.get("return_started_ns"), now_ns):
            emergency = True
            reasons.append("return_deadline")

    # ---------- LEVEL 2: ABORT ----------
    # Less serious than an emergency, so we skip this if it's already one.
    if not emergency:
        if context.get("operator_abort"):
            # A person pressed the stop button.
            abort = True
            reasons.append("operator_abort")
        if context.get("pending_command_failure"):
            # The last order didn't go through, so stop and rethink.
            abort = True
            reasons.append("command_rejected")
        if _launch_timed_out(context, now_ns):
            # The takeoff climb is taking far too long: give up and come home.
            abort = True
            reasons.append("launch_timeout")
        # Docking's own timeouts (30 s per attempt, 5 s search) live in
        # docking_controller.py and abort through Docking's "abort" phase.
        # Safety's 60 s return deadline above caps the whole trip home.

    # ---------- LEVEL 3: RESTRICTIONS ----------
    # Here we block only the actions each problem actually affects,
    # instead of shutting everything down.

    if context.get("operator_abort_unacknowledged") is True:
        # The operator stopped the mission and hasn't said OK yet (contract
        # section 7). The stop itself is the one-tick "operator_abort" above;
        # until it is acknowledged the drone goes home and stays home: no
        # chasing birds, no new takeoff. Coming home and landing stay allowed.
        blocked.update(("launch", "tracking"))
        reasons.append("operator_abort_unacknowledged")

    # Past the fence or above the ceiling in flight: stop chasing and come
    # home. Docking turns the blocked tracking into a return request, and
    # holding, approach and descent stay allowed so it can get back.
    if flight_active and vehicle_ok:
        outside = _position_problems(vehicle)
        if outside:
            blocked.update(("launch", "tracking"))
            reasons.extend(outside)

    if battery_low:
        # Not enough charge to fly around, but enough to come home and land.
        blocked.update(("launch", "tracking"))
        reasons.append("low_battery")

    if not environment_ok:
        # We can't see what's going on around the drone, so no flying.
        blocked.update(("launch", "tracking", "approach", "descent"))
        reasons.append("missing_environment")
    else:
        # Note: "is not False" means anything other than a clear "no" counts
        # as a problem. A missing or misspelled field blocks the action
        # instead of quietly slipping through.
        if environment.get("people_nearby") is not False:
            blocked.update(("launch", "tracking", "approach", "descent"))
            reasons.append("people_nearby")

        if environment.get("cart_moving") is not False:
            # Can't land on a moving cart.
            blocked.update(("launch", "tracking", "approach", "descent"))
            reasons.append("cart_moving")

        if environment.get("camera_ok") is not True:
            # Can't chase a bird it can't see, but it can still land,
            # because landing uses the pad sensors instead.
            blocked.update(("launch", "tracking"))
            reasons.append("camera_failure")

    if not dock_ok:
        # We don't know where the landing pad is.
        blocked.update(("approach", "descent"))
        reasons.append("missing_pad")
    elif dock.get("alignment_valid") is not True:
        # We know where the pad is, but the drone isn't lined up with it,
        # so it can fly over but must not come down.
        blocked.add("descent")
        reasons.append("invalid_alignment")

    if not vehicle_ok:
        # No idea where the drone is: nothing is safe.
        blocked.update(ACTIONS)
        reasons.append("stale_vehicle")

    if not battery_ok:
        blocked.update(("launch", "tracking", "approach", "descent"))
        reasons.append("stale_battery")

    # Taking off needs a well-charged battery, not just a not-low one.
    if not battery_recovered:
        blocked.add("launch")

    # ---------- LAUNCH CHECKS (on the ground only) ----------
    # Takeoff also needs: on the ground, motors off, sitting on the pad,
    # signal OK and safe weather. We only check this on the ground, so these
    # reasons never get mixed into the reasons for coming home mid-flight.
    # Missing pad data already blocks launch through "missing_pad".
    if not flight_active:
        launch_problems = _launch_problems(
            vehicle, environment, dock, vehicle_ok, environment_ok, dock_ok
        )
        if launch_problems or not dock_ok:
            blocked.add("launch")
        reasons.extend(launch_problems)

    # An emergency stops everything, including holding still.
    # An abort stops flying around, but holding still is still allowed,
    # because the drone has to stop somehow.
    if emergency:
        blocked.update(ACTIONS)
    elif abort:
        blocked.update(("launch", "tracking", "approach", "descent"))

    # ---------- LEVEL 4: PROCEED ----------
    # Anything we didn't block is allowed.
    permissions = {action: action not in blocked for action in ACTIONS}

    return SafetyAssessment(
        permissions=permissions,
        emergency=emergency,
        abort=abort,
        battery_low=battery_low,
        battery_critical=battery_critical,
        battery_recovered=battery_recovered,
        grounded=grounded,
        # dict.fromkeys keeps the order but removes repeats, so the same
        # reason doesn't show up twice.
        reasons=tuple(dict.fromkeys(reasons)),
        timestamp_ns=now_ns,
    )
