
import argparse
import copy
import time
import dataclasses

from docking.states.docking_controller import DockingController, DockingInput, PadObservation
from safety_layer.config import MAX_OBSERVATION_AGE_S, NS_PER_S
from state_machine.contracts import MissionStatus
from state_machine.demos import DEMO_SCENARIO, DEMOS, BIRD_GONE
from safety_layer.safety_policy import assess
from safety_layer.contracts import SafetyEvent
from state_machine.state_machine import State, step
from universal_log.Universal_log import UniversalLog
from motion_engine.contracts import Command, MotionCommandType, Pose, SimulationClock
from motion_engine.motion_stubs import MotionLimits, MotionStub
from motion_engine.safety_adapter import check_for_motion
from motion_engine.universal_logging import UniversalLogSink
from cv.computer_vision import ComputerVision

TICK_HZ = 10
TICK_MS = 1000 // TICK_HZ  # 100 ms per tick

VALIDITY_NS = 200_000_000  # a Motion command lasts 0.2 s unless it is renewed
PAD = Pose(0, 0, 0, 0)     # the fixed landing pad, on the ground at the origin

# used for when CV has no sample yet
BIRD_UNAVAILABLE = {"detected": None, "type": None, "distance_m": None, "valid": False, "timestamp_ns": None, "reason": "no_sample"}



# Motion runs these once; they are never renewed and have no expiry
ONE_SHOT_KINDS = {MotionCommandType.DISARM, MotionCommandType.EMERGENCY_LAND}



def build_temp_fixture(scenario, duration_ms):
    currentBird = BIRD_GONE
    segments = []

    for tick in range(duration_ms // TICK_MS):
        time_ms = tick * TICK_MS
        for event_time_ms, event in scenario:
            if event_time_ms == time_ms and "bird" in event:
                # Merge into a new dict: earlier frames (and BIRD_GONE) share the old one
                currentBird = {**currentBird, **event["bird"]}
                if currentBird["detected"] is False:
                    currentBird["type"] = None
                    currentBird["distance_m"] = None
        segments.append({
            "frames": 1, "camera_ok": True, "bird": currentBird
        })

    fixture = {
        "scenario_id": "demo",
        "fps": TICK_HZ,
        "loop": False,
        "appearance": "bird",
        "segments": segments
    }
    
    return fixture


# How every drone should be initialized: default values - 
def init_world() -> dict:
    return {
        "bird": BIRD_UNAVAILABLE.copy(),
        "battery": {"percent": 100, "valid": True},
        "environment": {
            "people_nearby": False,
            "cart_moving": False,
            "weather": "clear",
            "camera_ok": True,
            "comm_ok": True,
            "valid": True
        },
        "dock": {
            "pad_pose": PAD.to_dict(),  # the fixed pad, so step() can check the drone is resting on it
            "alignment_valid": True,
            "valid": True
        },
    }


# Arm and take off. Called once, when the mission goes IDLE -> HOVERING.
# Motion rejects a reused command id, so each launch gets its own number.
def launch_drone(motion, clock, state, reason, launch_number, assessment, checks=None):
    now = clock.timestamp_ns
    commands = [
        Command(f"arm-{launch_number}", MotionCommandType.ARM, state.value, now, None, "state_machine", reason),
        Command(f"takeoff-{launch_number}", MotionCommandType.TAKEOFF, state.value, now, None, "state_machine", reason,
                target=Pose(0, 0, 5.0, 0)),
    ]
    acks = []
    for command in commands:
        requested = command
        command, decision = check_for_motion(command, assessment, now)
        if checks is not None:
            checks.append((requested, decision))  # for this tick's Safety log entry
        ack = motion.submit(command, now)
        if not ack.accepted:
            raise RuntimeError(f"Motion rejected {command.command_id}: {ack.reason}")
        acks.append(ack)
    return acks


# True while the takeoff climb is still going. Sending any other command during
# the climb replaces the takeoff and leaves the drone stuck near the ground.
# It waits for the full takeoff altitude, not Motion's 0.25 m arrival tolerance:
# a HOVER sent inside that tolerance would hold the drone at about 4.8 m.
def still_climbing(vehicle) -> bool:
    return (vehicle.active_kind == MotionCommandType.TAKEOFF
            and vehicle.target is not None and vehicle.pose.z < vehicle.target.z)


# Launch progress for MissionStatus (INTEGRATION_README.md section 2): "none" outside a launch,
# "climbing" until the takeoff reaches its altitude, then "complete" until the mission leaves HOVERING.
# "arming" never shows: launch_drone() sends ARM and TAKEOFF on the same tick.
def current_launch_phase(launching, vehicle) -> str:
    if not launching:
        return "none"
    if still_climbing(vehicle):
        return "climbing"
    return "complete"


# How the run ended, for the last tick's MissionStatus. Proposal: INTEGRATION_README.md section 10
# asks to tell completed, interrupted and failed runs apart, but doesn't define them.
# Back on the pad is "completed", ABORT or EMERGENCY_LAND is "failed", and any other
# state means time ran out mid-mission ("interrupted").
def run_outcome(state) -> str:
    if state in (State.IDLE, State.DOCKED):
        return "completed"
    if state in (State.ABORT, State.EMERGENCY_LAND):
        return "failed"
    return "interrupted"


# Decide which Motion command the mission state wants on this tick.
# vehicle is Motion's feedback from the previous tick (pose, armed, airborne, grounded, ...).
# proposal is Docking's proposed Motion command this tick, or None.
# Return (kind, target) to send or renew a command, or None to send nothing.
#   kind:   a MotionCommandType, e.g. MotionCommandType.HOVER
#   target: a Pose for commands that fly somewhere (e.g. PAD), otherwise None
def wanted_command(state, vehicle, proposal=None):
    match state:
        case State.HOVERING:
            if still_climbing(vehicle):
                return None
            return MotionCommandType.HOVER, None
        case State.DOCKING_INIT:
            return MotionCommandType.HOVER, None
        case State.ABORT:
            return MotionCommandType.STOP, None
        # Docking flies the approach, alignment and descent. When it proposes nothing
        # (the entry tick, after landing, or after a failure), hold instead of leaving the old command running
        case State.DOCKING_APPROACH:
            if proposal is None:
                return MotionCommandType.HOVER, None
            return proposal.kind, proposal.target
        case State.DOCKED:
            if vehicle.armed and vehicle.grounded:
                return MotionCommandType.DISARM, None
        case State.EMERGENCY_LAND:
            return MotionCommandType.EMERGENCY_LAND, None
        case State.IDLE:
            return None
        case State.TRACKING:
            return None
            
    return None


# Send the wanted command to Motion, or renew it if it is the same one as last tick.
# active remembers the last command: {"number": int, "kind": ..., "target": ...}.
# Returns Motion's ack, or None when nothing was sent.
def send_command(motion, clock, active, state, reason, wanted, assessment, checks=None):
    if wanted is None:
        # Forget the last command: Motion rejects an id that is reused after it expired
        active["kind"], active["target"] = None, None
        return None

    kind, target = wanted
    same_as_last = kind == active["kind"] and target == active["target"]
    if same_as_last and kind in ONE_SHOT_KINDS:
        return None  # already sent once
    if not same_as_last:
        active["number"] += 1  # a different command gets a new id

    now = clock.timestamp_ns
    expires = None if kind in ONE_SHOT_KINDS else now + VALIDITY_NS
    command = Command(f"sm-{active['number']}", kind, state.value, now, expires,
                      "state_machine", reason or "renew", target=target)
    requested = command
    command, decision = check_for_motion(command, assessment, now)
    if checks is not None:
        checks.append((requested, decision))  # for this tick's Safety log entry
    ack = motion.submit(command, now)
    if ack.accepted:
        active["kind"], active["target"] = kind, target
    else:
        # Forget it, so the next tick tries again with a new id
        active["kind"], active["target"] = None, None
        print(f"Motion rejected {command.command_id} ({kind.value}): {ack.reason}")
    return ack


# camera_fixture: the path to one of CV's own fixture files (such as cv/scenarios/integration_cycle.json).
# The bird then comes from that file as it is; without it, the bird comes from the scenario's bird events.
def run_world(duration_ms: int, real_time: bool = False, log_transitions: bool = False,
              scenario: list = DEMO_SCENARIO, viewPosition: bool = False, camera_fixture: str | None = None, motion_logger=None,
              safety_logger=None, cv_logger=None):
    world = init_world()
    currState = State.IDLE
    clock = SimulationClock()
    # Same limits Safety uses (safety_layer/config.py), not MotionStub's defaults
    motion = MotionStub(clock=clock, limits=MotionLimits.from_config(), logger=motion_logger)
    docking = DockingController()
    launches = 0
    bird_absent = None
    hover_started = None
    return_started = None    # the return latch: when the mission first committed to returning home
    return_reason = None      # why the return started, or None if no return has started
    launching = False         # True from the launch (IDLE -> HOVERING) until the mission leaves HOVERING
    launch_started = None     # when the current launch began, for Safety's 10 s launch timeout
    state_entered = 0         # when the current state was entered; the mission starts in IDLE at time 0
    active = {"number": 0, "kind": None, "target": None}  # the last command sent to Motion
    vehicle = motion.feedback(clock.timestamp_ns)          # Motion's feedback from the previous tick
    transitions = []
    statuses = []           # every tick's MissionStatus, for debugging and testing
    commands = []            # every new command sent to Motion: (time_ms, kind, accepted, reason)
    last_command_id = None   # so a command renewed every tick is only recorded once
    command_failure = None   # why Motion rejected the previous tick's command, or None; Safety aborts on it
    safety_events = []       # Safety's SafetyEvent for every tick: its answer plus every order it checked
    last_logged_safety = None  # the last SafetyEvent written to safety_logger, so unchanged ticks are skipped
    operator_abort_unacknowledged = False  # an operator stop that hasn't been acknowledged yet (contract section 7)
    records = []

    def record_cv(entry):
        # Keep returned evidence independent of a caller-owned sink's mutations.
        records.append(copy.deepcopy(entry))
        if cv_logger is not None:
            cv_logger(copy.deepcopy(entry))

    # build the camera for the drone
    cv = ComputerVision(
        timestamp_mapper=lambda source_ns: source_ns,  # Explicit shared origin.
        log_sink=record_cv,
    )

    try:
        if camera_fixture is not None:
            cv.start_camera(camera_fixture, camera_id="front")
        else:
            fixture = build_temp_fixture(scenario, duration_ms)
            cv.start_camera(scenario=fixture, camera_id="front")

        for tick in range(duration_ms // TICK_MS):
            current_time_ms = tick * TICK_MS

            # 1. Update what changes in the world at the specified time
            # Operator events aren't world facts: {"operator": {"abort": True}} is a one-tick stop button
            # press, and {"operator": {"acknowledge": True}} is the OK that allows a new takeoff
            operator_abort = False
            for event_time_ms, observation in scenario:
                if current_time_ms == event_time_ms:
                    for section, values in observation.items():
                        if section == "operator":
                            if values.get("abort") is True:
                                operator_abort = True
                                operator_abort_unacknowledged = True
                            if values.get("acknowledge") is True:
                                operator_abort_unacknowledged = False
                            continue
                        world[section].update(values)

            # 2. Run the state machine each tick using a snapshot of current situation
            snapshot = copy.deepcopy(world)
            snapshot["timestamp_ns"] = clock.timestamp_ns
            now_ns = clock.timestamp_ns

            # sets timestamps for each section to get ready for the Safety and Docking checks
            for section in ["battery", "bird", "dock", "environment"]:
                if section in snapshot:
                    snapshot[section]["timestamp_ns"] = now_ns

            snapshot["vehicle"] = vehicle.to_dict()
            snapshot["context"] = {
                "flight_active": vehicle.airborne or vehicle.armed,
                "return_started_ns": return_started,  # for Safety's 60 s return deadline
                "launch_phase": current_launch_phase(launching, vehicle),  # so step() waits for the climb
                "pending_command_failure": command_failure,  # Safety aborts after a rejected command (contract section 6)
                "launch_started_ns": launch_started,  # for Safety's 10 s launch timeout
                "operator_abort": operator_abort,  # True only on the tick the operator pressed stop; Safety aborts
                "operator_abort_unacknowledged": operator_abort_unacknowledged,  # Safety blocks launch and tracking
            }


            # start cv
            cv.set_log_context(state=currState.value)  # Use the actual mission State.value.
            try:
                observation = cv.read_due(now_ns)
            except StopIteration:
                break
            if observation is not None:
                bird = observation.to_bird_snapshot()
            else: 
                bird = BIRD_UNAVAILABLE.copy()

            snapshot["bird"] = bird.copy()


            cv_usable = False
            if bird["valid"] and bird["timestamp_ns"] is not None and now_ns - bird["timestamp_ns"] <= MAX_OBSERVATION_AGE_S * NS_PER_S:
                cv_usable = True
            # remember when the bird went missing
            if bird["valid"] and bird["detected"]:
                bird_absent = None
            elif bird["valid"] and not bird["detected"]:
                if (bird_absent is None):
                    bird_absent = bird["timestamp_ns"]


            snapshot["environment"]["camera_ok"] = snapshot["environment"]["camera_ok"] and cv_usable
            assessment = assess(snapshot, now_ns)
            snapshot["safety"] = dataclasses.asdict(assessment)
        
            # docking
            dockInputs = DockingInput(
                mission_state=currState.value,
                flight_active=snapshot["context"]["flight_active"],
                vehicle=vehicle,
                pad=PadObservation(PAD, now_ns),
                safety=assessment,
                # How far the pad is from the drone (pad minus drone). Synthetic, so it comes from the true poses
                alignment_valid=snapshot["dock"]["alignment_valid"],
                alignment_timestamp_ns=snapshot["dock"]["timestamp_ns"],
                x_error_m=PAD.x - vehicle.pose.x,
                y_error_m=PAD.y - vehicle.pose.y,
                yaw_error_deg=PAD.yaw_deg - vehicle.pose.yaw_deg,
                cart_moving=snapshot["environment"]["cart_moving"],
                environment_valid=snapshot["environment"]["valid"],
                environment_timestamp_ns=snapshot["environment"]["timestamp_ns"],
                bird_detected=snapshot["bird"]["detected"],
                bird_valid=snapshot["bird"]["valid"],
                bird_timestamp_ns=snapshot["bird"]["timestamp_ns"],
                bird_absent_since_ns=bird_absent,
                hover_started_ns=hover_started, 
            )
            dockUpdate = docking.update(dockInputs, now_ns)
            snapshot["docking"] = dockUpdate.to_dict()


            newState, reason = step(currState, snapshot)
            if motion_logger is not None:
                motion.set_log_context(state=newState.value)
            if newState != currState:
                state_entered = now_ns

            # The return latch starts on the first DOCKING_INIT and keeps that time through aborts and
            # retries, so they can't restart the deadline. It clears once the drone is back in IDLE
            # (INTEGRATION_README.md sections 6 and 7)
            if newState == State.DOCKING_INIT and return_started is None:
                return_started = now_ns
                return_reason = dockUpdate.reasons[0] if dockUpdate.reasons else reason
            elif newState == State.IDLE:
                return_started = None
                return_reason = None

            safety_checks = []  # every order Safety checked this tick, for its log entry

            # When the drone launches (IDLE -> HOVERING), arm and take off once
            if currState == State.IDLE and newState == State.HOVERING:
                launches += 1
                launching = True
                launch_started = now_ns
                for ack in launch_drone(motion, clock, newState, reason, launches, assessment, safety_checks):
                    commands.append((current_time_ms, ack.kind, ack.accepted, ack.reason))
                vehicle = motion.feedback(clock.timestamp_ns)  # so the takeoff shows as the active command
            elif newState != State.HOVERING:
                launching = False  # leaving HOVERING ends the launch, even if the climb hadn't finished
                launch_started = None  # and cancels its timeout, so it can't abort a later return

            # Send (or renew) the command this state wants, before Motion moves this tick
            ack = send_command(motion, clock, active, newState, reason, wanted_command(newState, vehicle, dockUpdate.proposed_target), assessment, safety_checks)
            if ack is not None and ack.command_id != last_command_id:
                commands.append((current_time_ms, ack.kind, ack.accepted, ack.reason))
                last_command_id = ack.command_id
            command_failure = None if ack is None or ack.accepted else ack.reason  # Safety reads it next tick

            # Safety's record of this tick: what it allowed, why, and every order it replaced
            # (INTEGRATION_README.md section 10). Logged when the answer changes or an order is replaced.
            safety_event = SafetyEvent.from_checks(assessment, safety_checks)
            safety_events.append(safety_event)
            if safety_logger is not None and safety_event.worth_logging(last_logged_safety):
                safety_logger.log("safety", "safety_event", fields=safety_event.to_dict(),
                                  state=newState.value, t=clock())
                last_logged_safety = safety_event

            # Every tick: move the simulated drone, then read where it is
            motion.step(TICK_MS / 1000, now_ns=clock.timestamp_ns)
            vehicle = motion.feedback(clock.timestamp_ns)

            # Ordinary hover time: starts on the tick the mission is in HOVERING with the launch climb
            # finished, and clears in any other state. Updated after step() so this tick's MissionStatus
            # matches its state; Docking reads it on the next tick.
            if newState == State.HOVERING and not still_climbing(vehicle):
                if hover_started is None:
                    hover_started = now_ns
            else:
                hover_started = None

            statuses.append(
                        MissionStatus(
                            timestamp_ns=clock.timestamp_ns,
                            tick=tick,
                            previous_state=currState,
                            state=newState,
                            reason=reason,
                            state_entered_ns=state_entered,
                            launch_phase=current_launch_phase(launching, vehicle),
                            flight_active=vehicle.airborne or vehicle.armed,
                            bird_absent_since_ns=bird_absent,
                            hover_started_ns=hover_started,
                            return_started_ns=return_started,
                            return_reason=return_reason,
                            pending_command_failure=command_failure,
                            outcome=run_outcome(newState) if tick == duration_ms // TICK_MS - 1 else None,  # only on the last tick
                        ))

            clock.advance(TICK_MS/1000)
            if (viewPosition):
                print(current_time_ms, "z =", vehicle.pose.z, "airborne =", vehicle.airborne)

            # 3. Only log real transitions
            if newState != currState:
                if log_transitions:
                    UniversalLog({
                                    "State": newState.value,
                                    "Details": {
                                        "module": "state_machine",
                                        "timestamp": current_time_ms,
                                        "reason": reason,
                                        "from": currState.value,
                                        "to": newState.value
                                    }
                                }, True)
                transitions.append((current_time_ms, currState, newState, reason))
                currState = newState
            
            if real_time:
                time.sleep(TICK_MS / 1000)  # Sleep for the duration of one tick in seconds

        # A CV fixture that runs out ends the run before duration_ms, so the last tick
        # that ran didn't get the outcome. Give it the outcome now.
        if statuses and statuses[-1].outcome is None:
            statuses[-1] = dataclasses.replace(statuses[-1], outcome=run_outcome(statuses[-1].state))

    finally:
        cv.stop_camera()

    return {
        "transitions": transitions,  # (time_ms, from_state, to_state, reason) for each state change
        "commands": commands,        # (time_ms, kind, accepted, reason) for each new command sent to Motion
        "vehicle": vehicle,          # Motion's feedback after the last tick: pose, armed, airborne, grounded, ...
        "statuses": statuses,        # every tick's MissionStatus, for debugging and testing
        "cv_records": records,    # source-timestamped observations and camera lifecycle events
        "safety_events": safety_events,  # every tick's SafetyEvent: Safety's answer and the orders it checked
    }

if __name__ == "__main__":
    # Pick a demo by name: python3 -m state_machine.run_loop emergency
    parser = argparse.ArgumentParser(description="Run a scripted demo through the state machine and Motion.")
    parser.add_argument("demo", nargs="?", default="full_cycle", choices=sorted(DEMOS),
                        help="which demo to run (default: full_cycle)")
    parser.add_argument("--no-log", action="store_true", help="don't write a log file to universal_log/")
    args = parser.parse_args()

    log_transitions = not args.no_log
    motion_logger = None if args.no_log else UniversalLogSink()
    safety_logger = None if args.no_log else UniversalLogSink()
    cv_logger = None if args.no_log else UniversalLog
    scenario, duration_ms = DEMOS[args.demo]
    result = run_world(duration_ms, True, log_transitions, scenario, False, motion_logger=motion_logger,
                       safety_logger=safety_logger, cv_logger=cv_logger)
    for currentTimeMs, currState, newState, reason in result["transitions"]:
        print(f"({currentTimeMs}ms) {currState.value} -> {newState.value}: Reason: {reason}")


