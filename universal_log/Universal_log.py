"""Shared logging utility for recording drone state and detail dictionaries."""

# These imports provide UTC timestamps, JSON serialization, Python logging,
# and cross-platform path handling.
from datetime import datetime, timezone
import json
import logging
from pathlib import Path


# States that represent normal or expected drone operation.
# Any state not in this set is logged as an error.
KNOWN_STATES = {
    "IDLE",
    "TRACKING",
    "HOVERING",
    "DOCKED",
    "DOCKING_INIT",
    "DOCKING_APPROACH",
    "ABORT",
    "EMERGENCY_LAND",
}


class UniversalLog:
    """Validate one log entry and send it to the shared Universal Log logger."""

    def __init__(self, info, print_to_terminal=False):
        # The public input format is a dictionary because JSON objects are
        # represented as dictionaries in Python.
        if not isinstance(info, dict):
            raise TypeError("Each log entry must be a JSON object")

        # Use a caller-provided timestamp when present; otherwise stamp the
        # entry with the current UTC time in ISO 8601 format.
        state = info.get("State", "UNKNOWN")
        timestamp = info.get("Timestamp") or datetime.now(timezone.utc).isoformat(
            timespec="milliseconds"
        )

        # Details must also be a dictionary so they can be serialized safely
        # as a JSON object.
        details = info.get("Details", {})
        if not isinstance(details, dict):
            raise TypeError("'Details' must be a JSON object")

        # Use compact JSON separators so the log remains a short, single line.
        details_json = json.dumps(details, separators=(",", ":"))
        message = f"[{timestamp}] {state}: {details_json}"

        # Known states are informational; unexpected states are error records.
        level = logging.INFO if state in KNOWN_STATES else logging.ERROR

        # All components that use this name share the same Python logger.
        logger = logging.getLogger("universal_log")
        logger.setLevel(logging.INFO)
        # Prevent duplicate copies of the message from a parent/root logger.
        logger.propagate = False
        formatter = logging.Formatter("%(message)s")

        # Create one file handler per logger/run. The unique timestamp in the
        # filename separates each run, and "x" mode prevents overwriting.
        if not any(isinstance(handler, logging.FileHandler) for handler in logger.handlers):
            run_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            log_directory = Path(__file__).with_name("logs")
            log_directory.mkdir(parents=True, exist_ok=True)
            file_handler = logging.FileHandler(
                log_directory / f"logged_states_{run_id}.log",
                mode="x",
                encoding="utf-8",
            )
            file_handler.setFormatter(formatter)
            logger.addHandler(file_handler)

        # The optional console handler is remembered on the logger so a later
        # call can add or remove it without creating duplicates.
        console_handler = getattr(logger, "_universal_console_handler", None)
        if print_to_terminal and console_handler is None:
            console_handler = logging.StreamHandler()
            console_handler.setFormatter(formatter)
            logger._universal_console_handler = console_handler
            logger.addHandler(console_handler)
        elif not print_to_terminal and console_handler is not None:
            logger.removeHandler(console_handler)
            console_handler.close()
            logger._universal_console_handler = None

        # Finally emit the timestamped, JSON-formatted message at the selected
        # INFO or ERROR level.
        logger.log(level, message)