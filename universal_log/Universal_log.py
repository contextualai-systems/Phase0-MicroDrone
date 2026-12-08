"""Shared logging utility for recording drone state and detail dictionaries."""

# These imports provide UTC timestamps, JSON serialization, Python logging,
# and cross-platform path handling.
from datetime import datetime, timezone
import json
import logging
import math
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


def _validate_timestamp(timestamp):
    """Validate that a caller-provided timestamp is an ISO 8601 string."""
    iso_timestamp = timestamp[:-1] + "+00:00" if timestamp.endswith("Z") else timestamp
    try:
        datetime.fromisoformat(iso_timestamp)
    except ValueError as exc:
        raise ValueError("'Timestamp' must be a valid ISO 8601 string") from exc


def _validate_json_value(value, path):
    """Reject values that plain json.dumps would not preserve as JSON data."""
    if value is None or isinstance(value, (bool, int, str)):
        return
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError(f"{path} contains a non-finite float")
        return
    if isinstance(value, list):
        for index, item in enumerate(value):
            _validate_json_value(item, f"{path}[{index}]")
        return
    if isinstance(value, dict):
        for key, item in value.items():
            if not isinstance(key, str):
                raise TypeError(f"{path} keys must be strings")
            _validate_json_value(item, f"{path}.{key}")
        return
    raise TypeError(f"{path} contains unsupported JSON value type: {type(value).__name__}")


class UniversalLog:
    """Validate one log entry and send it to the shared Universal Log logger."""

    def __init__(self, info, print_to_terminal=False):
        # The public input format is a dictionary because JSON objects are
        # represented as dictionaries in Python.
        if not isinstance(info, dict):
            raise TypeError("Each log entry must be a JSON object")

        # Use a caller-provided timestamp when present; otherwise stamp the
        # entry with the current UTC time in ISO 8601 format.
        if "State" in info:
            state = info["State"]
            if not isinstance(state, str) or not state.strip():
                raise ValueError("'State' must be a nonempty string")
        else:
            state = "UNKNOWN"

        if "Timestamp" in info:
            timestamp = info["Timestamp"]
            if not isinstance(timestamp, str) or not timestamp.strip():
                raise ValueError("'Timestamp' must be a nonempty ISO 8601 string")
            _validate_timestamp(timestamp)
        else:
            timestamp = datetime.now(timezone.utc).isoformat(timespec="milliseconds")

        # Details must also be a dictionary so they can be serialized safely
        # as a JSON object.
        details = info.get("Details", {})
        if not isinstance(details, dict):
            raise TypeError("'Details' must be a JSON object")
        _validate_json_value(details, "Details")

        # Use compact JSON separators so the log remains a short, single line.
        details_json = json.dumps(details, separators=(",", ":"), allow_nan=False)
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