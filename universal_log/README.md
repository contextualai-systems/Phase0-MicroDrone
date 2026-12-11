# Universal Log

Universal Log is a lightweight Python utility for recording structured state updates from a drone or similar system. It validates each log entry as a JSON object, writes a timestamped message to a log file, and can optionally echo the same output to the terminal.

## What it does

Each log entry is expected to be a dictionary with the following shape:

```python
{
    "State": "TRACKING",
    "Timestamp": "2026-10-09T16:00:00Z",
    "Details": {
        "altitude": 12.4,
        "battery": 88,
        "mode": "autonomous"
    }
}
```

The logger then creates a message in this format:

```text
[timestamp] STATE: {"altitude":12.4,"battery":88,"mode":"autonomous"}
```

It stores the entry in a per-run log file and optionally prints it to the console.
If `Timestamp` is omitted, Universal Log generates one in UTC. If `State` is
omitted, it defaults to `UNKNOWN`. Known states log at `INFO`; any other state
logs at `ERROR`.

## Supported states

```text
IDLE
TRACKING
HOVERING
DOCKED
DOCKING_INIT
DOCKING_APPROACH
ABORT
EMERGENCY_LAND
```

Any other state is treated as an unexpected/error condition.

## Requirements

- Python 3.12 or 3.14 (the versions used by Universal Log CI)
- Standard library only (`json`, `logging`, `datetime`, `pathlib`)

## Usage

Import the class and create log entries from your application:

```python
from universal_log.Universal_log import UniversalLog

UniversalLog(
    {
        "State": "TRACKING",
        "Timestamp": "2026-10-09T16:00:00Z",
        "Details": {
            "altitude": 12.4,
            "battery": 88,
            "speed": 3.6,
        },
    },
    print_to_terminal=True,
)
```

When an application creates a `UniversalLog` entry, the logger will:

- validate the input as a JSON object
- ensure `Details` is a dictionary
- write the log entry to
  `universal_log/logs/logged_states_<YYYYMMDD>_<HHMMSS>_<microseconds>.log`
- print the message to the terminal if `print_to_terminal=True`

The `logs` directory is created automatically when the first log entry is
written. Generated files are ignored by Git, while `logs/.gitkeep` keeps the
directory in the repository. Each Python logger run reuses one file handler,
so entries in a process share the same run file.

## Component integration

Computer Vision can send observations through the shared bridge:

```python
from cv.universal_logging import log_entry

log_entry({
    "State": "TRACKING",
    "Details": {
        "module": "CV",
        "event": "observation",
        "source_id": "synthetic",
    },
})
```

Motion can preserve its `LogSink` interface and write the same log format:

```python
from motion_engine.universal_logging import UniversalLogSink

logger = UniversalLogSink()
logger.log(
    "MOTION",
    "move_to",
    state="TRACKING",
    fields={"x": 2.0, "y": 1.0},
    t=1.5,
)
```

Motion entries include `module`, `event`, `t`, `fields`,
`synthetic_truth`, and `decision` in `Details`. The `t` value is Motion
simulation time; the outer timestamp is the wall-clock emission time.

## Testing

Run the shared logger tests from the repository root with:

```sh
python -m pytest motion_engine/tests/test_universal_logging.py -v
```

The overall Universal Log behavior is tested by
`motion_engine/tests/test_universal_logging.py`. The test module exercises the
real shared logger through the Motion and Computer Vision adapters instead of
testing only standalone sample entries.

The main test interactions are:

- `UniversalLogSink` converts motion log records into `{"State", "Details"}`
  dictionaries and sends them to `UniversalLog`.
- The tests compare adapter output with `MemoryLogSink` records to confirm that
  motion events, decisions, timestamps, and synthetic-truth data are preserved.
- `cv/universal_logging.py` loads and calls the shared `UniversalLog` class,
  allowing CV and Motion entries to be written into the same logger run file.
- Tests verify state enums, missing or unknown states, compact JSON details,
  non-JSON-safe values, per-run file creation, and cross-module logging.
- Unknown states are expected to produce `ERROR` log records, while known states
  such as `TRACKING`, `HOVERING`, and `DOCKING_APPROACH` produce `INFO` records.

The CV test suite also includes
`tests/test_computer_vision.py::test_real_universal_log_writes_observations`,
which runs real CV observations through the adapter and confirms that they are
written by `UniversalLog` rather than only collected in memory.

Tests replace the shared logger's normal handlers with temporary file handlers
when needed, so test output does not add generated files to `universal_log/logs`.
The logger's real file-handler behavior is still exercised and its output format
is verified. To create a log in the repository's `logs` directory, run an
application entry point that calls `UniversalLog` without replacing its file
handler; the tests intentionally do not leave a persistent log there.

## Error handling

The class raises `TypeError` or `ValueError` for malformed input:

- `TypeError` if the incoming log entry is not a dictionary
- `ValueError` if `State` is present but is not a nonempty string
- `ValueError` if `Timestamp` is present but is not a nonempty valid ISO 8601 string
- `TypeError` if `Details` is not a dictionary
- `TypeError` or `ValueError` if `Details` contains unsupported types, non-string
  keys, or non-finite floats

This makes it easy to catch malformed log input early.

## Notes

This project is designed as a reusable logging helper. Applications can import
`UniversalLog` and write entries through the same interface.