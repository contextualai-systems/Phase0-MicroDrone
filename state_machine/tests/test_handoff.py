"""Repeatable Phase 0 handoff checks; no wall-clock sleeps or repository logs."""
import logging
import runpy
import sys

import pytest

from state_machine import run_loop
from state_machine.demos import DEMOS
from universal_log import Universal_log as shared_log


@pytest.mark.parametrize("demo", sorted(DEMOS))
def test_demo_results_are_repeatable_and_independent_of_pacing(monkeypatch, demo):
    scenario, duration = DEMOS[demo]
    sleeps = []
    monkeypatch.setattr(run_loop.time, "sleep", sleeps.append)
    first = run_loop.run_world(duration, scenario=scenario)
    repeated = run_loop.run_world(duration, scenario=scenario)
    paced = run_loop.run_world(duration, scenario=scenario, real_time=True)
    assert first == repeated == paced
    assert len(sleeps) == len(paced["statuses"])
    assert all(delay == 0.1 for delay in sleeps)
    assert paced["statuses"][-1].outcome is not None
    assert paced["cv_records"][-1]["Details"]["event"] == "camera_stopped"


@pytest.mark.parametrize("no_log", [True, False])
def test_cli_log_switch_covers_all_modules(monkeypatch, tmp_path, capsys, no_log):
    # Give every adapter the same isolated named logger and temporary output root.
    logger = logging.Logger("universal_log")
    original_get_logger = logging.getLogger
    monkeypatch.setattr(logging, "getLogger",
                        lambda name=None: logger if name == "universal_log" else original_get_logger(name))
    monkeypatch.setattr(shared_log, "__file__", str(tmp_path / "Universal_log.py"))
    monkeypatch.setattr(run_loop.time, "sleep", lambda _: None)
    monkeypatch.setattr(sys, "argv", ["run_loop", "full_cycle"] + (["--no-log"] if no_log else []))
    # runpy executes the real CLI; avoid reusing the already imported module.
    monkeypatch.delitem(sys.modules, "state_machine.run_loop")
    try:
        runpy.run_module("state_machine.run_loop", run_name="__main__")
        for handler in logger.handlers:
            handler.flush()
        paths = list(tmp_path.rglob("*.log"))
        if no_log:
            assert not paths
            assert not logger.handlers
        else:
            assert len(paths) == 1
            content = paths[0].read_text(encoding="utf-8")
            for module in ["state_machine", "MOTION", "safety", "CV"]:
                assert f'"module":"{module}"' in content
            assert '"event":"camera_stopped"' in content
        assert "DOCKED -> IDLE" in capsys.readouterr().out
    finally:
        for handler in logger.handlers:
            handler.close()
