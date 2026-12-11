"""Coordinator resource ownership on normal and interrupted runs."""
import pytest

from state_machine import run_loop


@pytest.mark.parametrize("failure", [None, "startup", "read", "policy"])
def test_camera_is_closed_on_every_exit(monkeypatch, failure):
    cameras = []
    original = run_loop.ComputerVision

    class Camera(original):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            self.stops = 0
            cameras.append(self)

        def start_camera(self, *args, **kwargs):
            super().start_camera(*args, **kwargs)
            if failure == "startup":
                raise RuntimeError("injected startup failure")

        def read_due(self, now_ns):
            if failure == "read":
                raise RuntimeError("injected read failure")
            return super().read_due(now_ns)

        def stop_camera(self):
            self.stops += 1
            super().stop_camera()

    monkeypatch.setattr(run_loop, "ComputerVision", Camera)
    if failure == "policy":
        def fail(*args, **kwargs):
            raise RuntimeError("injected policy failure")
        monkeypatch.setattr(run_loop, "assess", fail)
    if failure:
        with pytest.raises(RuntimeError, match="injected"):
            run_loop.run_world(1000)
    else:
        run_loop.run_world(1000)
    assert len(cameras) == 1
    assert cameras[0].stops == 1
    assert cameras[0]._source is None
    assert cameras[0].frame is None
    assert cameras[0].gray_frame is None


def test_cv_records_reach_sink_without_mutating_returned_evidence():
    from copy import deepcopy
    received = []

    def sink(record):
        received.append(deepcopy(record))
        record["Details"].clear()

    result = run_loop.run_world(1000, cv_logger=sink)
    records = result["cv_records"]
    assert records == received
    events = [record["Details"]["event"] for record in records]
    assert events[0] == "camera_started"
    assert events[-1] == "camera_stopped"
    observations = [r["Details"] for r in records if r["Details"]["event"] == "observation"]
    assert len(observations) == 10
    assert [r["timestamp_ns"] for r in observations] == list(range(0, 1_000_000_000, 100_000_000))
    assert all(r["State"] in {s.value for s in run_loop.State} for r in records)


def test_cv_records_are_isolated_between_runs():
    first = run_loop.run_world(500)["cv_records"]
    second = run_loop.run_world(500)["cv_records"]
    assert first == second
    first[0]["Details"].clear()
    assert second[0]["Details"]
