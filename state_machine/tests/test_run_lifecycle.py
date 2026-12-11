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
