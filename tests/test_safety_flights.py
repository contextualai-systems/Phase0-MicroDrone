"""Whole pretend flights: does the drone actually get back down safely?

Other Safety tests check one moment. These run the full loop, change
something in mid-air, and follow the drone until it is on the ground.

Run from the main project folder:
    python -m unittest tests.test_safety_flights -v
"""

import unittest
from unittest import mock

import state_machine.run_loop as run_loop
from motion_engine.motion_stubs import Pose
from state_machine.state_machine import State

CHANGE_MS = 8000  # by now the drone is in the air, following the bird
BIRD_COMES = (0, {"bird": {"detected": True, "type": "hawk", "distance_m": 20.0}})
BIRD_LEAVES = (CHANGE_MS + 1000, {"bird": {"detected": False}})  # so it doesn't take off again


def fly(duration_ms, extra=(), move_to=None):
    """Run one flight. move_to={"x": 170} shoves the drone there in mid-air."""

    class PushedDrone(run_loop.MotionStub):
        pushed = False

        def step(self, dt, now_ns=None):
            result = super().step(dt, now_ns=now_ns)
            if move_to and not self.pushed and now_ns >= CHANGE_MS * 1_000_000:
                p = self._pose
                where = {"x": p.x, "y": p.y, "z": p.z, "yaw_deg": p.yaw_deg, **move_to}
                self._pose = Pose(**where)
                self.pushed = True
            return result

    with mock.patch.object(run_loop, "MotionStub", PushedDrone):
        return run_loop.run_world(duration_ms, scenario=[BIRD_COMES, *extra])


def reasons(result):
    return {reason for event in result["safety_events"] for reason in event.reasons}


class TestFlightsOutsideTheLimits(unittest.TestCase):
    def assert_came_home(self, result):
        states = [new for _, _, new, _ in result["transitions"]]
        turned_back = [t for t, _, new, _ in result["transitions"] if new == State.DOCKING_INIT]
        # It must turn back because of the limit, before the bird leaves.
        self.assertTrue(turned_back and turned_back[0] < BIRD_LEAVES[0], turned_back)
        self.assertIn(State.DOCKED, states)
        self.assertEqual(states[-1], State.IDLE)
        self.assertNotIn(State.EMERGENCY_LAND, states)
        drone = result["vehicle"]
        self.assertTrue(drone.grounded)
        self.assertFalse(drone.armed)
        self.assertAlmostEqual(drone.pose.x, 0.0, delta=0.25)
        self.assertAlmostEqual(drone.pose.y, 0.0, delta=0.25)

    def test_past_the_fence_comes_home(self):
        result = fly(60_000, extra=[BIRD_LEAVES], move_to={"x": 170.0})
        self.assertIn("geofence_breach", reasons(result))
        self.assert_came_home(result)

    def test_above_the_ceiling_comes_home(self):
        result = fly(45_000, extra=[BIRD_LEAVES], move_to={"z": 40.0})
        self.assertIn("altitude_ceiling", reasons(result))
        self.assert_came_home(result)


class TestFlightsWithABrokenBattery(unittest.TestCase):
    def test_impossible_reading_lands_right_away(self):
        for percent in (150, float("nan")):
            with self.subTest(percent=percent):
                result = fly(20_000, extra=[(CHANGE_MS, {"battery": {"percent": percent}})])
                self.assertIn("stale_battery", reasons(result))
                self.assertEqual(result["statuses"][-1].state, State.EMERGENCY_LAND)
                self.assertTrue(result["vehicle"].grounded)
                self.assertFalse(result["vehicle"].armed)


if __name__ == "__main__":
    unittest.main()
