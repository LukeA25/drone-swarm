import unittest

import numpy as np

from drone_swarm.avoidance import PlanningError
from drone_swarm.controller import DT, HEADER, Inbox, Link, request_formation
from drone_swarm.experiments import scenario


class ControllerChecks(unittest.TestCase):
    def test_shared_link_serializes_messages(self):
        link = Link("fast")
        first = link.send("test", 0, 12)
        second = link.send("test", 0, 12)
        self.assertAlmostEqual(second - first, 8 * (HEADER.size + 12) / link.bitrate)

    def test_onboard_uses_only_delivered_fresh_observations(self):
        inbox = Inbox(2)
        position = np.zeros(3)
        velocity = np.array([1., 0., 0.])
        np.testing.assert_array_equal(inbox.correction(0, position, velocity, 0.), position)
        inbox.receive(1, .1, [1., .1, 0., -1., 0., 0.])
        self.assertGreater(np.linalg.norm(inbox.correction(0, position, velocity, .2)), 0)
        for now in (0., .8):
            np.testing.assert_array_equal(inbox.correction(0, position, velocity, now), position)

    def test_request_counts_serialization_and_readiness(self):
        start, target = scenario("crossing")
        run = request_formation(start, "crossing", "centralized", "fast", slots=target)
        self.assertEqual(run.summary["status"], "clear")
        self.assertGreater(run.summary["command_bytes"], 0)
        self.assertEqual(run.summary["telemetry_bytes"], 0)
        order = ("request_s", "planning_finished_s", "commands_delivered_s", "ready_s",
                 "commit_delivered_s", "launch_s", "first_motion_s", "settled_s")
        times = [run.events[key] for key in order]
        self.assertEqual(times, sorted(times))

    def test_failed_plan_does_not_launch(self):
        def fail(*args):
            raise PlanningError()

        start, target = scenario("crossing")
        run = request_formation(start, "crossing", "centralized", "fast", slots=target, planner=fail)
        self.assertEqual(run.summary["status"], "planning_failed")
        self.assertEqual(run.summary["command_bytes"], 0)
        self.assertNotIn("launch_s", run.events)

    def test_onboard_compute_delay_holds_previous_command(self):
        start, target = scenario("crossing")
        run = request_formation(start, "crossing", "onboard", "fast", slots=target,
                                onboard_compute_delay_s=DT)
        np.testing.assert_array_equal(run.history[1], start)
        self.assertGreater(np.linalg.norm(run.history[2] - start), 0.)
        self.assertAlmostEqual(run.events["first_motion_s"] - run.events["launch_s"], 2 * DT)
