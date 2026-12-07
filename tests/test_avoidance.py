import unittest

import numpy as np

from drone_swarm.avoidance import execute, schedule_paths
from drone_swarm.experiments import scenario
from drone_swarm.simulation import SAFE, metrics


class AvoidanceChecks(unittest.TestCase):
    def test_staggering_resolves_crossing(self):
        start, goal = scenario("crossing")
        baseline, _ = execute(start, goal, .05, "baseline")
        reference = schedule_paths(start, goal, .05)
        np.testing.assert_array_equal(reference[0], start)
        self.assertLess(metrics(baseline)[0], SAFE)
        self.assertGreaterEqual(metrics(reference)[0], SAFE)
        actual, arrival = execute(start, goal, .05, "centralized", reference)
        self.assertIsNotNone(arrival)
        self.assertGreaterEqual(metrics(actual)[0], SAFE)

    def test_reactive_grid_to_helix_settles_with_clearance(self):
        start, goal = scenario("grid-helix")
        history, arrival = execute(start, goal, .05, "reactive")
        self.assertIsNotNone(arrival)
        self.assertGreaterEqual(metrics(history)[0], SAFE)

    def test_expanded_helix_allows_a_shared_stress_case(self):
        start, goal = scenario("grid-helix-expanded")
        baseline, _ = execute(start, goal, .05, "baseline")
        self.assertLess(metrics(baseline)[0], SAFE)
        reference = schedule_paths(start, goal, .05)
        self.assertGreaterEqual(metrics(reference)[0], SAFE)
        for method in ("centralized", "reactive", "hybrid"):
            with self.subTest(method=method):
                update_times = []
                planned = reference if method != "reactive" else None
                history, arrival = execute(start, goal, .05, method, planned,
                                           update_times=update_times)
                self.assertIsNotNone(arrival)
                self.assertGreaterEqual(metrics(history)[0], SAFE)
                self.assertEqual(len(update_times), len(history) - 1)
