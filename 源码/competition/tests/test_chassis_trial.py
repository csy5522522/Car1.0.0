from itertools import pairwise
from math import dist
import unittest

from competition.chassis_trial import EXAMPLE, HEADING, NAMES, route, trial_stations
from competition.config import load, validate_radar
from competition.navigation import Field, rotate


class ChassisTrialTests(unittest.TestCase):
    def setUp(self):
        self.config = load(EXAMPLE)
        self.stations = trial_stations(self.config)

    def field(self, *obstacles):
        return Field(self.config["navigation"], self.stations, obstacles)

    def test_empty_route_keeps_every_marked_corner_and_never_rotates(self):
        legs = route(self.field(), NAMES)
        self.assertEqual(list(legs), list(pairwise(NAMES)))
        self.assertEqual(sum(dist(self.stations[a][:2], self.stations[b][:2]) for a, b in legs), 7700)
        for (start, goal), points in legs.items():
            self.assertEqual(points, [(self.stations[goal][:2], HEADING, False)])
            self.assertTrue(self.field().clear(self.stations[start][:2], points[0][0], self.field().transit))
        self.assertAlmostEqual(rotate(0, -100, -HEADING)[0], 100)
        self.assertAlmostEqual(rotate(-100, 0, -HEADING)[1], -100)

    def test_obstruction_detours_but_still_visits_center(self):
        field = self.field((1600, 1200, 37))
        legs = route(field, NAMES)
        points = [self.stations["qr"][:2], *(point for point, _, _ in legs["qr", "center"])]
        self.assertTrue(all(field.clear(a, b, field.transit) for a, b in pairwise(points)))
        self.assertEqual(points[-1], self.stations["center"][:2])
        self.assertGreater(len(points), 2)

    def test_busy_center_rejects_full_run_and_still_allows_qr_only(self):
        field = self.field((1200, 1200, 37))
        with self.assertRaisesRegex(ValueError, "十字中心路点被障碍"):
            route(field, NAMES)
        self.assertEqual(list(route(field, NAMES[:2])), [("start", "qr")])

    def test_zone_one_scan_config_does_not_require_zone_two_calibration(self):
        settings = self.config["radar"]
        settings["expected_pose"]["1"] = [150, 2250, 0]
        validate_radar(settings, (1,), require_coverage=False)
        with self.assertRaisesRegex(ValueError, "覆盖验证"):
            validate_radar(settings, (1,))
        settings["scan_validated"] = True
        validate_radar(settings, (1,))


if __name__ == "__main__":
    unittest.main()
