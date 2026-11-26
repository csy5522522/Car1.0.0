import math
import struct
import unittest

from competition.config import EXAMPLE, load, validate
from competition.navigation import Field, Navigator, angular_error, rotate
from competition.simulation import simulate


class TestChassis:
    def __init__(self):
        self.enabled = False
        self.lease = False
        self.position = 0
        self.speed = 0
        self.commands = []

    def request(self, cmd, data=b"", **kwargs):
        self.commands.append((cmd, data))
        if cmd == 0x0F:
            self.enabled = True
        if cmd == 0x06:
            self.enabled = False
            self.speed = 0
        if cmd == 0x10:
            self.speed = struct.unpack_from("<i", data)[0]
            self.position += round(self.speed * .05)
        if cmd == 0x3B:
            flags = int(self.enabled) | (int(self.lease and self.enabled) << 7)
            reply = bytearray(54)
            struct.pack_into("<H", reply, 6, flags)
            struct.pack_into("<iiiiii", reply, 14, self.speed, 0, 0, self.position, 0, 0)
            return reply
        return b"\0\0"


class RoundAndArenaTests(unittest.TestCase):
    def setUp(self):
        self.config = load(EXAMPLE)
        self.statuses = []

    def test_task_round_from_either_start_and_matching_storage_layers(self):
        for start in (1, 2):
            with self.subTest(start=start):
                self.config["start_zone"] = start
                self.statuses.clear()
                run = simulate(self.config, "156+231+651+312", [(2075, 1650, 25)],
                               None, self.statuses.append)
                self.assertEqual(run.storage, {2: [1, 1], 3: [5, 5], 1: [6, 6]})
                self.assertEqual((run.status.picks, run.status.places), (12, 12))
                self.assertEqual(run.navigation.current, "start")
                self.assertLess(run.status.elapsed, 180)
                self.assertTrue(run.navigation.halted)

    def test_rejected_transfer_is_not_counted(self):
        for fault, expected in [("pick", (0, 0)), ("place", (3, 0)), ("timeout", (0, 0))]:
            self.statuses.clear()
            with self.subTest(fault=fault), self.assertRaises(RuntimeError if fault != "timeout" else TimeoutError):
                simulate(self.config, "156+123+516+231", [], fault, self.statuses.append)
            self.assertEqual((self.statuses[-1]["picks"], self.statuses[-1]["places"]), expected)
            self.assertEqual(self.statuses[-1]["phase"], "中止")

    def test_blocked_start_cancels_before_any_material_score(self):
        with self.assertRaisesRegex(ValueError, "没有可用路线"):
            simulate(self.config, "156+123+516+231", [(2250, 2250, 25)], None, self.statuses.append)
        self.assertEqual(self.statuses[-1]["phase"], "中止")
        self.assertEqual(self.statuses[-1]["task"], "")

    def test_transit_rejects_yellow_square_and_obstacle(self):
        nav = Navigator(None, None, self.config["navigation"], 1)
        field = Field(nav.config, nav.stations, [(2075, 1650, 25)])
        self.assertFalse(field.clear((950, 1200), (950, 1650), field.transit))
        self.assertFalse(field.clear((2075, 1200), (2075, 2075), field.transit))
        self.assertTrue(field.clear((2075, 1200), (1200, 1200), field.transit))
        self.assertFalse(field.clear((2250, 2250), (2250, 2250), field.turn))

    def test_map_transform_respects_facing_after_computing_odometry_origin(self):
        nav = Navigator(None, None, self.config["navigation"], 1)
        nav.origin = (20, 200, 90)
        x, y, angle = nav._pose((20, 300, 90))
        self.assertEqual((x, y, angle), (2150, 2250, 180))
        self.assertAlmostEqual(math.hypot(*rotate(42, -41, 39)), math.hypot(42, 41))
        self.assertEqual(angular_error(0, 359), 1)

    def test_unmeasured_configuration_disallows_robot_mode(self):
        validate(self.config)
        with self.assertRaisesRegex(ValueError, "尚未实测"):
            validate(self.config, live=True)

    def test_velocity_feedback_reaches_target_with_short_leases_and_verified_stop(self):
        chassis = TestChassis()
        elapsed = 0.

        def pause(duration):
            nonlocal elapsed
            elapsed += duration

        config = self.config["navigation"]
        nav = Navigator(chassis, None, config, 1, clock=lambda: elapsed, pause=pause)
        nav.origin = (0, 0, 0)
        nav.field = Field(config, nav.stations)
        nav._move((2130, 2250), 180, 5, lambda **kwargs: None)
        leases = [struct.unpack("<iiiI", data)[3] for cmd, data in chassis.commands if cmd == 0x10]
        self.assertTrue(leases)
        self.assertEqual(set(leases), {150})
        self.assertFalse(chassis.enabled)
        self.assertAlmostEqual(chassis.position / 10, 120, delta=4)

    def test_expired_velocity_lease_does_not_resume_automatically(self):
        chassis = TestChassis()
        chassis.lease = True
        config = self.config["navigation"]
        nav = Navigator(chassis, None, config, 1, clock=lambda: 0)
        with self.assertRaisesRegex(RuntimeError, "租约失效"):
            nav._move((2130, 2250), 180, 5, lambda **kwargs: None)
        self.assertNotIn(0x10, [cmd for cmd, _ in chassis.commands])
        self.assertFalse(chassis.enabled)


if __name__ == "__main__":
    unittest.main()
