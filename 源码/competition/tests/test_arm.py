"""Offline CY-RPP framing, transfer ordering and failure-path regression tests."""

from struct import pack, unpack_from
from time import monotonic
from types import SimpleNamespace
import unittest

from competition.arm import Arm, TARGET_KEYS, make_frame, validate_arm_config


def taught_config():
    return {
        "schema": 1, "model": "CY-RPP", "calibration_verified": True, "port": "test",
        "r_limits_mm": [110, 230], "z_limits_mm": [40, 240], "stow_rzy": [115, 239, 0],
        "open_permyriad": 8000, "close_permyriad": 300, "raw_recheck_mm": 1,
        "cargo": {"1": [145, 100, 90], "2": [155, 100, 90], "3": [165, 100, 90]},
        "targets": {key: {"plane": "raw", "rzy": [180, 50, -28], "reference_xy_mm": [106, 53],
                          "correction": [1, 0, 0, .4], "max_offset_mm": 4}
                    for key in TARGET_KEYS},
    }


class FakeArmPort:
    def __init__(self):
        self.position = [115000, 239000, 0]
        self.commands = []
        self.buffer = bytearray()
        self.fail_motion = False
        self.fake_arrival = False

    @property
    def in_waiting(self):
        return len(self.buffer)

    def reset_input_buffer(self):
        self.buffer.clear()

    def read(self, length):
        length = min(length, 5)
        result = self.buffer[:length]
        del self.buffer[:length]
        return result

    def write(self, request):
        seq, cmd = request[3:5]
        data = request[6:-2]
        self.commands.append((cmd, bytes(data)))
        response = b"\0"
        event = b""
        if cmd == 0x12:
            response = b"\0\x01" + pack("<iiii", 256000, 154000, 258000, 226000)
        elif cmd == 0x05:
            response = bytes((0, 7, 7, 2, 0, 0, 2, 0, 0, 0))
        elif cmd == 0x2B:
            response = b"\0\x07" + pack("<iii", *self.position)
        elif cmd == 0x02:
            axis, target = unpack_from("<Bi", data)
            event = make_frame(seq, 0x90, b"\x02\x02\x00\x00")
            if self.fail_motion:
                event = make_frame(seq, 0x90, b"\x02\x03\x06\x04")
            elif not self.fake_arrival:
                self.position[axis] = target
        elif cmd == 0x0E:
            response += data + b"\x23\x05"
        self.buffer.extend(b"\x00\xAA\x01" + make_frame(seq, cmd | 0x80, response) + event)
        return len(request)


class ArmTests(unittest.TestCase):
    operation = {"kind": "pick", "station": "raw", "color": 1, "cargo": 1, "level": 0}

    @staticmethod
    def target(x, frame=1):
        return SimpleNamespace(x_mm=x, y_mm=54, color=1, plane="raw", slot=None, frame_id=frame,
                               timestamp=monotonic(), ring_confirmed=False)

    def controller(self, refresh_x=108):
        port = FakeArmPort()
        arm = Arm(taught_config(), lambda _operation, _deadline: self.target(refresh_x, 2), serial_port=port)
        arm.preflight()
        self.assertEqual([cmd for cmd, _ in port.commands], [0x12, 0x05, 0x2B])
        arm.start(monotonic() + 1, lambda: None)
        return arm, port

    def test_vendor_frames(self):
        self.assertEqual(make_frame(1, 1), bytes.fromhex("AA 55 01 01 01 00 51 88"))
        self.assertEqual(make_frame(3, 2, pack("<Bi", 1, 243000)),
                         bytes.fromhex("AA 55 01 03 02 05 01 38 B5 03 00 45 56"))

    def test_taught_route_compensates_and_returns_to_stow(self):
        arm, port = self.controller()
        arm.transfer(self.operation, self.target(108), monotonic() + 1, lambda moving=False: None)
        moves = [unpack_from("<Bi", data) for cmd, data in port.commands if cmd == 2]
        self.assertEqual(moves[:3], [(2, -27600), (0, 182000), (1, 50000)])
        self.assertEqual(port.position, list(arm.stow))
        self.assertEqual([unpack_from("<H", data)[0] for cmd, data in port.commands if cmd == 0x0E],
                         [8000, 300, 8000])

    def test_shift_and_out_of_range(self):
        arm, port = self.controller(109.5)
        with self.assertRaisesRegex(RuntimeError, "转盘目标已移动"):
            arm.transfer(self.operation, self.target(108), monotonic() + 1, lambda moving=False: None)
        self.assertNotIn((2, pack("<Bi", 1, 50000)), port.commands)
        arm.halt()
        self.assertIn((4, b""), port.commands)
        arm, port = self.controller()
        with self.assertRaisesRegex(RuntimeError, "视觉补偿区"):
            arm.transfer(self.operation, self.target(200), monotonic() + 1, lambda moving=False: None)
        self.assertNotIn(2, [item[0] for item in port.commands])

    def test_ack_cannot_replace_a_success_event_or_actual_position(self):
        for attribute, message in (("fail_motion", "点位任务失败"), ("fake_arrival", "实测位置不一致")):
            with self.subTest(attribute):
                arm, port = self.controller()
                setattr(port, attribute, True)
                with self.assertRaisesRegex(RuntimeError, message):
                    arm.transfer(self.operation, self.target(108), monotonic() + 1, lambda moving=False: None)
                self.assertNotIn((0x0E, pack("<H", 300)), port.commands)

    def test_config_must_be_calibrated(self):
        config = taught_config()
        config["calibration_verified"] = False
        with self.assertRaisesRegex(ValueError, "完成机械臂轨迹标定"):
            validate_arm_config(config)


if __name__ == "__main__":
    unittest.main()
