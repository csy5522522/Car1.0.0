import unittest

from competition.maixcam_serial import LineReader, SerialVision, VisionRequests, encode
from competition.perception import Target


PICK = {"kind": "pick", "station": "raw", "color": 1, "cargo": 2, "level": 0}
PLACE = {"kind": "place", "station": "storage", "color": 1, "cargo": 2, "slot": 3, "level": 1}


class Camera:
    def __init__(self, clock):
        self.clock = clock
        self.frame = 0
        self.baseline = None

    def preflight(self):
        pass

    def check_capture(self, deadline):
        pass

    def read_task(self, deadline):
        return "156+123+516+231"

    def observe_target(self, operation, deadline):
        self.frame += 1
        return Target(10., 20., operation["color"], operation["slot"], self.frame,
                      self.clock(), "raw" if operation["station"] == "raw" else "stack",
                      5, (120., 80.), False, 35.)

    def verify_transfer(self, operation, before, deadline):
        self.baseline = before
        return operation["kind"] == "pick"


class Loopback:
    def __init__(self, service):
        self.service = service
        self.pending = b""
        self.reader = LineReader()
        self.deliver = True

    @property
    def in_waiting(self):
        return min(32, len(self.pending))

    def write(self, packet):
        for request in self.reader.feed(packet):
            response = self.service.handle(request)
            if self.deliver:
                self.pending += encode(dict(response, id="0" * 32)) + encode(response)
        return len(packet)

    def read(self, size):
        value, self.pending = self.pending[:size], self.pending[size:]
        return value


class MaixSerialTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        device = Camera(lambda: self.now + 1000)
        self.service = VisionRequests(device, clock=device.clock)
        self.stream = Loopback(self.service)
        self.client = SerialVision(self.stream, clock=lambda: self.now, sleep=self.advance)

    def advance(self, duration):
        self.now += duration

    def test_fragmented_corrupt_and_oversized_frames(self):
        reader = LineReader()
        good = encode({"a": 1})
        bad = good.replace(b'"a":1', b'"a":2')
        self.assertEqual(list(reader.feed(b"x" * 5000 + b"\n" + bad + good[:10])), [])
        self.assertEqual(list(reader.feed(good[10:])), [{"a": 1}])

    def test_serial_workflow_and_older_baseline_after_refresh(self):
        with self.assertRaisesRegex(ValueError, "标定"):
            self.client.observe_target(PICK, self.now + 2)
        self.client.preflight()
        self.client.check_capture(self.now + 2)
        self.assertEqual(self.client.read_task(self.now + 2), "156+123+516+231")
        before = self.client.observe_target(PICK, self.now + 2)
        newer = self.client.observe_target(PICK, self.now + 2)
        self.assertGreater(newer.frame_id, before.frame_id)
        self.assertLess(self.now - before.timestamp, .4)
        self.assertNotEqual(before.timestamp, self.service.vision.clock())
        with self.assertRaisesRegex(ValueError, "不匹配"):
            self.client.verify_transfer(PLACE, before, self.now + 2)
        self.assertTrue(self.client.verify_transfer(PICK, before, self.now + 2))
        self.assertEqual(self.service.vision.baseline.frame_id, before.frame_id)
        with self.assertRaisesRegex(ValueError, "不匹配"):
            self.client.verify_transfer(PICK, before, self.now + 2)
        stack = self.client.observe_target(PLACE, self.now + 2)
        self.assertFalse(self.client.verify_transfer(PLACE, stack, self.now + 2))

    def test_expired_baseline_and_no_reply(self):
        self.client.preflight()
        before = self.client.observe_target(PICK, self.now + 2)
        self.advance(21)
        with self.assertRaisesRegex(ValueError, "过期"):
            self.client.verify_transfer(PICK, before, self.now + 2)
        self.stream.deliver = False
        with self.assertRaisesRegex(TimeoutError, "串口应答超时"):
            self.client.read_task(self.now + .3)
