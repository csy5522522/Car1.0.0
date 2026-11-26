from copy import deepcopy
from collections import deque
import unittest

from competition.perception import PhotoEvidence, SerialScanner


VALID_CODE = "156+123+516+231"
SIZE = [320, 240]


class Clock:
    def __init__(self):
        self.time = 10.

    def now(self):
        return self.time

    def sleep(self, seconds):
        self.time += seconds


def model(offset=0):
    return {"h": [[1, 0, offset], [0, 1, 0], [0, 0, 1]],
            "src": [[1, 1], [310, 1], [310, 230], [1, 230]],
            "image_size": SIZE, "intrinsics_id": "test", "validated": True,
            "validation": {"passed": True}}


def material(center, color=1, track=1, height=20):
    return {"center_px": center, "color": color, "track_id": track,
            "backend": "color", "stable": True, "learned": True, "bbox": [0, 0, 20, height]}


def location(plane, roi, **extra):
    return {"plane": plane, "roi_px": roi, "anchor_validated": True, **extra}


class FrameSource:
    def __init__(self, clock):
        self.clock = clock
        self.frames = deque()
        self.last = {}
        self.mode = None
        self.settings = {"intrinsics": {"id": "test"}, "planes": {
            "raw": model(), "cargo": model(), "process": model(), "process_top": model(),
            "storage": model(), "stack": model(), "stack_top": model(-10)}}

    def prepare(self, *, task=False, ring_plane=None):
        self.mode = task, ring_plane

    def __call__(self):
        if self.frames:
            self.last = self.frames.popleft()
            self.last["observation"].setdefault("timestamp", self.clock.now())
        return self.last

    def add(self, frame, objects=(), rings=(), qr="", source="LIVE_CAMERA"):
        self.frames.append({"source": source, "camera_ready": True,
                            "settings": self.settings, "ring_plane": "process",
                            "observation": {"frame_id": frame, "size": SIZE,
                                            "qr": {"raw": qr}, "detector": {"ready": True},
                                            "detections": objects, "rings": rings}})


class Tests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.frames = FrameSource(self.clock)
        sites = {"raw": location("raw", [10, 10, 60, 60]),
                 "cargo": {"1": location("cargo", [90, 90, 30, 30])},
                 "process": {"1": location("process_top", [30, 30, 30, 30], ring_roi_px=[30, 30, 30, 30])},
                 "storage": {"1": location("stack", [30, 30, 30, 30], ring_roi_px=[30, 30, 30, 30])},
                 "stack": {"1": location("stack_top", [30, 30, 40, 30], min_shift_px=7,
                                          min_box_height_gain_px=10)}}
        self.photo = PhotoEvidence(self.frames, sites, clock=self.clock.now, sleep=self.clock.sleep)

    def deadline(self):
        return self.clock.now() + .2

    def test_qr_needs_consistent_distinct_live_frames(self):
        self.frames.add(1, qr=VALID_CODE)
        self.frames.add(1, qr=VALID_CODE)
        with self.assertRaises(TimeoutError):
            self.photo.read_task(self.deadline())
        self.frames.add(2, qr=VALID_CODE)
        self.frames.add(3, qr=VALID_CODE)
        self.assertEqual(self.photo.read_task(self.deadline()), VALID_CODE)
        self.assertEqual(self.frames.mode, (True, None))
        self.frames.add(4, qr=VALID_CODE, source="IMAGE_REPLAY")
        with self.assertRaisesRegex(ValueError, "实时"):
            self.photo.read_task(self.deadline())

    def test_pick_selects_intended_color_and_needs_positive_destination(self):
        op = {"kind": "pick", "station": "raw", "cargo": 1, "color": 1}
        green = material([62, 60], color=4, track=2)
        self.frames.add(6, [material([20, 20]), green])
        before = self.photo.observe_target(op, self.deadline())
        self.assertEqual((before.x_mm, before.y_mm, before.plane), (20., 20., "raw"))
        self.frames.add(7, [green])
        self.frames.add(8, [green])
        self.assertFalse(self.photo.verify_transfer(op, before, self.deadline()))
        cargo = material([101, 101], track=3)
        self.frames.add(9, [green, cargo])
        self.frames.add(10, [green, cargo])
        self.assertTrue(self.photo.verify_transfer(op, before, self.deadline()))

    def test_process_rejects_wrong_digit_and_observes_correct_ring_plane(self):
        op = {"kind": "place", "station": "process", "slot": 1, "cargo": 1, "color": 1}
        cargo = material([101, 101], track=3)
        ring = {"center_px": [45, 45], "slot": 2, "perspective_corrected": True}
        self.frames.add(1, [cargo], [ring])
        with self.assertRaises(TimeoutError):
            self.photo.observe_target(op, self.deadline())
        self.frames.add(2, [cargo], [dict(ring, slot=1)])
        before = self.photo.observe_target(op, self.deadline())
        self.assertTrue(before.ring_confirmed)
        self.assertEqual(before.plane, "process")
        self.assertEqual(self.frames.mode, (False, "process"))

    def test_stack_unchanged_lower_material_cannot_confirm_placement(self):
        op = {"kind": "place", "station": "storage", "slot": 1, "level": 1, "cargo": 1, "color": 1}
        bottom = material([41, 47], track=2)
        self.frames.add(4, [bottom, material([101, 101], track=3)])
        before = self.photo.observe_target(op, self.deadline())
        self.frames.add(5, [bottom])
        self.frames.add(6, [bottom])
        self.assertFalse(self.photo.verify_transfer(op, before, self.deadline()))
        shifted = material([51, 47], track=4)
        self.frames.add(7, [shifted])
        self.frames.add(8, [shifted])
        self.assertFalse(self.photo.verify_transfer(op, before, self.deadline()))
        upper = material([51, 47], track=4, height=34)
        self.frames.add(9, [upper])
        self.frames.add(10, [upper])
        self.assertTrue(self.photo.verify_transfer(op, before, self.deadline()))
        self.frames.add(11, [bottom, shifted])
        self.frames.add(12, [bottom, shifted])
        self.assertTrue(self.photo.verify_transfer(op, before, self.deadline()))

    def test_projection_rejects_unvalidated_calibration(self):
        settings = deepcopy(self.frames.settings)
        settings["planes"]["raw"]["validated"] = False
        with self.assertRaisesRegex(ValueError, "独立点"):
            self.photo._projection(settings, "raw", (20, 20), SIZE)


class Stream:
    data = b""

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, count):
        read, self.data = self.data[:count], self.data[count:]
        return read

    def reset_input_buffer(self):
        self.data = b""


class ScannerTests(unittest.TestCase):
    def test_serial_task_is_bounded_complete_ascii_line(self):
        serial = Stream()
        reader = SerialScanner(stream=serial)
        serial.data = (VALID_CODE + "\r\n").encode()
        reader.reset()
        self.assertIsNone(reader.poll())
        serial.data = b"?\r\n" + (VALID_CODE[:6]).encode()
        self.assertIsNone(reader.poll())
        serial.data = (VALID_CODE[6:] + "\r\n").encode()
        self.assertEqual(reader.poll(), VALID_CODE)
        serial.data = b"0" * 80 + (VALID_CODE + "\r\n").encode()
        self.assertIsNone(reader.poll())


if __name__ == "__main__":
    unittest.main()
