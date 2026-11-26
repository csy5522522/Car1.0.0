from copy import deepcopy
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest

import cv2
import numpy as np

from vision_robot.server import Application
from vision_robot.settings import DEFAULTS, Settings
from vision_robot.vision import Tracker, VisionEngine
from vision_robot.yolo import YoloSegmenter, check_model_path


class Tensor:
    def __init__(self, value):
        self.value = np.asarray(value)

    def cpu(self):
        return self

    def numpy(self):
        return self.value


class Boxes:
    def __init__(self, classes, scores):
        self.cls, self.conf = Tensor(classes), Tensor(scores)

    def __len__(self):
        return len(self.cls.value)


class Segmentation(unittest.TestCase):
    def setUp(self):
        self.settings = deepcopy(DEFAULTS)
        self.image = np.full((180, 240, 3), 245, np.uint8)
        self.image[30:100, 20:160] = (0, 0, 220)

    def engine(self, masks, classes=None):
        classes = classes or list(range(len(masks)))
        class Segmenter:
            status = {"backend": "yolo", "ready": True, "inference_ms": 1}

            def segment(inner, image, options):
                return [{"mask": mask, "class_id": category, "class_name": "material",
                         "confidence": .91} for mask, category in zip(masks, classes)]
        return VisionEngine(Segmenter())

    def test_touching_same_color_objects_remain_separate_yolo_instances(self):
        left = np.zeros(self.image.shape[:2], np.uint8)
        right = left.copy()
        left[30:100, 20:90] = 1
        right[30:100, 90:160] = 1
        _, result = self.engine([left, right], [0, 0]).analyze(self.image, self.settings, 1, False)
        self.assertEqual(len(result["detections"]), 2)
        for detection in result["detections"]:
            self.assertEqual(detection["backend"], "yolo")
            self.assertEqual(detection["color"], 1)
            self.assertEqual(detection["area"], 4900)
            self.assertEqual(detection["confidence"], .91)
            self.assertTrue(detection["contours_px"])

    def test_roi_clips_mask_and_centroid_in_original_coordinates(self):
        mask = np.zeros(self.image.shape[:2], np.uint8)
        mask[30:100, 20:160] = 1
        self.settings["vision"]["roi"] = [50, 40, 50, 40]
        _, result = self.engine([mask]).analyze(self.image, self.settings, 1, False)
        detection = result["detections"][0]
        self.assertEqual(detection["bbox"], [50, 40, 50, 40])
        np.testing.assert_allclose(detection["center_px"], [74.5, 59.5])
        self.assertEqual(detection["area"], 2000)

    def test_hole_is_preserved_and_excluded_from_mask_area(self):
        mask = np.zeros(self.image.shape[:2], np.uint8)
        mask[30:100, 20:100] = 1
        mask[50:70, 40:60] = 0
        _, result = self.engine([mask]).analyze(self.image, self.settings, 1, False)
        detection = result["detections"][0]
        self.assertEqual(len(detection["contours_px"]), 2)
        self.assertEqual(detection["area"], 5200)

    def test_unmatched_color_is_unknown_instead_of_fabricated_red(self):
        image = np.full_like(self.image, 245)
        mask = np.zeros(image.shape[:2], np.uint8)
        mask[30:100, 20:100] = 1
        _, result = self.engine([mask]).analyze(image, self.settings, 1, False)
        detection = result["detections"][0]
        self.assertEqual(detection["color"], 0)
        self.assertFalse(detection["learned"])

    def test_generic_model_cannot_be_reported_as_valid_material_target(self):
        chosen = {"color": 1, "area": 2000, "center_px": [50, 50], "plane_mm": [1, 2],
                  "backend": "yolo", "material_model": False, "learned": True, "stable": True}
        result = VisionEngine.select_target([chosen], [], self.settings, (240, 180), "K1")
        self.assertFalse(result["valid"])
        self.assertIn("通用YOLO", result["note"])

    def test_class_identity_prevents_cross_class_track_reuse(self):
        tracker = Tracker()
        first = [{"color": 0, "class_id": 1, "area": 2000, "center_px": [50, 50]}]
        second = [{"color": 0, "class_id": 2, "area": 2000, "center_px": [50, 50]}]
        tracker.update(first, 1)
        tracker.update(second, 1.1)
        self.assertNotEqual(first[0]["track_id"], second[0]["track_id"])


class Adapter(unittest.TestCase):
    def predict(self, mask, classes=(0,), task="segment", missing_masks=False):
        test = self
        class Model:
            def __init__(inner, path, **kwargs):
                inner.task = task

            def predict(inner, **kwargs):
                test.assertTrue(kwargs["retina_masks"])
                test.assertFalse(kwargs["rect"])
                return [SimpleNamespace(boxes=Boxes(classes, [.9] * len(classes)),
                                        masks=None if missing_masks else SimpleNamespace(data=Tensor(mask)),
                                        names={0: "material"})]
        with tempfile.TemporaryDirectory() as folder:
            checkpoint = Path(folder, "fixture-seg.pt")
            checkpoint.write_bytes(b"test double, not a real model")
            segmenter = YoloSegmenter(Model)
            options = {**DEFAULTS["detector"], "model": str(checkpoint)}
            result = segmenter.segment(np.zeros((100, 120, 3), np.uint8), options)
            return result, segmenter.status

    def test_mask_and_confidence_are_converted_to_plain_data(self):
        result, status = self.predict(np.ones((1, 100, 120)))
        self.assertEqual(result[0]["mask"].shape, (100, 120))
        self.assertEqual(result[0]["class_name"], "material")
        self.assertEqual(result[0]["confidence"], .9)
        self.assertTrue(status["ready"])

    def test_detect_only_model_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "分割权重"):
            self.predict(np.ones((1, 100, 120)), task="detect")

    def test_letterbox_misalignment_is_not_silently_resized(self):
        with self.assertRaisesRegex(ValueError, "未对齐"):
            self.predict(np.ones((1, 80, 120)))

    def test_boxes_without_masks_are_an_error(self):
        with self.assertRaisesRegex(ValueError, "没有分割掩膜"):
            self.predict(None, missing_masks=True)

    def test_missing_model_does_not_fall_back_to_color(self):
        segmenter = YoloSegmenter()
        with self.assertRaises(ValueError):
            segmenter.segment(np.zeros((100, 100, 3), np.uint8),
                              {**DEFAULTS["detector"], "model": "not-present-seg.pt"})
        self.assertFalse(segmenter.status["ready"])
        self.assertEqual(segmenter.status["backend"], "yolo")

    def test_fixed_ncnn_size_must_match_configuration(self):
        with tempfile.TemporaryDirectory() as folder:
            for name in ('model.ncnn.param', 'model.ncnn.bin'):
                Path(folder, name).write_bytes(b'fixture')
            Path(folder, 'metadata.yaml').write_text('task: segment\nimgsz: [320, 320]\n', encoding='utf-8')
            self.assertEqual(check_model_path(folder, 320), Path(folder).resolve())
            with self.assertRaisesRegex(ValueError, '固定输入尺寸'):
                check_model_path(folder, 640)


class Configuration(unittest.TestCase):
    def test_old_settings_gain_yolo_defaults_without_losing_calibration(self):
        with tempfile.TemporaryDirectory() as folder:
            old = deepcopy(DEFAULTS)
            del old["detector"]
            old["intrinsics"] = {"id": "preserved"}
            Path(folder, "settings.json").write_text(json.dumps(old), encoding="utf-8")
            loaded = Settings(folder).snapshot()
            self.assertEqual(loaded["detector"]["backend"], "yolo")
            self.assertEqual(loaded["intrinsics"]["id"], "preserved")

    def test_invalid_options_do_not_change_saved_configuration(self):
        with tempfile.TemporaryDirectory() as folder:
            app = Application(Settings(folder))
            before = app.settings.snapshot()
            for invalid in [{"backend": "bogus"}, {"imgsz": 321}, {"confidence": float('nan')},
                            {"material_model": "yes"}, {"model": "missing-model.pt"}]:
                with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                    app.mutate("/api/detector/options", invalid)
                self.assertEqual(before, app.settings.snapshot())

    def test_error_preview_remains_available_and_has_no_old_detections(self):
        with tempfile.TemporaryDirectory() as folder:
            image = Path(folder, "image.jpg")
            cv2.imwrite(str(image), np.full((180, 240, 3), 245, np.uint8))
            settings = Settings(Path(folder, "state"))
            settings.update(lambda data:data["detector"].update(model="missing-model.pt"))
            app = Application(settings, image=image)
            try:
                app.start()
                deadline = time.monotonic() + 3
                while not app.error and time.monotonic() < deadline:
                    time.sleep(.02)
                state = app.state()
                self.assertTrue(state["error"])
                self.assertTrue(state["capture_ready"])
                self.assertFalse(state["camera_ready"])
                self.assertFalse(state["observation"]["target"]["valid"])
                self.assertEqual(state["observation"]["detections"], [])
                self.assertIsNotNone(app.jpeg)
            finally:
                app.close()


if __name__ == '__main__':
    unittest.main()
