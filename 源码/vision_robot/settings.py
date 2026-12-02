from copy import deepcopy
import json
import math
from pathlib import Path
import threading

COLOR_NAMES = {1: "红", 2: "黄", 3: "蓝", 4: "绿", 5: "黑", 6: "浅蓝"}
COLOR_BGR = {1: (60, 60, 235), 2: (40, 220, 240), 3: (220, 80, 40),
             4: (60, 190, 50), 5: (100, 100, 100), 6: (230, 210, 90)}
PLANE_NAMES = {"raw": "转盘取料面", "process": "粗加工面",
               "storage": "暂存平面", "stack": "第一层物料顶面",
               "process_top": "粗加工物料顶面", "stack_top": "两层码垛顶面",
               "cargo": "车载物料顶面"}

DEFAULTS = {
    "schema": 1,
    "camera": {"device": "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_2.0_Camera-video-index0",
               "width": 640, "height": 480, "fps": 30, "rotation_deg": 0},
    "vision": {"min_area": 180, "max_area_ratio": .65, "stable_frames": 4,
               "stable_px": 3.0, "max_frame_age": .4, "roi": None},
    "detector": {"backend": "yolo", "model": "models/yolo11n-seg.pt", "imgsz": 320,
                 "confidence": .35, "iou": .5, "max_det": 20, "material_model": False},
    "colors": {
        "1": {"h": [[0, 11], [168, 179]], "s": [100, 255], "v": [45, 255], "learned": False},
        "2": {"h": [[17, 38]], "s": [85, 255], "v": [70, 255], "learned": False},
        "3": {"h": [[96, 135]], "s": [110, 255], "v": [35, 255], "learned": False},
        "4": {"h": [[38, 94]], "s": [60, 255], "v": [35, 255], "learned": False},
        "5": {"h": [[0, 179]], "s": [0, 255], "v": [0, 65], "learned": False},
        "6": {"h": [[79, 112]], "s": [35, 195], "v": [105, 255], "learned": False},
    },
    "intrinsics": None,
    "board": {"cols": 9, "rows": 6, "square_mm": 20.0},
    "planes": {},
    "active_plane": "raw",
    "references": {},
    "digit_templates": {},
    "target": {"kind": "color", "color": 1, "slot": 1, "reference": "pick"},
}


def finite_number(value, name, low=-10000, high=10000):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError(name + "必须为数值")
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError(name + "超出范围")
    return float(value)


class Settings:
    def __init__(self, directory):
        self.directory = Path(directory).expanduser().resolve()
        self.directory.mkdir(parents=True, exist_ok=True)
        self.path = self.directory / "settings.json"
        self.lock = threading.RLock()
        self.version = 0
        self.data = deepcopy(DEFAULTS)
        if self.path.exists():
            saved = json.loads(self.path.read_text(encoding="utf-8"))
            if saved.get("schema") != 1:
                raise ValueError("配置版本不兼容")
            for key in self.data:
                if key in saved:
                    self.data[key] = saved[key]
            self.data["camera"] = {**DEFAULTS["camera"], **saved.get("camera", {})}
            self.data["vision"] = {**DEFAULTS["vision"], **saved.get("vision", {})}
            self.data["detector"] = {**deepcopy(DEFAULTS["detector"]), **saved.get("detector", {})}

    def snapshot(self):
        with self.lock:
            return deepcopy(self.data)

    def update(self, function):
        with self.lock:
            candidate = deepcopy(self.data)
            result = function(candidate)
            encoded = json.dumps(candidate, ensure_ascii=False, indent=2, allow_nan=False)
            temp = self.path.with_suffix(".json.tmp")
            temp.write_text(encoded, encoding="utf-8")
            temp.replace(self.path)
            self.data = candidate
            self.version += 1
            return result
