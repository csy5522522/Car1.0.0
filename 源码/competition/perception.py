"""Read-only task and transfer evidence from the robot's fixed camera."""
from copy import deepcopy
from dataclasses import dataclass
import math
import time

from vision_robot.task import TaskCode, TaskLatch


class CameraState:
    """Analyze the latest USB capture on the relevant plane without changing settings."""

    def __init__(self, application, *, decode_qr=None):
        self.application = application
        self.settings = application.settings.snapshot()
        self.engine = application.engine
        self.decode_qr = decode_qr
        self.mode = (False, None, (), None)
        self.cache_key = None
        self.observation = None
        self.undistortion = None

    def prepare(self, *, task=False, ring_plane=None, color_regions=(), ring_roi=None):
        self.mode = task, ring_plane, color_regions, ring_roi

    def __call__(self):
        if self.application.source != "LIVE_CAMERA":
            return {"source": self.application.source}
        sample = self.application.captured_frame()
        if sample is None:
            return {}
        frame_id, timestamp, image = sample
        key = frame_id, self.mode
        task, ring_plane, color_regions, ring_roi = self.mode
        if key != self.cache_key:
            self.observation = self._analyze(image, task, ring_plane, timestamp, color_regions, ring_roi)
            self.observation.update(frame_id=frame_id, timestamp=timestamp)
            self.cache_key = key
        return {"source": "LIVE_CAMERA", "camera_ready": True, "error": "",
                "settings": self.settings, "observation": self.observation,
                "ring_plane": ring_plane}

    def _analyze(self, image, task, ring_plane, timestamp, color_regions, ring_roi):
        import cv2
        import numpy as np

        if task:
            try:
                if self.decode_qr:
                    raw = self.decode_qr(image)
                else:
                    raw, _, _ = self.engine.qr.detectAndDecode(image)
            except (cv2.error, UnicodeError):
                raw = ""
            return {"qr": {"raw": raw}}
        settings = dict(self.settings, active_plane=ring_plane or "raw")
        intrinsic = settings.get("intrinsics")
        size = (image.shape[1], image.shape[0])
        if not intrinsic or intrinsic["image_size"] != list(size):
            raise ValueError("摄像头内参缺失或实拍分辨率与标定不同")
        if self.undistortion is None:
            matrix = np.asarray(intrinsic["k"], dtype=float)
            distortion = np.asarray(intrinsic["dist"], dtype=float)
            self.undistortion = cv2.initUndistortRectifyMap(matrix, distortion, None, matrix, size, cv2.CV_16SC2)
        image = cv2.remap(image, *self.undistortion, cv2.INTER_LINEAR)
        try:
            _, observation = self.engine.analyze(image, settings, timestamp, check_qr=False,
                                                 check_rings=ring_plane is not None, draw=False,
                                                 color_regions=color_regions, ring_roi=ring_roi)
        except cv2.error as error:
            raise RuntimeError("实时画面分析失败") from error
        return observation


class SerialScanner:
    """Poll CY-SCAN01 UART at its documented 9600 baud without writing to it."""

    def __init__(self, device=None, *, stream=None):
        if stream is None:
            import serial
            stream = serial.Serial(device, 9600, bytesize=8, parity="N", stopbits=1, timeout=0)
        self.stream = stream
        self.pending = bytearray()
        self.discard = False

    def reset(self):
        self.stream.reset_input_buffer()
        self.pending.clear()
        self.discard = False

    def poll(self):
        for byte in self.stream.read(min(int(self.stream.in_waiting), 256)):
            if byte in (10, 13):
                raw = bytes(self.pending)
                self.pending.clear()
                self.discard = False
                try:
                    return TaskCode.parse(raw.decode("ascii")).raw
                except (UnicodeError, ValueError):
                    continue
            if self.discard:
                continue
            if len(self.pending) >= 64:
                self.pending.clear()
                self.discard = True
            else:
                self.pending.append(byte)
        return None

    def close(self):
        self.stream.close()


@dataclass(frozen=True)
class Target:
    x_mm: float
    y_mm: float
    color: int
    slot: int | None
    frame_id: int
    timestamp: float
    plane: str
    track_id: int | None
    center_px: tuple[float, float]
    ring_confirmed: bool
    box_height_px: float | None = None
    observation_id: str | None = None
    speed_px_s: float | None = None


@dataclass(frozen=True)
class Site:
    plane: str
    roi_px: tuple[int, int, int, int]
    ring_roi_px: tuple[int, int, int, int] | None
    max_center_error_mm: float
    min_shift_px: float | None
    min_box_gain_px: float | None

    @classmethod
    def from_config(cls, name, config):
        def roi(key):
            value = config.get(key)
            if (not isinstance(value, (list, tuple)) or len(value) != 4
                    or any(type(part) is not int for part in value)
                    or min(value[:2]) < 0 or min(value[2:]) <= 1):
                raise ValueError(f"{name} 的 {key} 必须是经实拍测量的 [x, y, w, h]")
            return tuple(value)

        if config.get("anchor_validated") is not True:
            raise ValueError(f"{name} 尚未通过物料特征、取放高度和可见性验证")
        plane = config.get("plane")
        if not isinstance(plane, str) or not plane:
            raise ValueError(f"{name} 缺少对应工作平面")
        ring_roi = roi("ring_roi_px") if name.startswith(("process/", "storage/")) else None
        tolerance = config.get("max_center_error_mm", 4.0)
        shift = config.get("min_shift_px")
        gain = config.get("min_box_height_gain_px")
        thresholds = (tolerance, shift, gain) if name.startswith("stack/") else (tolerance,)
        if any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0
               for value in thresholds):
            raise ValueError(f"{name} 缺少正数位置误差限、码垛透视位移或高度变化阈值")
        return cls(plane, roi("roi_px"), ring_roi, tolerance, shift, gain)


def _inside(point, roi):
    x, y = point
    left, top, width, height = roi
    return left <= x < left + width and top <= y < top + height


def _corners(roi):
    x, y, w, h = roi
    return (x, y), (x+w-1, y), (x, y+h-1), (x+w-1, y+h-1)


def _overlap(first, second):
    x1, y1, w1, h1 = first
    x2, y2, w2, h2 = second
    return max(x1, x2) < min(x1+w1, x2+w2) and max(y1, y2) < min(y1+h1, y2+h2)


def _point(item):
    return tuple(item["center_px"])


def _box_height(item):
    box = item.get("bbox")
    return box[3] if box and len(box) == 4 else None


def _unique_stable(items, color):
    if len(items) == 1:
        item = items[0]
        if (item.get("color") == color and item.get("learned") and item.get("stable")
                and (item.get("backend") == "color" or item.get("material_model") is True)):
            return item
    return None


class PhotoEvidence:
    """Require independent frames and positive destination evidence for each transfer."""

    def __init__(self, state, stations, *, clock=time.monotonic, sleep=time.sleep,
                 task_reader=None, guard=None, limit_to_sites=False):
        self.state = state
        self.clock = clock
        self.sleep = sleep
        self.task_reader = task_reader
        self.guard = guard or (lambda: None)
        self.limit_to_sites = limit_to_sites
        self.stations = deepcopy(stations)
        self.max_age = .4

    def _site(self, name, slot=None):
        try:
            config = self.stations[name]
            if slot is not None:
                config = config[str(slot)]
        except KeyError as error:
            raise ValueError(f"缺少视觉位置标定 {name}/{slot}") from error
        label = name if slot is None else f"{name}/{slot}"
        return Site.from_config(label, config)

    @staticmethod
    def _projection(settings, plane, point, size):
        from vision_robot.geometry import project_point

        intrinsic = settings.get("intrinsics") or {}
        model = settings.get("planes", {}).get(plane, {})
        if (not intrinsic.get("id") or not model.get("validated")
                or not (model.get("validation") or {}).get("passed")):
            raise ValueError(f"工作平面 {plane} 尚未完成内参和独立点验证")
        mapped, note = project_point(model, point, size, intrinsic["id"])
        if mapped is None or note or not all(math.isfinite(value) for value in mapped):
            raise ValueError(f"{plane} 平面无法投影 {point}。{note}")
        return mapped

    def preflight(self, settings=None):
        """Check all possible task colors and the camera coverage before starting."""
        if settings is None:
            settings = self.state.settings
        detector = settings["detector"]
        if detector["backend"] not in {"yolo", "color"}:
            raise ValueError("比赛相机识别模式不受支持")
        if detector["backend"] == "yolo" and not detector["material_model"]:
            raise ValueError("YOLO 缺少经实物验证的比赛物料模型")
        if any(not settings["colors"].get(str(color), {}).get("learned") for color in range(1, 7)):
            raise ValueError("六种比赛颜色均需用实际物料采样和交叉复查")
        if any(str(number) not in settings["digit_templates"] for number in range(1, 4)):
            raise ValueError("需要用实物标定全部三个圆环编号模板")
        size = settings["camera"]["width"], settings["camera"]["height"]
        calibrated_sites = [("raw", self._site("raw"))]
        calibrated_sites += [(name, self._site(name, slot))
                             for name in ("process", "storage", "stack", "cargo")
                             for slot in (1, 2, 3)]
        detector_roi = settings["vision"].get("roi")
        for name, site in calibrated_sites:
            if detector_roi and not all(_inside(point, detector_roi) for point in _corners(site.roi_px)):
                raise ValueError(f"{name} 物料区超出视觉工作台的全局识别范围")
            for plane, roi in ((site.plane, site.roi_px), (name, site.ring_roi_px)):
                if roi is None:
                    continue
                for point in _corners(roi):
                    self._projection(settings, plane, point, size)
        for index, (name, site) in enumerate(calibrated_sites):
            for other_name, other in calibrated_sites[index+1:]:
                if (name == other_name or "cargo" in (name, other_name)) and _overlap(site.roi_px, other.roi_px):
                    raise ValueError(f"{name} 与 {other_name} 物料区重叠，无法确认抓放转移")

    def _prepare(self, *, task=False, ring_plane=None, sites=(), ring_roi=None):
        prepare = getattr(self.state, "prepare", None)
        if prepare:
            regions = {"color_regions": tuple(site.roi_px for site in sites if site), "ring_roi": ring_roi}
            prepare(task=task, ring_plane=ring_plane, **(regions if self.limit_to_sites else {}))

    def _sleep(self, deadline):
        self.sleep(max(0., min(.03, deadline - self.clock())))

    def _sample(self, after, last_frame):
        self.guard()
        state = self.state()
        self.guard()
        if state.get("source") == "IMAGE_REPLAY":
            raise ValueError("比赛感知需要实时摄像头")
        if state.get("source") != "LIVE_CAMERA" or not state.get("camera_ready") or state.get("error"):
            return None
        obs = state.get("observation") or {}
        frame, timestamp = obs.get("frame_id"), obs.get("timestamp")
        if (type(frame) is not int or frame <= last_frame or type(timestamp) not in (int, float)
                or not (after <= timestamp <= self.clock()) or self.clock() - timestamp > self.max_age):
            return None
        return state

    def _samples(self, deadline, min_frame=-1):
        after = self.clock()
        while self.clock() < deadline:
            state = self._sample(after, min_frame)
            if self.clock() >= deadline:
                return
            if state:
                min_frame = state["observation"]["frame_id"]
                yield state
            self._sleep(deadline)

    def read_task(self, deadline):
        self._prepare(task=True)
        self.guard()
        if self.task_reader:
            self.task_reader.reset()
        latch = TaskLatch()
        after, last_frame = self.clock(), -1
        while self.clock() < deadline:
            self.guard()
            if self.task_reader:
                raw = self.task_reader.poll()
                self.guard()
                if raw and self.clock() < deadline:
                    return TaskCode.parse(raw).raw
            state = self._sample(after, last_frame)
            if state and self.clock() < deadline:
                obs = state["observation"]
                last_frame = obs["frame_id"]
                task = latch.feed((obs.get("qr") or {}).get("raw", ""), obs["timestamp"])
                if task:
                    return task.raw
            self._sleep(deadline)
        raise TimeoutError("在限时内没有读取并校验有效任务码")

    def check_capture(self, deadline):
        """Verify the installed camera settings and start up the detector before launch."""
        if self.limit_to_sites:
            camera = self.state.settings["camera"]
            width, height = camera["width"], camera["height"]
            w, h = min(48, width), min(48, height)
            self.state.prepare(color_regions=(((width-w)//2, (height-h)//2, w, h),))
        else:
            self._prepare()
        for sample in self._samples(deadline):
            if sample["observation"].get("detector", {}).get("ready"):
                return
        raise TimeoutError("未取得通过视觉分析的实时画面")

    @staticmethod
    def _objects(obs, site):
        return [item for item in obs["detections"] if _inside(_point(item), site.roi_px)]

    @staticmethod
    def _ring(obs, slot, site):
        rings = [ring for ring in obs["rings"] if ring.get("slot") == slot
                 and ring.get("perspective_corrected") and _inside(_point(ring), site.ring_roi_px)]
        return rings[0] if len(rings) == 1 else None

    def _sites(self, operation):
        station, slot, level = operation["station"], operation.get("slot"), operation.get("level", 0)
        cargo = self._site("cargo", operation["cargo"])
        field = self._site(station, slot)
        return field, cargo, self._site("stack", slot) if station == "storage" and level else None

    def _target(self, operation, sample, field, cargo, upper):
        obs = sample["observation"]
        at_field, at_cargo = self._objects(obs, field), self._objects(obs, cargo)
        color, slot = operation["color"], operation.get("slot")
        kind, station = operation["kind"], operation["station"]
        ring = None
        if kind == "pick":
            if station == "raw":
                at_field = [candidate for candidate in at_field if candidate.get("color") == color]
            item, plane = _unique_stable(at_field, color), field.plane
            if at_cargo:
                return None
        else:
            if not _unique_stable(at_cargo, color):
                return None
            if upper:
                item, plane = _unique_stable(at_field, color), field.plane
                if any(candidate is not item for candidate in self._objects(obs, upper)):
                    return None
            else:
                ring = self._ring(obs, slot, field)
                item, plane = ring, station
                if at_field:
                    return None
        if not item:
            return None
        x, y = self._projection(sample["settings"], plane, _point(item), obs["size"])
        return Target(x, y, color, slot, obs["frame_id"], obs["timestamp"], plane,
                      item.get("track_id"), _point(item), ring is not None, _box_height(item),
                      speed_px_s=item.get("speed_px_s"))

    def observe_target(self, operation, deadline):
        field, cargo, upper = self._sites(operation)
        ring_plane = operation["station"] if operation["kind"] == "place" and not upper else None
        sites = (field, cargo, upper)
        find_ring = bool(ring_plane and not self.limit_to_sites)
        self._prepare(ring_plane=ring_plane if find_ring else None, sites=sites)
        for sample in self._samples(deadline):
            observation = sample["observation"]
            if not observation.get("detector", {}).get("ready"):
                continue
            if ring_plane and self.limit_to_sites:
                cargo_ready = bool(_unique_stable(self._objects(observation, cargo), operation["color"]))
                if cargo_ready != find_ring:
                    find_ring = cargo_ready
                    self._prepare(ring_plane=ring_plane if find_ring else None, sites=sites,
                                  ring_roi=field.ring_roi_px if find_ring else None)
                    continue
                if not find_ring:
                    continue
            if ring_plane and (sample.get("ring_plane") or sample["settings"].get("active_plane")) != ring_plane:
                continue
            target = self._target(operation, sample, field, cargo, upper)
            if target:
                return target
        raise TimeoutError("未取得新鲜、稳定、颜色和位置与任务一致的取放证据")

    def _after(self, operation, before, sample, field, cargo, upper):
        obs = sample["observation"]
        at_field, at_cargo = self._objects(obs, field), self._objects(obs, cargo)
        color = operation["color"]
        if operation["kind"] == "pick":
            present = any(item.get("color") in (0, color) for item in at_field) if operation["station"] == "raw" else at_field
            if present:
                return None
            return _unique_stable(at_cargo, color)
        if at_cargo:
            return None
        if upper:
            return self._stack_after(sample, before, field, upper, at_field, color)
        item = _unique_stable(at_field, color)
        if not item:
            return None
        point = self._projection(sample["settings"], field.plane, _point(item), obs["size"])
        if math.dist(point, (before.x_mm, before.y_mm)) > field.max_center_error_mm:
            return None
        return item

    def _stack_after(self, sample, before, field, upper, at_field, color):
        obs, settings = sample["observation"], sample["settings"]
        before_xy = before.x_mm, before.y_mm
        at_upper = self._objects(obs, upper)
        if len(at_upper) > 2 or any(item.get("color") != color for item in at_upper):
            return None
        # Preserve conservative evidence when one outline covers both same-color pieces.
        candidates = []
        for item in at_upper:
            if not _unique_stable([item], color) or math.dist(_point(item), before.center_px) < upper.min_shift_px:
                continue
            point = self._projection(settings, upper.plane, _point(item), obs["size"])
            if math.dist(point, before_xy) > upper.max_center_error_mm:
                continue
            other_items = [candidate for candidate in at_field if candidate is not item]
            lower = _unique_stable(other_items, color)
            if lower:
                point = self._projection(settings, field.plane, _point(lower), obs["size"])
                if (lower.get("track_id") != item.get("track_id")
                        and math.dist(point, before_xy) <= field.max_center_error_mm):
                    candidates.append(item)
            elif not other_items and len(at_upper) == 1 and before.box_height_px:
                height = _box_height(item)
                if height is not None and height - before.box_height_px >= upper.min_box_gain_px:
                    candidates.append(item)
        return candidates[0] if len(candidates) == 1 else None

    def verify_transfer(self, operation, before, deadline):
        field, cargo, upper = self._sites(operation)
        self._prepare(sites=(field, cargo, upper))
        track = None
        for sample in self._samples(deadline, before.frame_id):
            if not sample["observation"].get("detector", {}).get("ready"):
                track = None
                continue
            item = self._after(operation, before, sample, field, cargo, upper)
            current = item.get("track_id") if item else None
            if current is not None and current == track:
                return True
            track = current
        return False
