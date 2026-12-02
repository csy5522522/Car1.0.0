import base64
from collections import deque
import math
import threading
import time
import cv2
import numpy as np

from .geometry import apply_homography, project_point
from .settings import COLOR_BGR, COLOR_NAMES, DEFAULTS
from .task import TaskLatch
from .yolo import YoloSegmenter

ENGLISH = {1: "RED", 2: "YELLOW", 3: "BLUE", 4: "GREEN", 5: "BLACK", 6: "LIGHTBLUE"}


def checked_roi(roi, shape):
    if not isinstance(roi, list) or len(roi) != 4:
        raise ValueError("请先在画面上拖动选择矩形区域")
    x, y, w, h = [int(v) for v in roi]
    height, width = shape[:2]
    if w < 5 or h < 5 or x < 0 or y < 0 or x + w > width or y + h > height:
        raise ValueError("采样区域过小或超出画面")
    return x, y, w, h


def learn_color(image, roi, color):
    if color not in COLOR_NAMES:
        raise ValueError("颜色编号应为1到6")
    x, y, w, h = checked_roi(roi, image.shape)
    patch = image[y:y+h, x:x+w]
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(float)
    lab = cv2.cvtColor(patch, cv2.COLOR_BGR2LAB).reshape(-1, 3).astype(float)
    # Discard extreme highlights, but retain low values for the black class.
    mask = (hsv[:, 2] < 250) | (hsv[:, 1] > 80)
    if color != 5:
        mask &= hsv[:, 1] > 30
    if np.count_nonzero(mask) < 25:
        raise ValueError("有效颜色像素不足；请只框住物料表面，避开背景和反光")
    hsv, lab = hsv[mask], lab[mask]
    a = hsv[:, 0] * (2 * np.pi / 180)
    vector = np.array([np.cos(a).mean(), np.sin(a).mean()])
    if color != 5 and np.linalg.norm(vector) < .7:
        raise ValueError("区域颜色混杂，请缩小到单色物料内部")
    center = float((np.arctan2(vector[1], vector[0]) * 180 / (2 * np.pi)) % 180)
    difference = np.abs((hsv[:, 0] - center + 90) % 180 - 90)
    radius = min(28., max(7., float(np.percentile(difference, 95) + 5)))
    low, high = center - radius, center + radius
    ranges = ([[0, int(high)], [int(low + 180), 179]] if low < 0 else
              [[0, int(high - 180)], [int(low), 179]] if high > 179 else
              [[int(low), int(high)]])
    s = [max(0, int(np.percentile(hsv[:, 1], 5)) - 35),
         min(255, int(np.percentile(hsv[:, 1], 95)) + 40)]
    v = [max(0, int(np.percentile(hsv[:, 2], 5)) - 40),
         min(255, int(np.percentile(hsv[:, 2], 95)) + 40)]
    if color == 5:
        ranges, s = [[0, 179]], [0, 255]
        v[0] = 0
        v[1] = min(130, v[1])
    median = np.median(lab, axis=0)
    spread = np.maximum(np.median(np.abs(lab - median), axis=0) * 1.4826,
                        [18., 10., 10.])
    return {"h": ranges, "s": s, "v": v, "learned": True,
            "lab": median.tolist(), "lab_spread": spread.tolist(),
            "sample_pixels": len(hsv), "sampled_at": time.time()}


def color_labels(image, profiles, regions=()):
    if regions:
        height, width = image.shape[:2]
        labels = np.zeros((height, width), dtype=np.uint8)
        scores = np.full((height, width), np.inf, dtype=np.float32)
        # Keep material edges when its center is close to a configured ROI border.
        margin = max(12, width // 32)
        for x, y, w, h in regions:
            patch = np.s_[max(0, y-margin):min(height, y+h+margin),
                          max(0, x-margin):min(width, x+w+margin)]
            labels[patch], scores[patch] = color_labels(image[patch], profiles)
        return labels, scores
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    # Score only pixels that passed a native HSV mask. A HxWx6 score tensor
    # and full-frame float64 arithmetic dominated the Pi's processing time.
    learned = any(p.get("learned") and "lab" in p for p in profiles.values())
    lab = cv2.cvtColor(image, cv2.COLOR_BGR2LAB).reshape(-1, 3) if learned else None
    flat_hsv = hsv.reshape(-1, 3)
    best = np.full(hsv.shape[:2], np.inf, dtype=np.float32)
    labels = np.zeros(hsv.shape[:2], dtype=np.uint8)
    flat_best, flat_labels = best.ravel(), labels.ravel()
    for index in range(6):
        profile = profiles[str(index + 1)]
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in profile["h"]:
            part = cv2.inRange(hsv, (low, profile["s"][0], profile["v"][0]),
                               (high, profile["s"][1], profile["v"][1]))
            cv2.bitwise_or(mask, part, dst=mask)
        pixels = np.flatnonzero(mask)
        if not len(pixels):
            continue
        if profile.get("learned") and "lab" in profile:
            score = np.mean(((lab[pixels].astype(np.float32) - np.asarray(profile["lab"], np.float32)) /
                             np.asarray(profile["lab_spread"], np.float32)) ** 2, axis=1)
            accepted = score <= 9
            pixels, score = pixels[accepted], score[accepted]
        else:
            # Preview-only priors; learned samples always take precedence in overlaps.
            middle = np.mean(profile["h"][0])
            delta = np.abs((flat_hsv[pixels, 0].astype(np.float32) - middle + 90) % 180 - 90)
            score = 12. + delta / 30.
            if index == 4:
                score = 12. + flat_hsv[pixels, 2].astype(np.float32) / 100
        replace = score < flat_best[pixels]
        selected = pixels[replace]
        flat_best[selected], flat_labels[selected] = score[replace], index + 1
    return labels, best


def normalize_digit(patch):
    if patch.size == 0:
        return None
    gray = cv2.cvtColor(patch, cv2.COLOR_BGR2GRAY) if patch.ndim == 3 else patch
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV | cv2.THRESH_OTSU)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for i in range(1, count):
        x, y, w, h, area = stats[i]
        if area < 5 or x == 0 or y == 0 or x+w >= mask.shape[1] or y+h >= mask.shape[0]:
            continue
        candidates.append((int(area), int(i), int(x), int(y), int(w), int(h)))
    if not candidates:
        return None
    _, label, x, y, w, h = max(candidates)
    glyph = (labels[y:y+h, x:x+w] == label).astype(np.uint8) * 255
    scale = min(36 / w, 52 / h)
    resized = cv2.resize(glyph, (max(1, round(w*scale)), max(1, round(h*scale))),
                         interpolation=cv2.INTER_AREA)
    result = np.zeros((64, 48), np.uint8)
    top, left = (64-resized.shape[0])//2, (48-resized.shape[1])//2
    result[top:top+resized.shape[0], left:left+resized.shape[1]] = resized
    return result


def encode_digit(image, roi):
    x, y, w, h = checked_roi(roi, image.shape)
    normalized = normalize_digit(image[y:y+h, x:x+w])
    if normalized is None:
        raise ValueError("未找到独立黑色数字；框选数字时请保留白边，排除圆环")
    ok, data = cv2.imencode(".png", normalized)
    if not ok:
        raise ValueError("数字模板编码失败")
    return base64.b64encode(data).decode("ascii")


def read_digit(patch, templates):
    glyph = normalize_digit(patch)
    if glyph is None or not templates:
        return None, 0.
    rankings = []
    for slot, encoded_list in templates.items():
        best = 0.
        for encoded in encoded_list:
            template = cv2.imdecode(np.frombuffer(base64.b64decode(encoded), np.uint8), 0)
            if template is None or template.shape != glyph.shape:
                continue
            for angle in (0, 1, 2, 3):
                rotated = np.rot90(glyph, angle)
                if rotated.shape != template.shape:
                    rotated = cv2.resize(rotated, (48, 64))
                a, b = rotated > 100, template > 100
                score = float(np.count_nonzero(a & b) / max(1, np.count_nonzero(a | b)))
                best = max(best, score)
        rankings.append((best, int(slot)))
    rankings.sort(reverse=True)
    best = rankings[0]
    margin = best[0] - rankings[1][0] if len(rankings) > 1 else best[0]
    # Require all 3 class templates before declaring an identity.
    if len(templates) < 3 or best[0] < .5 or margin < .08:
        return None, best[0]
    return best[1], best[0]


class Tracker:
    def __init__(self):
        self.tracks = {}
        self.next_id = 1

    def update(self, detections, now, required=4, stable_px=3):
        used = set()
        for det in sorted(detections, key=lambda d: -d["area"]):
            point = np.asarray(det["center_px"], float)
            candidates = [(float(np.linalg.norm(point - t["point"])), key)
                          for key, t in self.tracks.items()
                          if key not in used and t["color"] == det["color"]
                          and t.get("class_id") == det.get("class_id")
                          and 0 < now - t["at"] <= .4]
            distance, key = min(candidates, default=(999., None))
            if distance > 60:
                key = self.next_id
                self.next_id += 1
                self.tracks[key] = {"point": point, "at": now, "color": det["color"],
                                    "class_id": det.get("class_id"),
                                    "history": deque(maxlen=max(2, required)), "velocity": np.zeros(2)}
            track = self.tracks[key]
            dt = now - track["at"]
            velocity = ((point - track["point"]) / dt if dt > 1e-5 else np.zeros(2))
            track["velocity"] = .5 * velocity + .5 * track["velocity"]
            track["point"], track["at"] = point, now
            track["history"].append(point)
            jitter = float(np.linalg.norm(np.ptp(np.array(track["history"]), axis=0)))
            det.update(track_id=key, speed_px_s=round(float(np.linalg.norm(track["velocity"])), 2),
                       stable=len(track["history"]) >= required and jitter <= stable_px,
                       stable_frames=len(track["history"]), jitter_px=round(jitter, 2))
            used.add(key)
        self.tracks = {key: value for key, value in self.tracks.items() if now - value["at"] <= .4}


class VisionEngine:
    def __init__(self, segmenter=None):
        self.tracker = Tracker()
        self.segmenter = segmenter if segmenter is not None else YoloSegmenter()
        self.detector_status = {}
        self.qr = cv2.QRCodeDetector()
        self.latch = TaskLatch()
        self.frame_id = 0
        self.settings_version = None
        self.qr_result = {"raw": "", "confirmed": None, "error": ""}

    def analyze(self, image, settings, timestamp, check_qr=True, *, check_rings=True, draw=True,
                color_regions=(), ring_roi=None):
        self.frame_id += 1
        height, width = image.shape[:2]
        detector = {**DEFAULTS["detector"], **settings.get("detector", {})}
        backend = detector["backend"]
        if backend not in {"yolo", "color"}:
            raise ValueError("未知识别模式")
        signature = (backend, detector["model"], detector["imgsz"], detector["material_model"])
        if signature != self.settings_version:
            self.tracker = Tracker()
            self.settings_version = signature
        labels, costs = color_labels(image, settings["colors"], color_regions)
        roi = settings["vision"].get("roi")
        if roi:
            x, y, w, h = checked_roi(roi, image.shape)
            mask = np.zeros(labels.shape, bool)
            mask[y:y+h, x:x+w] = True
            labels[~mask] = 0
        detections = []
        plane_name = settings["active_plane"]
        model = settings["planes"].get(plane_name)
        intrinsic = settings.get("intrinsics")
        intrinsic_id = intrinsic["id"] if intrinsic else None
        kernel = np.ones((3, 3), np.uint8)
        min_solid_fraction = settings["vision"].get("min_solid_fraction", 0)
        retrieval = cv2.RETR_CCOMP if min_solid_fraction else cv2.RETR_EXTERNAL
        for color in (range(1, 7) if backend == "color" else ()):
            mask = (labels == color).astype(np.uint8) * 255
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, hierarchy = cv2.findContours(mask, retrieval, cv2.CHAIN_APPROX_SIMPLE)
            for index, contour in enumerate(contours):
                area = float(cv2.contourArea(contour))
                if not settings["vision"]["min_area"] <= area <= width*height*settings["vision"]["max_area_ratio"]:
                    continue
                if min_solid_fraction:
                    # A ring can enclose a large contour despite containing little solid material.
                    tree = hierarchy[0]
                    if tree[index][3] >= 0:
                        continue
                    solid = area
                    child = tree[index][2]
                    while child >= 0:
                        solid -= cv2.contourArea(contours[child])
                        child = tree[child][0]
                    if solid < min_solid_fraction * area:
                        continue
                moments = cv2.moments(contour)
                if moments["m00"] == 0:
                    continue
                center = [moments["m10"]/moments["m00"], moments["m01"]/moments["m00"]]
                perimeter = cv2.arcLength(contour, True)
                circularity = min(1., 4*math.pi*area/max(1, perimeter**2))
                mapped, reason = project_point(model, center, (width, height), intrinsic_id)
                x, y, w, h = cv2.boundingRect(contour)
                local = np.zeros((h, w), np.uint8)
                cv2.drawContours(local, [contour], -1, 255, -1, offset=(-x, -y))
                crop_cost = costs[y:y+h, x:x+w]
                valid_cost = crop_cost[(local > 0) & np.isfinite(crop_cost)]
                average = float(np.median(valid_cost)) if valid_cost.size else 100
                learned = settings["colors"][str(color)].get("learned", False)
                detections.append({"color": color, "name": COLOR_NAMES[color], "area": round(area, 1),
                                   "center_px": [round(v, 2) for v in center],
                                   "bbox": [x, y, w, h],
                                   "circularity": round(circularity, 3),
                                   "score": round(1/(1+average), 3), "learned": bool(learned),
                                   "plane_mm": mapped, "mapping_note": reason,
                                   "backend": "color", "contours_px": [contour.reshape(-1, 2).tolist()],
                                   "anchor": "color_contour_centroid_preview"})
        if backend == "yolo":
            try:
                instances = self.segmenter.segment(image, detector)
            finally:
                self.detector_status = dict(self.segmenter.status)
                self.detector_status["material_model"] = detector["material_model"]
            roi_mask = np.ones((height, width), np.uint8)
            if roi:
                roi_mask[:] = 0
                roi_mask[y:y+h, x:x+w] = 1
            for instance in instances:
                mask = instance["mask"].copy() * roi_mask
                area = int(np.count_nonzero(mask))
                if not settings["vision"]["min_area"] <= area <= width*height*settings["vision"]["max_area_ratio"]:
                    continue
                contours, _ = cv2.findContours(mask, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
                contours = [contour for contour in contours if len(contour) >= 3]
                if not contours:
                    continue
                moments = cv2.moments(mask, binaryImage=True)
                center = [moments["m10"]/moments["m00"], moments["m01"]/moments["m00"]]
                # Color describes the YOLO instance; it does not define its boundary.
                inside = cv2.erode(mask, kernel) > 0
                if not inside.any():
                    inside = mask > 0
                counts = np.bincount(labels[inside], minlength=7)
                color = int(np.argmax(counts[1:]) + 1)
                fraction = float(counts[color] / max(1, np.count_nonzero(inside)))
                if fraction < .25:
                    color = 0
                learned = bool(color and settings["colors"][str(color)].get("learned", False))
                mapped, reason = project_point(model, center, (width, height), intrinsic_id)
                x1, y1, bw, bh = cv2.boundingRect(cv2.findNonZero(mask))
                perimeter = sum(cv2.arcLength(contour, True) for contour in contours)
                detections.append({"backend": "yolo", "class_id": instance["class_id"],
                                   "class_name": instance["class_name"], "confidence": instance["confidence"],
                                   "score": instance["confidence"], "color": color,
                                   "name": COLOR_NAMES.get(color, "未知颜色") + " / " + instance["class_name"],
                                   "color_fraction": round(fraction, 3), "learned": learned,
                                   "area": area, "center_px": [round(v, 2) for v in center],
                                   "bbox": [x1, y1, bw, bh],
                                   "contours_px": [contour.reshape(-1, 2).tolist() for contour in contours],
                                   "circularity": round(min(1., 4*math.pi*area/max(1, perimeter**2)), 3),
                                   "plane_mm": mapped, "mapping_note": reason,
                                   "material_model": detector["material_model"],
                                   "anchor": "yolo_mask_centroid_preview"})
        else:
            self.detector_status = {"backend": "color", "ready": True, "model": "", "inference_ms": None}
        detections = sorted(detections, key=lambda d: -d["area"])[:30]
        self.tracker.update(detections, timestamp, settings["vision"]["stable_frames"],
                            settings["vision"]["stable_px"])
        rings = self.find_rings(image, settings, ring_roi) if check_rings else []
        if check_qr:
            try:
                raw, points, _ = self.qr.detectAndDecode(image)
                if raw:
                    task = self.latch.feed(raw, timestamp)
                    self.qr_result = {"raw": raw, "confirmed": task.raw if task else None,
                                      "error": "" if task else "等待第二次一致解码或任务格式校验"}
                elif timestamp - self.latch.last > 1:
                    self.qr_result = {"raw": "", "confirmed": None, "error": ""}
            except (cv2.error, UnicodeError) as error:
                self.qr_result = {"raw": "", "confirmed": None, "error": "二维码解码异常"}
        target = self.select_target(detections, rings, settings, (width, height), intrinsic_id)
        result = {"frame_id": self.frame_id, "timestamp": timestamp,
                  "size": [width, height], "detections": detections, "rings": rings,
                  "detector": dict(self.detector_status),
                  "qr": dict(self.qr_result), "target": target}
        if not draw:
            return image, result
        annotated = image.copy()
        overlay = image.copy()
        for det in detections:
            contours = [np.asarray(c, np.int32).reshape(-1, 1, 2) for c in det["contours_px"]]
            cv2.drawContours(overlay, contours, -1, COLOR_BGR.get(det["color"], (190, 180, 230)), -1)
        annotated = cv2.addWeighted(overlay, .18, annotated, .82, 0)
        for det in detections:
            x, y, w, h = det["bbox"]
            color = COLOR_BGR.get(det["color"], (190, 180, 230))
            contours = [np.asarray(c, np.int32).reshape(-1, 1, 2) for c in det["contours_px"]]
            cv2.drawContours(annotated, contours, -1, color, 2, cv2.LINE_AA)
            p = tuple(map(round, det["center_px"]))
            cv2.drawMarker(annotated, p, color, cv2.MARKER_CROSS, 14, 1)
            label = ("%s %.2f" % (det["class_name"], det["confidence"])) if backend == "yolo" else ENGLISH[det["color"]]
            cv2.putText(annotated, "%s #%d%s" % (label, det["track_id"],
                        " stable" if det["stable"] else ""), (x, max(16, y-5)),
                        cv2.FONT_HERSHEY_SIMPLEX, .4, color, 1, cv2.LINE_AA)
        for ring in rings:
            p = tuple(map(round, ring["center_px"]))
            cv2.circle(annotated, p, round(ring["radius_px"]), (255, 150, 0), 1)
            cv2.putText(annotated, "slot %s" % (ring["slot"] or "?"), p,
                        cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 150, 0), 1)
        if target.get("reference_px"):
            cv2.drawMarker(annotated, tuple(map(round, target["reference_px"])), (40, 240, 240),
                           cv2.MARKER_CROSS, 25, 2)
        cv2.putText(annotated, "PREVIEW - NO HARDWARE MOTION", (8, height-10),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (30, 220, 255), 1, cv2.LINE_AA)
        return annotated, result

    @staticmethod
    def find_rings(image, settings, roi=None):
        intrinsic = settings.get("intrinsics")
        iid = intrinsic["id"] if intrinsic else None
        model = settings["planes"].get(settings["active_plane"])
        transform = None
        work = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if model and model.get("intrinsics_id") == iid and model["image_size"] == [image.shape[1], image.shape[0]]:
            homography = np.asarray(model["h"])
            dst, padding, max_size, max_scale = np.asarray(model["dst"]), 30, 1000, 3.
            if roi:
                # The ROI limits ring centers. Include the outer scoring lines around it.
                x0, y0, w0, h0 = roi
                x1, y1 = x0 + w0 - 1, y0 + h0 - 1
                dst = apply_homography(homography, [[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
                padding, max_size, max_scale = 55, 280, 1.8
            low, high = dst.min(axis=0) - padding, dst.max(axis=0) + padding
            scale = min(max_scale, max_size/max(high-low))
            transform = np.array([[scale, 0, -low[0]*scale], [0, scale, -low[1]*scale], [0, 0, 1]]) @ homography
            work = cv2.warpPerspective(work, transform, tuple(np.maximum(10, np.ceil((high-low)*scale)).astype(int)),
                                       borderValue=255)
        inverse = np.linalg.inv(transform) if transform is not None else None
        edges = cv2.Canny(cv2.GaussianBlur(work, (5, 5), 0), 45, 110)
        contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        candidates = []
        for contour in contours:
            if len(contour) < 24:
                continue
            (x, y), (a, b), angle = cv2.fitEllipse(contour)
            radius = (a+b)/4
            if radius < 12 or radius > min(work.shape[:2])*.48 or min(a,b)/max(a,b) < (.7 if transform is not None else .4):
                continue
            area = abs(cv2.contourArea(contour))
            if area / max(1., math.pi*a*b/4) < .72:
                continue
            candidates.append((x, y, radius))
        groups = []
        for x, y, r in sorted(candidates, key=lambda p: -p[2])[:150]:
            group = next((g for g in groups if math.hypot(g["x"]-x, g["y"]-y) < 5), None)
            if group is None:
                groups.append({"x": x, "y": y, "radii": [r]})
            elif all(abs(r-old) > 2.5 for old in group["radii"]):
                group["radii"].append(r)
        result = []
        for group in groups:
            if len(group["radii"]) < 3:
                continue
            center = [group["x"], group["y"]]
            r = max(group["radii"])
            if inverse is not None:
                center_px = apply_homography(inverse, [center])[0].tolist()
                if roi and not (x0 <= center_px[0] < x0 + w0 and y0 <= center_px[1] < y0 + h0):
                    continue
                edge_px = apply_homography(inverse, [[center[0]+r,center[1]]])[0]
                radius_px = float(np.linalg.norm(np.asarray(center_px)-edge_px))
            else:
                center_px, radius_px = center, r
            x, y = map(round, center)
            crop_r = max(8, round(min(group["radii"])*.65))
            patch = work[max(0,y-crop_r):y+crop_r, max(0,x-crop_r):x+crop_r]
            slot, score = read_digit(patch, settings["digit_templates"])
            mapped, reason = project_point(model, center_px, (image.shape[1],image.shape[0]), iid)
            result.append({"center_px": center_px, "radius_px": radius_px,
                           "ring_edges": len(group["radii"]), "slot": slot, "digit_score": round(score,3),
                           "plane_mm": mapped, "mapping_note": reason,
                           "perspective_corrected": transform is not None})
        return result[:12]

    @staticmethod
    def select_target(detections, rings, settings, size, intrinsic_id):
        target = settings["target"]
        plane_name = settings["active_plane"]
        model = settings["planes"].get(plane_name)
        reference = settings["references"].get(plane_name, {}).get(target["reference"])
        result = {"kind": target["kind"], "reference_px": reference,
                  "error_mm": None, "valid": False, "note": "未找到指定目标"}
        if target["kind"] == "color":
            choices = [d for d in detections if d["color"] == target["color"]]
        else:
            choices = [d for d in rings if d["slot"] == target["slot"]]
        if not choices:
            return result
        chosen = max(choices, key=lambda d: d.get("area", d.get("ring_edges", 0)))
        result["center_px"] = chosen["center_px"]
        result["plane_mm"] = chosen["plane_mm"]
        if chosen.get("backend") == "yolo" and not chosen.get("material_model"):
            result["note"] = "通用YOLO分割预览；尚未配置经实物验证的专用物料模型"
            return result
        if not reference:
            result["note"] = "请示教当前平面的取料/放料参考点"
            return result
        ref_mm, reason = project_point(model, reference, size, intrinsic_id)
        if chosen["plane_mm"] is None or ref_mm is None:
            result["note"] = chosen.get("mapping_note") or reason
            return result
        result["error_mm"] = (np.asarray(chosen["plane_mm"])-np.asarray(ref_mm)).round(3).tolist()
        result["valid"] = bool(model.get("validated") and intrinsic_id is not None)
        result["note"] = "用户定义平面内的偏差；尚未完成夹爪/车体外参和实物抓放验证"
        if target["kind"] == "color" and (not chosen["learned"] or not chosen.get("stable")):
            result["valid"] = False
            result["note"] = "颜色尚未采样，或目标仍在运动/未稳定"
        return result
