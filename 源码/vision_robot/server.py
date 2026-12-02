import argparse
from collections import deque
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import signal
import threading
import time
from urllib.parse import urlsplit

import cv2
import numpy as np

from . import __version__
from .geometry import IntrinsicCalibration, calibration_target_svg, fit_plane, validate_plane
from .settings import Settings, COLOR_NAMES, PLANE_NAMES, DEFAULTS, finite_number
from .task import Simulation, TaskCode
from .vision import VisionEngine, checked_roi, encode_digit, learn_color
from .yolo import check_model_path


class Application:
    def __init__(self, settings, device=None, image=None, *, capture_factory=None):
        self.settings = settings
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.intrinsic_lock = threading.RLock()
        self.intrinsic_calibration = IntrinsicCalibration()
        self.engine = VisionEngine()
        self.simulation = Simulation()
        self.raw = None
        self.display = None
        self.jpeg = None
        self.observation = {}
        self.error = ""
        self.capture_times = deque(maxlen=60)
        self.analysis_times = deque(maxlen=60)
        self.received_at = 0.
        self.capture_id = 0
        self.source = "IMAGE_REPLAY" if image else "LIVE_CAMERA"
        self.image = str(image) if image else None
        self.device = device or settings.snapshot()["camera"]["device"]
        self.capture_factory = capture_factory
        profile = getattr(capture_factory, "profile", None)
        self.capture_profile = profile(settings.snapshot()["camera"]) if profile and not image else None
        self.token = secrets.token_urlsafe(32)
        self.threads = []
        self.lease = None

    def start(self, *, analyze=True):
        # One server owns a state directory. Prevent silently opening the camera twice.
        if os.name == "posix":
            import fcntl
            self.lease = (self.settings.directory / "server.lock").open("w")
            try:
                fcntl.flock(self.lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                raise RuntimeError("同一配置目录已有视觉程序运行，请打开已有界面")
        targets = (self.capture_loop, self.analyze_loop) if analyze else (self.capture_loop,)
        for target in targets:
            thread = threading.Thread(target=target, daemon=True)
            self.threads.append(thread)
            thread.start()

    def close(self):
        self.stop_event.set()
        for thread in self.threads:
            thread.join(timeout=2)
        if self.lease:
            self.lease.close()

    def capture_loop(self):
        cap = None
        try:
            camera = self.settings.snapshot()["camera"]
            if self.image:
                still = cv2.imread(self.image)
                if still is None:
                    raise RuntimeError("无法读取回放图片")
            elif self.capture_factory:
                cap = self.capture_factory(camera)
            else:
                pixel_format = camera.get("fourcc", "YUYV")
                if pixel_format not in ("YUYV", "MJPG"):
                    raise ValueError("camera.fourcc 须为 YUYV 或 MJPG")
                device = int(self.device) if str(self.device).isdigit() else self.device
                backend = cv2.CAP_V4L2 if os.name == "posix" else cv2.CAP_ANY
                cap = cv2.VideoCapture(device, backend)
                if not cap.isOpened():
                    raise RuntimeError("摄像头打开失败；请检查设备节点、权限和其他程序占用")
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*pixel_format))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, camera["width"])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, camera["height"])
                cap.set(cv2.CAP_PROP_FPS, camera["fps"])
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            failures = 0
            while not self.stop_event.is_set():
                if self.image:
                    ok, frame = True, still.copy()
                    self.stop_event.wait(.05)
                else:
                    ok, frame = cap.read()
                if not ok:
                    failures += 1
                    with self.lock:
                        self.error = "摄像头读帧失败"
                    if failures >= 5:
                        raise RuntimeError("连续读帧失败；请检查USB连接后重新启动程序")
                    self.stop_event.wait(.05)
                    continue
                recovered = failures > 0
                failures = 0
                received = time.monotonic()
                with self.lock:
                    if recovered and self.error == "摄像头读帧失败":
                        self.error = ""
                    self.raw = frame
                    if self.jpeg is None:
                        ok, first = cv2.imencode(".jpg", frame)
                        if ok:
                            self.jpeg = first.tobytes()
                    self.capture_id += 1
                    self.received_at = received
                    self.capture_times.append(received)
        except Exception as error:
            with self.lock:
                self.error = str(error)
        finally:
            if cap:
                cap.release()

    def analyze_loop(self):
        last_id = -1
        last_qr_at = -1.
        while not self.stop_event.is_set():
            cycle_started = time.monotonic()
            self.simulation.tick(time.monotonic())
            with self.lock:
                frame = self.raw.copy() if self.raw is not None and self.capture_id != last_id else None
                frame_id, at = self.capture_id, self.received_at
            if frame is None:
                self.stop_event.wait(.015)
                continue
            last_id = frame_id
            try:
                data = self.settings.snapshot()
                intrinsic = data.get("intrinsics")
                if intrinsic:
                    if intrinsic["image_size"] != [frame.shape[1], frame.shape[0]]:
                        raise ValueError("分辨率与内参标定不同，请恢复分辨率或重新标定")
                    if self.capture_profile and intrinsic.get("capture_profile") != self.capture_profile:
                        raise ValueError("MaixCAM 取景方向或采集规格不同，请重新计算内参")
                    frame = cv2.undistort(frame, np.asarray(intrinsic["k"]),
                                          np.asarray(intrinsic["dist"]))
                if self.capture_profile:
                    # Keep the image used for on-device calibration responsive while sampling.
                    annotated = frame
                    observation = {"timestamp": at, "frame_id": frame_id, "size": list(frame.shape[1::-1]),
                                   "detections": [], "rings": [], "qr": {}}
                    self.engine.detector_status = {"backend": "color", "ready": True,
                                                   "calibration_preview": True}
                else:
                    # A time-based cadence handles skipped capture IDs when analysis is slower.
                    check_qr = at - last_qr_at >= .25
                    if check_qr:
                        last_qr_at = at
                    annotated, observation = self.engine.analyze(frame, data, at, check_qr=check_qr)
                ok, jpeg = cv2.imencode(".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 82])
                if not ok:
                    raise ValueError("预览图编码失败")
                with self.lock:
                    self.display = frame
                    self.observation = observation
                    self.jpeg = jpeg.tobytes()
                    self.analysis_times.append(time.monotonic())
                    self.error = ""
            except Exception as error:
                preview = frame.copy()
                cv2.putText(preview, "ANALYSIS UNAVAILABLE - CAMERA PREVIEW", (8, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (20, 50, 240), 1, cv2.LINE_AA)
                ok, jpeg = cv2.imencode(".jpg", preview)
                with self.lock:
                    self.error = str(error)
                    self.display = frame
                    self.observation = {"timestamp": at, "frame_id": self.engine.frame_id,
                                        "detections": [], "rings": [], "qr": {},
                                        "target": {"valid": False, "note": self.error},
                                        "detector": dict(self.engine.detector_status)}
                    if ok:
                        self.jpeg = jpeg.tobytes()
                self.stop_event.wait(.05)
            # Leave CPU headroom on a Pi 5; acquisition still drains the camera
            # independently. This is a preview tool, not a hardware control loop.
            self.stop_event.wait(max(0., 1/12 - (time.monotonic()-cycle_started)))

    def get_frame(self, raw=False):
        with self.lock:
            frame = self.raw if raw else self.display
            at = self.received_at if raw else self.observation.get("timestamp", 0.)
            if frame is None or time.monotonic()-at > .5:
                raise ValueError("没有新鲜画面，请检查摄像头；不能使用旧帧做标定")
            return frame.copy()

    def captured_frame(self):
        """Return the acquisition ID, timestamp and image from one capture."""
        with self.lock:
            if self.raw is None or self.error:
                return None
            return self.capture_id, self.received_at, self.raw.copy()

    @staticmethod
    def fps(times):
        return round((len(times)-1)/(times[-1]-times[0]), 1) if len(times)>1 and times[-1]>times[0] else 0.

    def state(self):
        with self.lock:
            age = time.monotonic()-self.observation.get("timestamp", 0.)
            obs = deepcopy(self.observation)
            result = {"version": __version__, "source": self.source,
                      "hardware_motion_enabled": False, "error": self.error,
                      "camera_ready": bool(obs) and age <= .5 and not self.error,
                      "capture_ready": self.raw is not None and time.monotonic()-self.received_at <= .5,
                      "detector": deepcopy(self.engine.detector_status),
                      "frame_age_ms": round(age*1000) if obs else None,
                      "capture_fps": self.fps(self.capture_times),
                      "analysis_fps": self.fps(self.analysis_times), "observation": obs}
        data = self.settings.snapshot()
        if age > data["vision"]["max_frame_age"] or result["error"]:
            obs.setdefault("target", {})["valid"] = False
            obs["target"]["note"] = result["error"] or "画面过期，定位无效"
        with self.intrinsic_lock:
            count = len(self.intrinsic_calibration.samples)
        result.update(settings=data, intrinsic_samples=count,
                      simulation=self.simulation.snapshot(),
                      limitations=["实物底盘/机械臂未接入", "分割轮廓质心仅为视觉预览参考",
                                   "需完成车体/夹爪外参与实物抓放验证"])
        return result

    def mutate(self, route, body):
        if route == "/api/detector/options":
            def options(data):
                value = data["detector"]
                if "backend" in body:
                    if body["backend"] not in {"yolo", "color"}:
                        raise ValueError("未知识别模式")
                    value["backend"] = body["backend"]
                if "model" in body:
                    if not isinstance(body["model"], str) or not body["model"].strip():
                        raise ValueError("模型路径不能为空")
                    if value["model"] != body["model"].strip():
                        value["material_model"] = False
                    value["model"] = body["model"].strip()
                if "imgsz" in body:
                    size = finite_number(body["imgsz"], "输入尺寸", 128, 640)
                    if size % 32:
                        raise ValueError("输入尺寸必须为32的倍数")
                    value["imgsz"] = int(size)
                for key in ("confidence", "iou"):
                    if key in body:
                        value[key] = finite_number(body[key], key, .01, .99)
                if "material_model" in body:
                    if not isinstance(body["material_model"], bool):
                        raise ValueError("专用物料模型设置必须是布尔值")
                    value["material_model"] = body["material_model"]
                if value["backend"] == "yolo":
                    check_model_path(value["model"], value["imgsz"])
            self.settings.update(options)
            return self.settings.snapshot()["detector"]
        if route == "/api/colors/sample":
            color = int(body["color"])
            profile = learn_color(self.get_frame(), body.get("roi"), color)
            self.settings.update(lambda data: data["colors"].update({str(color): profile}))
            return profile
        if route == "/api/colors/reset":
            color = str(int(body["color"]))
            if color not in DEFAULTS["colors"]:
                raise ValueError("颜色编号错误")
            self.settings.update(lambda data: data["colors"].update({color: deepcopy(DEFAULTS["colors"][color])}))
            return {}
        if route == "/api/digits/sample":
            slot = str(int(body["slot"]))
            if slot not in {"1", "2", "3"}:
                raise ValueError("编号应为1到3")
            encoded = encode_digit(self.get_frame(), body.get("roi"))
            def add(data):
                items = data["digit_templates"].setdefault(slot, [])
                items.append(encoded)
                del items[:-5]
            self.settings.update(add)
            return {"slot": slot}
        if route == "/api/vision/options":
            def options(data):
                if "min_area" in body:
                    data["vision"]["min_area"] = finite_number(body["min_area"], "最小面积", 20, 50000)
                if "roi" in body:
                    data["vision"]["roi"] = list(checked_roi(body["roi"], self.get_frame().shape)) if body["roi"] else None
            self.settings.update(options)
            return {}
        if route == "/api/target":
            def target(data):
                kind = body.get("kind", data["target"]["kind"])
                if kind not in {"color", "ring"}:
                    raise ValueError("未知目标类型")
                color, slot = int(body.get("color", data["target"]["color"])), int(body.get("slot", data["target"]["slot"]))
                reference = body.get("reference", data["target"]["reference"])
                if color not in COLOR_NAMES or slot not in {1, 2, 3} or reference not in {"pick", "place"}:
                    raise ValueError("目标设置无效")
                data["target"].update(kind=kind, color=color, slot=slot, reference=reference)
                if "plane" in body:
                    if body["plane"] not in PLANE_NAMES:
                        raise ValueError("未知平面")
                    data["active_plane"] = body["plane"]
            self.settings.update(target)
            return {}
        if route == "/api/calibration/intrinsics/clear":
            with self.intrinsic_lock:
                self.intrinsic_calibration = IntrinsicCalibration()
            return {"count": 0}
        if route == "/api/calibration/intrinsics/capture":
            board = {"cols": int(body.get("cols", 9)), "rows": int(body.get("rows", 6)),
                     "square_mm": float(body.get("square_mm", 20))}
            with self.intrinsic_lock:
                count = self.intrinsic_calibration.capture(self.get_frame(raw=True), board)
            return {"count": count}
        if route == "/api/calibration/intrinsics/solve":
            with self.intrinsic_lock:
                intrinsic = self.intrinsic_calibration.solve()
            if self.capture_profile:
                intrinsic["capture_profile"] = self.capture_profile
            def save(data):
                data["intrinsics"] = intrinsic
                data["planes"], data["references"] = {}, {}
            self.settings.update(save)
            return intrinsic
        if route == "/api/calibration/plane/fit":
            name = body["plane"]
            if name not in PLANE_NAMES:
                raise ValueError("未知平面")
            frame = self.get_frame()
            data = self.settings.snapshot()
            intrinsic = data.get("intrinsics")
            model = fit_plane(body["pixels"], body["millimeters"],
                              (frame.shape[1], frame.shape[0]), intrinsic["id"] if intrinsic else None)
            def save(data):
                data["planes"][name] = model
                data["references"].pop(name, None)
                data["active_plane"] = name
            self.settings.update(save)
            return model
        if route == "/api/calibration/plane/validate":
            name = body["plane"]
            model = self.settings.snapshot()["planes"].get(name)
            if not model:
                raise ValueError("请先拟合此平面")
            validation = validate_plane(model, body["pixels"], body["millimeters"], body.get("limit_mm", 2))
            def save(data):
                data["planes"][name]["validation"] = validation
                data["planes"][name]["validated"] = validation["passed"]
            self.settings.update(save)
            return validation
        if route == "/api/reference":
            name, role = body["plane"], body["role"]
            if name not in PLANE_NAMES or role not in {"pick", "place"}:
                raise ValueError("未知平面或参考类型")
            point = body["point"]
            if not isinstance(point, list) or len(point) != 2:
                raise ValueError("请选择画面上的一个参考点")
            frame = self.get_frame()
            finite_number(point[0], "X像素", 0, frame.shape[1]-1)
            finite_number(point[1], "Y像素", 0, frame.shape[0]-1)
            self.settings.update(lambda data: data["references"].setdefault(name, {}).update({role: point}))
            return {}
        if route == "/api/task/parse":
            task = TaskCode.parse(str(body["code"]))
            return {"code": task.raw, "operations": task.operations(),
                    "storage_by_color": dict(zip(task.first_colors, task.first_slots))}
        if route == "/api/simulation/start":
            self.simulation.start(str(body["code"]))
            return self.simulation.snapshot()
        if route == "/api/simulation/stop":
            self.simulation.stop()
            return self.simulation.snapshot()
        if route == "/api/simulation/fault":
            self.simulation.inject(body["fault"])
            return {}
        if route == "/api/capture":
            folder = self.settings.directory / "captures"
            folder.mkdir(exist_ok=True)
            path = folder / ("frame-" + str(time.time_ns()) + ".jpg")
            if not cv2.imwrite(str(path), self.get_frame()):
                raise ValueError("保存失败")
            return {"file": str(path)}
        raise ValueError("未知操作")


class Handler(BaseHTTPRequestHandler):
    server_version = "CarVision/" + __version__

    @property
    def app(self):
        return self.server.application

    def send_data(self, data, content_type, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("X-Frame-Options", "DENY")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (ConnectionError, BrokenPipeError):
            pass

    def send_json(self, value, status=200):
        self.send_data(json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"),
                       "application/json; charset=utf-8", status)

    def do_GET(self):
        route = urlsplit(self.path).path
        if route == "/":
            html = (Path(__file__).parent / "web" / "index.html").read_text(encoding="utf-8")
            self.send_data(html.replace("@@TOKEN@@", self.app.token).encode("utf-8"), "text/html; charset=utf-8")
        elif route == "/api/state":
            self.send_json(self.app.state())
        elif route == "/api/health":
            self.send_json({"application": "car-vision", "version": __version__,
                            "source": self.app.source, "hardware_motion_enabled": False})
        elif route == "/api/frame.jpg":
            with self.app.lock:
                image = self.app.jpeg
            if image:
                self.send_data(image, "image/jpeg")
            else:
                self.send_json({"error": self.app.error or "等待摄像头"}, 503)
        elif route == "/calibration-target.svg":
            self.send_data(calibration_target_svg().encode("utf-8"), "image/svg+xml; charset=utf-8")
        elif route == "/calibration-target.pdf":
            path = Path(__file__).parent / "assets" / "calibration-target-A4.pdf"
            if path.is_file():
                self.send_data(path.read_bytes(), "application/pdf")
            else:
                self.send_json({"error": "标定PDF未部署"}, 404)
        else:
            self.send_json({"error": "不存在"}, 404)

    def do_POST(self):
        if not secrets.compare_digest(self.headers.get("X-Car-Token", ""), self.app.token):
            self.send_json({"error": "页面会话已失效，请刷新页面"}, 403)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 <= size <= 1024*1024:
                raise ValueError("请求体过大")
            body = json.loads(self.rfile.read(size) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("请求格式错误")
            result = self.app.mutate(urlsplit(self.path).path, body)
            self.send_json({"ok": True, "result": result})
        except (ValueError, KeyError, TypeError, cv2.error) as error:
            self.send_json({"ok": False, "error": str(error)}, 400)
        except Exception:
            self.send_json({"ok": False, "error": "处理失败，请查看服务日志"}, 500)

    def log_message(self, format, *args):
        if self.command != "GET" or self.path == "/":
            super().log_message(format, *args)


def main(argv=None, *, capture_factory=None):
    parser = argparse.ArgumentParser(description="工创搬运视觉调试：实拍识别与标定，任务仅模拟")
    parser.add_argument("--camera", help="摄像头路径或编号")
    parser.add_argument("--image", help="使用静态图回放；界面会明确标注")
    parser.add_argument("--detector", choices=["yolo", "color"], help="YOLO分割（默认）或显式选择旧颜色算法")
    parser.add_argument("--model", help="本地YOLO分割.pt、.onnx文件或NCNN模型目录")
    parser.add_argument("--imgsz", type=int, choices=[192, 256, 320, 416, 640], help="YOLO输入尺寸")
    parser.add_argument("--confidence", type=float, help="YOLO置信度阈值，0.01到0.99")
    parser.add_argument("--host", choices=["127.0.0.1", "localhost"], default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--data-dir", default=str(Path.home()/".local"/"share"/"car-vision"))
    parser.add_argument("--export-target", help="输出A4标定SVG后退出")
    args = parser.parse_args(argv)
    if args.export_target:
        Path(args.export_target).write_text(calibration_target_svg(), encoding="utf-8")
        return
    if not 1024 <= args.port <= 65535:
        parser.error("端口需在1024到65535之间")
    settings = Settings(args.data_dir)
    app = Application(settings, args.camera, args.image, capture_factory=capture_factory)
    overrides = {key: value for key, value in {"backend": args.detector, "model": args.model,
                 "imgsz": args.imgsz, "confidence": args.confidence}.items() if value is not None}
    if overrides:
        try:
            app.mutate("/api/detector/options", overrides)
        except ValueError as error:
            parser.error(str(error))
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.application = app
    app.start()
    print("Car Vision %s: http://%s:%d ; preview and simulation only" %
          (__version__, args.host, args.port), flush=True)

    def interrupt(*_):
        raise KeyboardInterrupt

    previous_sigterm = signal.signal(signal.SIGTERM, interrupt) if capture_factory else None
    try:
        server.serve_forever(poll_interval=.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        app.close()
        if previous_sigterm is not None:
            signal.signal(signal.SIGTERM, previous_sigterm)


if __name__ == "__main__":
    main()
