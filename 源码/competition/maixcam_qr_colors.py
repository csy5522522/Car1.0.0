"""MaixCAM Pro 扫码、标定及比赛视觉入口。无参数时运行单文件预览。"""

import argparse
from contextlib import ExitStack
import json
from math import hypot
from pathlib import Path
import re
import signal
import sys
from time import monotonic


WIDTH, HEIGHT = 640, 480
MIN_PIXELS = 350

# MaixVision 直接运行时使用这两项。颜色编号见下表。
PREVIEW_SHAPE = "round"
PREVIEW_COLORS = (1, 2, 3, 4, 5, 6)
PREVIEW_SHAPES = ("round", "square", "rectangle")

# MaixPy LAB 阈值初值。装车后用实际物料和照明标定。
# 每项依次为比赛颜色编号、预览名称、L/A/B 各通道的最小值和最大值。
MATERIALS = (
    (1, "Red", [14, 90, 32, 100, 7, 100]),
    (2, "Yellow", [43, 100, -24, 28, 30, 110]),
    (3, "Blue", [12, 57, -8, 95, -110, -23]),
    (4, "Green", [18, 94, -110, -25, 4, 100]),
    (5, "Black", [0, 18, -13, 13, -14, 14]),
    (6, "Light blue", [58, 100, -36, 25, -65, -13]),
)
MATERIAL_NUMBERS = tuple(number for number, _, _ in MATERIALS)


def valid_task_code(payload):
    # 与 vision_robot.task.TaskCode.parse 使用同一规则，供相机单文件运行。
    if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", payload):
        return False
    first_colors, first_slots, second_colors, second_slots = payload.split("+")
    return (len(set(first_colors)) == 3 and set(first_colors) == set(second_colors)
            and sorted(first_slots) == sorted(second_slots) == list("123"))


def matches_preview_shape(blob, shape):
    (origin_x, origin_y), *corners = blob.mini_corners()
    short_side, long_side, _ = sorted(1 + hypot(x - origin_x, y - origin_y) for x, y in corners)
    aspect = short_side / long_side
    fill = blob.pixels() / (short_side * long_side)
    # A filled ellipse occupies about 79% of its rotated bounding rectangle.
    if shape == "round":
        return aspect >= 0.60 and 0.64 <= fill <= 0.90 and blob.compactness() >= 0.70
    if shape == "square":
        return fill >= 0.90 and aspect >= 0.86
    return fill >= 0.90 and 0.30 <= aspect < 0.86


def draw_qr_result(frame, code, payload, image):
    corners = tuple(code.corners())
    for start, end in zip(corners, corners[1:] + corners[:1]):
        frame.draw_line(*start, *end, image.COLOR_GREEN, thickness=3)

    # 默认字体显示 ASCII，完整内容由 DEVICE 控制台输出。
    label = ascii(payload)[1:-1] or "(empty QR)"
    if len(label) > 36:
        label = label[:33] + "..."
    size = image.string_size(label)
    scale = min(1.0, (frame.width() - 10) / max(1, size.width()))
    size = image.string_size(label, scale=scale)
    width, height = size.width() + 8, size.height() + 6
    left = min(x for x, _ in corners)
    top = min(y for _, y in corners) - height - 4
    if top < 26:
        top = max(y for _, y in corners) + 4
    left = max(0, min(left, frame.width() - width))
    top = max(26, min(top, frame.height() - height))
    frame.draw_rect(left, top, width, height, image.COLOR_GREEN, thickness=-1)
    frame.draw_string(left + 4, top + 3, label, image.COLOR_BLACK, scale=scale, wrap=False)


def preview_camera(rotation=180, *, shape=PREVIEW_SHAPE, colors=PREVIEW_COLORS):
    if shape not in PREVIEW_SHAPES:
        raise ValueError(f"Preview shape must be one of {', '.join(PREVIEW_SHAPES)}")
    if not colors or set(colors).difference(MATERIAL_NUMBERS):
        raise ValueError("Preview colors must contain one or more numbers from 1 to 6")

    from maix import app, camera, display, image

    selected_materials = [material for material in MATERIALS if material[0] in colors]
    thresholds = [threshold for _, _, threshold in selected_materials]
    # MaixPy assigns blob.code() bits by position in the selected threshold list.
    labels = {1 << index: f"{number} {name}" for index, (number, name, _) in enumerate(selected_materials)}
    selected_labels = ", ".join(labels.values())
    capture = camera.Camera(WIDTH, HEIGHT)
    preview = display.Display()
    previous_qr = None
    reported_qr = None
    visible_codes = set()
    previous_materials = ()
    print(f"Preview filter: {shape}; colors: {selected_labels}", flush=True)
    print("Show one QR code, or place materials in the camera view.", flush=True)

    while not app.need_exit():
        frame = capture.read()
        if frame is None:
            continue
        if rotation == 180:
            frame.replace(hmirror=True, vflip=True)

        codes = frame.find_qrcodes()
        if codes:
            decoded_codes = [code.payload().strip() for code in codes]
            for code, decoded in zip(codes, decoded_codes):
                draw_qr_result(frame, code, decoded, image)
            seen_codes = set(decoded_codes)
            for decoded in sorted(seen_codes - visible_codes):
                print(f"QR read: {decoded!r}", flush=True)
            visible_codes = seen_codes

            if len(decoded_codes) == 1:
                payload = decoded_codes[0]
                valid = valid_task_code(payload)
                stable = payload == previous_qr
                if stable and payload != reported_qr:
                    if valid:
                        print(f"QR OK: {payload}", flush=True)
                    reported_qr = payload
                status = f"QR OK: {payload}" if stable and valid else "QR: checking task code"
                if stable and not valid:
                    status = "QR read: not a task code"
                previous_qr = payload
            else:
                status = "QR: show one code"
                previous_qr = reported_qr = None
            previous_materials = ()
        else:
            previous_qr = reported_qr = None
            visible_codes = set()
            blobs = frame.find_blobs(thresholds, pixels_threshold=MIN_PIXELS)
            frame_width, frame_height = frame.width(), frame.height()
            detected = set()
            for blob in blobs:
                x, y, width, height = blob[0], blob[1], blob[2], blob[3]
                label = labels.get(blob.code())
                if label is None or width >= frame_width * 0.9 or height >= frame_height * 0.9:
                    continue
                if not matches_preview_shape(blob, shape):
                    continue
                frame.draw_rect(x, y, width, height, image.COLOR_GREEN, thickness=2)
                frame.draw_string(x, max(28, y - 18), label, image.COLOR_WHITE)
                detected.add(label)
            materials = tuple(sorted(detected))
            if materials != previous_materials:
                print("Materials: " + (", ".join(materials) or "none"), flush=True)
                previous_materials = materials
            status = ", ".join(materials) or f"no matching {shape} material"

        frame.draw_rect(0, 0, WIDTH, 26, image.COLOR_BLACK, thickness=-1)
        frame.draw_string(6, 3, status, image.COLOR_WHITE)
        preview.show(frame)


class MaixCapture:
    """OpenCV-compatible capture for the built-in sensor, shared by calibration and UART mode."""

    @staticmethod
    def profile(settings):
        width, height = settings["width"], settings["height"]
        rotation = settings.get("rotation_deg", 0)
        if (type(rotation) is not int or rotation not in (0, 180)
                or any(type(size) is not int or size <= 0 for size in (width, height))):
            raise ValueError("MaixCAM 分辨率必须为正整数，rotation_deg 须为 0 或 180")
        return ["maixcam", width, height, rotation]

    def __init__(self, settings):
        import cv2
        from maix import camera, image

        _, width, height, self.rotation = self.profile(settings)
        cv2.setNumThreads(1)
        self.cv2 = cv2
        self.image = image
        self.camera = camera.Camera(width, height, image.Format.FMT_BGR888,
                                    fps=settings["fps"], buff_num=2)

    def read(self):
        frame = self.camera.read(block_ms=400)
        if frame is None:
            return False, None
        bgr = self.image.image2cv(frame, ensure_bgr=False, copy=True)
        if self.rotation == 180:
            bgr = self.cv2.flip(bgr, -1)
        return True, bgr

    def release(self):
        self.camera.close()


class MaixFrameSource:
    source = "LIVE_CAMERA"

    def __init__(self, settings):
        from vision_robot.vision import VisionEngine

        self.settings = settings
        camera_settings = settings.snapshot()["camera"]
        self.capture_profile = MaixCapture.profile(camera_settings)
        self.engine = VisionEngine()
        self.capture = MaixCapture(camera_settings)
        self.frame_id = 0

    def captured_frame(self):
        # MaixCAM Pro firmware may not support clear_buff(); drain its two buffers.
        self.capture.camera.skip_frames(2)
        ok, frame = self.capture.read()
        if not ok:
            return None
        self.frame_id += 1
        return self.frame_id, monotonic(), frame


def decode_native_qr(frame):
    from maix import image

    codes = image.cv2image(frame, bgr=True, copy=False).find_qrcodes()
    return codes[0].payload().strip() if len(codes) == 1 else ""


def make_vision(application, stations):
    from competition.perception import CameraState, PhotoEvidence
    from competition.maixcam_serial import VisionRequests

    state = CameraState(application, decode_qr=decode_native_qr)
    vision = PhotoEvidence(state, stations, limit_to_sites=True)

    def preflight():
        if state.settings["detector"]["backend"] != "color":
            raise ValueError("请用 MaixCAM 标定工作台的颜色模式完成比赛标定")
        intrinsic = state.settings.get("intrinsics") or {}
        if intrinsic.get("capture_profile") != application.capture_profile:
            raise ValueError("缺少与当前 MaixCAM 分辨率及方向匹配的内参标定")
        vision.preflight()

    return VisionRequests(vision, preflight=preflight)


def run_uart(directory, station_file):
    import fcntl

    from maix import app, err, pinmap, uart
    from competition.maixcam_serial import BAUDRATE, LineReader, write_message
    from vision_robot.settings import Settings

    stations = json.loads(Path(station_file).expanduser().read_text(encoding="utf-8-sig"))
    if not isinstance(stations, dict):
        raise ValueError("工位配置须为 JSON 对象")
    settings = Settings(directory)
    closing = False

    def stop(*_):
        nonlocal closing
        closing = True

    with ExitStack() as stack:
        for sig in (signal.SIGINT, signal.SIGTERM):
            stack.callback(signal.signal, sig, signal.signal(sig, stop))
        lease = stack.enter_context((settings.directory / "server.lock").open("w"))
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise RuntimeError("同一配置正在运行，请先退出标定工作台或已有串口服务") from error
        frames = MaixFrameSource(settings)
        stack.callback(frames.capture.release)
        requests = make_vision(frames, stations)

        def guard():
            if closing or app.need_exit():
                raise InterruptedError("MaixCAM 视觉已停止")

        requests.vision.guard = guard
        err.check_raise(pinmap.set_pin_function("A19", "UART1_TX"), "UART1 TX A19")
        err.check_raise(pinmap.set_pin_function("A18", "UART1_RX"), "UART1 RX A18")
        port = uart.UART("/dev/ttyS1", BAUDRATE)
        stack.callback(port.close)
        reader = LineReader()
        print(f"MaixCAM vision on /dev/ttyS1 @ {BAUDRATE} 8N1", flush=True)
        while not closing and not app.need_exit():
            for message in reader.feed(port.read(256, 10) or b""):
                response = requests.handle(message)
                if response is not None:
                    write_message(port, response)


def main(argv=None):
    args = list(sys.argv[1:] if argv is None else argv)
    if args and args[0] == "calibrate":
        import maix  # The SDK registers signal handlers on first import, before capture threads start.
        from vision_robot.server import main as workbench

        workbench(["--detector", "color", *args[1:]], capture_factory=MaixCapture)
        return
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode")
    preview = modes.add_parser("preview", help="机身屏幕查看扫码和物料识别")
    preview.add_argument("--rotation", type=int, choices=(0, 180), default=180)
    preview.add_argument("--shape", choices=PREVIEW_SHAPES, default=PREVIEW_SHAPE)
    preview.add_argument("--colors", type=int, nargs="+", choices=MATERIAL_NUMBERS,
                         default=PREVIEW_COLORS, help="1 红、2 黄、3 蓝、4 绿、5 黑、6 浅蓝")
    modes.add_parser("calibrate", help="使用 MaixCAM 镜头启动视觉标定工作台")
    serve = modes.add_parser("serve", help="开始 UART1 比赛视觉服务")
    serve.add_argument("--data-dir", required=True, help="机身标定 settings.json 所在目录")
    serve.add_argument("--perception", required=True, help="机身工位配置文件")
    options = parser.parse_args(args)
    if options.mode == "serve":
        run_uart(options.data_dir, options.perception)
    elif options.mode == "preview":
        preview_camera(options.rotation, shape=options.shape, colors=options.colors)
    else:
        preview_camera()


if __name__ == "__main__":
    main()
