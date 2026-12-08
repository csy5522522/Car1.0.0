"""`python -m competition` 的离线演练、配置检查和车载启动入口。"""

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
import os
from pathlib import Path
import queue
import signal
import sys
import threading
from time import monotonic

from run_course import parse_obstacle
from vision_robot.task import TaskCode

from .config import EXAMPLE, chassis_baud, load, validate
from .mission import Round, RunStatus
from .simulation import simulate


def local_file(config_path, value):
    return Path(config_path).expanduser().resolve().parent / Path(value).expanduser()


def display_root(font_px):
    import tkinter as tk
    from tkinter.font import Font

    try:
        root = tk.Tk()
    except tk.TclError as error:
        raise RuntimeError("打开车载显示失败，请在连接显示屏的本地图形会话运行") from error
    root.title("工创赛智能搬运")
    root.configure(background="#061519", cursor="none")
    root.attributes("-fullscreen", True)
    foreground = "#f1ffec"
    font = Font(family="Noto Sans CJK SC", size=-font_px, weight="bold")
    if (max(font.measure("156+123+516+231"), font.measure("抓取 12    放置 12")) + 8
            > root.winfo_screenwidth() or font.metrics("linespace") * 3 + 12 > root.winfo_screenheight()):
        root.destroy()
        raise ValueError("显示尺寸无法同时容纳完整任务码和两项计数")
    phase = tk.StringVar(value="待机")
    task = tk.StringVar(value="等待扫码")
    counts = tk.StringVar(value="抓取 0    放置 0")
    for value, color in ((phase, "#c3eade"), (task, foreground), (counts, foreground)):
        tk.Label(root, textvariable=value, font=font, fg=color, bg="#061519").pack(expand=True)

    def update(status):
        phase.set(status["phase"])
        task.set(status["task"] or "等待扫码")
        counts.set(f"抓取 {status['picks']}    放置 {status['places']}")

    return root, update


def run_on_robot(config, config_path):
    if os.name != "posix":
        raise RuntimeError("实车入口要求 Raspberry Pi OS 图形会话和 GPIO")
    import serial
    from gpiozero import Button

    from chassis_test import Chassis

    from .arm import Arm
    from .navigation import Navigator
    from .perception import CameraState, PhotoEvidence, SerialScanner
    from .radar import Radar

    start_zone, io = config["start_zone"], config["io"]
    arm_config = load(local_file(config_path, io["arm_file"]))
    vision_port = io.get("vision_port")
    stop = threading.Event()
    messages = queue.SimpleQueue()
    with ExitStack() as stack:
        estop_feedback = Button(io["estop_gpio"], pull_up=True)
        stack.callback(estop_feedback.close)
        launch = Button(io["start_gpio"], pull_up=True, bounce_time=.04)
        stack.callback(launch.close)

        def latch_stop(*_):
            stop.set()

        def cancelled():
            return stop.is_set() or not estop_feedback.is_pressed

        def publish(status):
            messages.put(status)
            print(json.dumps(status, ensure_ascii=False), flush=True)

        estop_feedback.when_released = latch_stop
        if not estop_feedback.is_pressed:
            raise RuntimeError("急停回路打开，禁止启动")
        ports = [io["chassis_port"], io["radar_port"], vision_port or io.get("scanner_port"), arm_config.get("port")]
        ports = [str(Path(port).resolve()) for port in ports if port]
        if len(set(ports)) != len(ports):
            raise ValueError("底盘、雷达、视觉或扫码、机械臂必须使用互相独立的串口")
        drive_port = stack.enter_context(serial.Serial(io["chassis_port"], chassis_baud(io), timeout=.006,
                                                       write_timeout=.05, exclusive=True))
        radar_port = stack.enter_context(serial.Serial(io["radar_port"], 115200, timeout=.02,
                                                       write_timeout=.05, exclusive=True))
        drive_port.reset_input_buffer()
        navigation = Navigator(Chassis(drive_port), Radar(radar_port, config["radar"], start_zone),
                               config["navigation"], start_zone)
        if vision_port:
            from .maixcam_serial import BAUDRATE as VISION_BAUDRATE, SerialVision

            stream = stack.enter_context(serial.Serial(vision_port, VISION_BAUDRATE, timeout=0,
                                                        write_timeout=.12, exclusive=True))
            stream.reset_input_buffer()
            vision = SerialVision(stream)
        else:
            from vision_robot.server import Application
            from vision_robot.settings import Settings

            stations = load(local_file(config_path, io["perception_file"]))
            scanner = None
            if io.get("scanner_port"):
                scanner = SerialScanner(io["scanner_port"])
                stack.callback(scanner.close)
            app = Application(Settings(io["vision_directory"]))
            vision = PhotoEvidence(CameraState(app), stations, task_reader=scanner)
            app.start(analyze=False)
            stack.callback(app.close)
        arm = Arm(arm_config, refresh_target=vision.observe_target)
        stack.callback(arm.close)
        run = Round(navigation, arm, vision, publish, cancelled)
        vision.guard = run.guard
        root, update = display_root(io["display_font_px"])
        close_requested = threading.Event()

        def close_window(*_):
            close_requested.set()
            stop.set()

        for sig in (signal.SIGINT, signal.SIGTERM):
            previous = signal.signal(sig, close_window)
            stack.callback(signal.signal, sig, previous)

        def worker():
            try:
                navigation.preflight()
                arm.preflight()
                vision.preflight()
                vision.check_capture(monotonic() + 15)
                released = False
                publish(asdict(RunStatus(detail=f"启停区 {start_zone} · 等待车载启动键")))
                while not cancelled():
                    if not launch.is_pressed:
                        released = True
                    elif released:
                        run.run()
                        return
                    stop.wait(.025)
                raise RuntimeError("急停回路打开或已取消待机")
            except Exception as error:
                if run.started is None:
                    publish(asdict(RunStatus(phase="启动检查失败", detail=str(error))))
                print(str(error), file=sys.stderr, flush=True)

        thread = threading.Thread(target=worker, name="competition-round")
        thread.start()

        def poll():
            while not messages.empty():
                update(messages.get_nowait())
            if close_requested.is_set() and not thread.is_alive():
                root.destroy()
            else:
                root.after(40, poll)

        root.protocol("WM_DELETE_WINDOW", close_window)
        root.after(0, poll)
        try:
            root.mainloop()
        finally:
            stop.set()
            thread.join()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    models = parser.add_subparsers(dest="mode", required=True)
    demo = models.add_parser("simulate", help="离线运行真实赛序和地图规划")
    demo.add_argument("--config", default=EXAMPLE)
    demo.add_argument("--task", default="156+123+516+231")
    demo.add_argument("--start", type=int, choices=[1, 2])
    demo.add_argument("--obstacle", type=parse_obstacle, action="append", default=[])
    demo.add_argument("--fault", choices=["pick", "place", "timeout"])
    demo.add_argument("--verbose", action="store_true")
    screen = models.add_parser("display-test", help="只显示标定样例，使用尺子量屏上字体实际高度")
    screen.add_argument("--font-px", type=int, default=56)
    for name, description in (("check", "离线检查参赛配置"), ("run", "在树莓派上等待车载按钮发车")):
        mode = models.add_parser(name, help=description)
        mode.add_argument("--config", required=True)
        mode.add_argument("--start", type=int, choices=[1, 2], help="使用本轮抽定的启停区，不改写配置")
    args = parser.parse_args()
    try:
        if args.mode == "display-test":
            if not 16 <= args.font_px <= 400:
                raise ValueError("字体像素高度须在 16–400 之间")
            root, update = display_root(args.font_px)
            update(asdict(RunStatus("字高测量", "156+123+516+231", 12, 12)))
            root.bind("<Escape>", lambda _: root.destroy())
            root.mainloop()
            return
        config = load(args.config)
        if args.start is not None:
            config["start_zone"] = args.start
        if args.mode == "simulate":
            validate(config)
            task = TaskCode.parse(args.task)

            def publish(status):
                if args.verbose or status["phase"] in {"完成", "中止"}:
                    print(json.dumps({"mode": "SIMULATION", **status}, ensure_ascii=False))

            run = simulate(config, task.raw, args.obstacle, args.fault, publish)
            print(json.dumps({"storage": run.storage}, ensure_ascii=False))
        else:
            validate(config, live=True)
            if args.mode == "check":
                from .arm import validate_arm_config

                io = config["io"]
                validate_arm_config(load(local_file(args.config, io["arm_file"])))
                if io.get("vision_port"):
                    print("MaixCAM 串口视觉将在上车启动检查中验证机身标定和实时画面。")
                else:
                    from vision_robot.settings import Settings

                    from .perception import PhotoEvidence

                    stations = load(local_file(args.config, io["perception_file"]))
                    PhotoEvidence(None, stations).preflight(Settings(io["vision_directory"]).snapshot())
                print("配置结构检查通过。传感器、机构和场地仍需实车验收。")
            else:
                run_on_robot(config, args.config)
    except (ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
