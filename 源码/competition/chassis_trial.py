"""按标注路线单独验证麦轮底盘和静态障碍绕行。"""

import argparse
from contextlib import ExitStack
from itertools import pairwise
from math import dist
import os
from pathlib import Path
import sys
from time import monotonic

from chassis_test import Chassis
from run_course import STATIONS, parse_obstacle

from .config import chassis_baud, load, measurement, validate_radar
from .navigation import Field, Navigator, compress, inside_start_zone
from .radar import Radar


EXAMPLE = Path(__file__).with_name("chassis_trial.example.json")
HEADING = 270  # Field −Y is the direction of the chassis front throughout this trial.
LABELS = {
    "start": "启停区 1", "qr": "二维码板前", "center": "十字中心", "raw": "原料区前",
    "northwest": "左上转角", "storage": "暂存区前", "southwest": "左下转角",
    "process": "粗加工区旁", "parking_entry": "启停区 2 北侧", "finish": "启停区 2",
}
NAMES = tuple(LABELS)


def trial_stations(config):
    if config.get("schema") != 1:
        raise ValueError("底盘试跑配置版本须为 1")
    nav = config["navigation"]
    measurement(nav["body_mm"], "车体外接正方形边长 mm", 1, 300)
    measurement(nav["clearance_mm"], "路径余量 mm", 1, 40)
    measurement(nav["yaw_tolerance_deg"], "航向容差 °", 1, 8)
    measurement(nav["station_tolerance_mm"], "停车容差 mm", 1, 10)
    measurement(nav["linear_mm_s"], "线速度 mm/s", 10, 800)
    measurement(nav["angular_deg_s"], "角速度 °/s", 5, 180)
    result = {}
    for name in NAMES:
        x, y = nav["waypoints"][name]
        measurement(x, f"{LABELS[name]} X", 1, 2399)
        measurement(y, f"{LABELS[name]} Y", 1, 2399)
        result[name] = (x, y, HEADING)
    if (result["start"][:2], result["finish"][:2]) != (STATIONS["start1"], STATIONS["start2"]):
        raise ValueError("初始与最终路点须是启停区 1、2 的中心")
    return result


def route(field, names, guard=lambda: None):
    """Prefer the red line, replan a blocked leg without skipping the requested checkpoints."""
    stations = field.stations
    for name in names:
        point = stations[name][:2]
        if not field.clear(point, point, field.transit):
            raise ValueError(f"{LABELS[name]}路点被障碍或车身边界占用，无法试跑")
    legs = {}
    for source, target in pairwise(names):
        guard()
        start, end = stations[source][:2], stations[target][:2]
        if start == end:
            raise ValueError(f"{LABELS[source]}与{LABELS[target]}重合")
        if (start[0] == end[0] or start[1] == end[1]) and field.clear(start, end, field.transit):
            points = [start, end]
        else:
            try:
                points = compress(field.path(start, end))
            except ValueError as error:
                raise ValueError(f"{LABELS[source]} → {LABELS[target]} 找不到安全绕行路线") from error
        legs[source, target] = [(p, HEADING, False) for p in points[1:]]
    return legs


def show_plan(field, legs, speed):
    length = 0.
    for (source, target), segments in legs.items():
        points = [field.stations[source][:2], *(point for point, _, _ in segments)]
        length += sum(dist(a, b) for a, b in pairwise(points))
        print(f"{LABELS[source]} → {LABELS[target]}    " + " → ".join(map(str, points)))
    print(f"路线 {length / 1000:.2f} m，按 {speed:g} mm/s 匀速约 {length / speed:.1f} s，另计停车和加减速。")
    return length


def open_serial(device, baud, timeout):
    import serial

    options = {"exclusive": True} if os.name == "posix" else {}
    return serial.Serial(device, baud, timeout=timeout, write_timeout=.05, **options)


def device_name(io, key):
    device = io.get(key)
    if not isinstance(device, str) or not device.strip():
        raise ValueError(f"请填写核对后的 {key}")
    return device


def scan_deadline():
    deadline = monotonic() + 12

    def guard():
        if monotonic() >= deadline:
            raise TimeoutError("起点扫描和建图超时")

    return deadline, guard


def preview(config, stations, names, obstacles):
    pad = measurement(config["radar"]["obstacle_pad_mm"], "障碍附加余量 mm", 1, 60)
    field = Field(config["navigation"], stations, [(x, y, r + pad) for x, y, r in obstacles])
    print("离线路线预览，车头统一朝图下方。")
    show_plan(field, route(field, names), config["navigation"]["linear_mm_s"])


def on_hardware(config, stations, names, scan_only, empty):
    settings = config["radar"]
    io = config["io"]
    if not empty:
        validate_radar(settings, (1,), require_coverage=not scan_only)
        radar_device = device_name(io, "radar_port")
    if not scan_only:
        chassis_device = device_name(io, "chassis_port")
        if not empty and Path(chassis_device).resolve() == Path(radar_device).resolve():
            raise ValueError("底盘和雷达必须是不同串口")
        if config.get("field_measured") is not True:
            raise ValueError("请先实测现场尺寸、车体尺寸、起点朝向与余量，然后确认 field_measured")
        if not empty and settings.get("expected_obstacle_count") is None:
            raise ValueError("试跑前填写实地布置的障碍数，空场填 0")

    with ExitStack() as stack:
        radar = None
        if not empty:
            port = stack.enter_context(open_serial(radar_device, 115200, .02))
            radar = Radar(port, settings, 1)
        if scan_only:
            deadline, guard = scan_deadline()
            obstacles = radar.scan(deadline, guard)
            print(f"启停区 1 扫描到 {len(obstacles)} 个障碍，以下为场地坐标和带余量的半径（mm）。")
            for obstacle in obstacles:
                print(obstacle)
            field = Field(config["navigation"], stations, obstacles)
            show_plan(field, route(field, names), config["navigation"]["linear_mm_s"])
            return

        port = stack.enter_context(open_serial(chassis_device, chassis_baud(io), .006))
        port.reset_input_buffer()
        nav = Navigator(Chassis(port), radar, config["navigation"], 1, stations=stations)
        nav.preflight()
        deadline, guard = scan_deadline()
        nav.prepare_field(deadline, guard, obstacles=() if empty else None)
        nav.routes = route(nav.field, names, guard)
        if empty:
            print("人工清空场地试跑，须确认整条路线无障碍。")
        else:
            print(f"启停区 1 实际扫描到 {len(nav.field.obstacles)} 个障碍。")
        length = show_plan(nav.field, nav.routes, nav.speed)
        if input("核对起点、朝下的车头、清场和物理急停，确认现有障碍保持不动，输入 GO 试跑：").strip() != "GO":
            print("底盘保持待机。")
            return
        nav.verify_start_pose()
        deadline = monotonic() + 2 * length / nav.speed + 5 * sum(map(len, nav.routes.values()))
        last_motion = monotonic()

        def guard_motion(*, moving=False):
            nonlocal last_motion
            now = monotonic()
            if now >= deadline:
                raise TimeoutError("底盘试跑超过路线时间预算")
            if moving:
                last_motion = now
            elif now - last_motion >= 4:
                raise TimeoutError("连续 4 秒未读到有效运动反馈，已停止试跑")

        try:
            for name in names[1:]:
                x, y, heading = nav.go(name, deadline, guard_motion)
                if name == "finish" and not inside_start_zone((x, y), stations[name][:2], nav.field.transit):
                    raise RuntimeError("未确认整车投影进入启停区 2")
                print(f"已停稳于{LABELS[name]}  X={x:.1f}  Y={y:.1f}  航向={heading % 360:.1f}°", flush=True)
        finally:
            nav.halt()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("plan", "scan", "run"),
                        help="plan 离线规划，scan 仅连雷达扫描，run 预检和规划后试跑")
    parser.add_argument("--config", default=EXAMPLE)
    parser.add_argument("--to", choices=NAMES[1:], default="finish", help="试跑或预览至指定路点")
    parser.add_argument("--obstacle", type=parse_obstacle, action="append", default=[],
                        help="仅离线用，测试障碍的 X,Y[,半径]，可多次指定")
    parser.add_argument("--empty", action="store_true", help="仅 run 使用，在人工清空的场地独立试底盘")
    args = parser.parse_args()
    if args.mode != "plan" and args.obstacle:
        parser.error("scan/run 使用起点真实雷达数据；手动障碍只供 plan 演练")
    if args.mode != "run" and args.empty:
        parser.error("--empty 只用于 run 空场底盘试跑")
    try:
        config = load(args.config)
        stations = trial_stations(config)
        names = NAMES[:NAMES.index(args.to) + 1]
        if args.mode == "plan":
            preview(config, stations, names, args.obstacle)
        else:
            on_hardware(config, stations, names, args.mode == "scan", args.empty)
    except KeyboardInterrupt:
        parser.exit(130, "试跑已中断，现场确认车辆已停稳。\n")
    except (EOFError, ImportError, KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
        print(str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
