"""构建 STM32F407 功能板底盘试跑固件。"""

import argparse
from math import ceil, cos, radians, sin
from pathlib import Path
import subprocess
import sys

FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(FOLDER.parent))

from competition.chassis_trial import EXAMPLE, NAMES, route, trial_stations
from competition.config import load, measurement, validate_radar
from competition.navigation import Field

# 场地坐标原点在左下角，X 向图右，Y 向图上。车头始终朝图下。
BODY_LENGTH_MM = 280
BODY_WIDTH_MM = 260
CENTER_START_X_MM = 2100 + BODY_WIDTH_MM // 2  # 蓝区图左边线加半个车宽
CENTER_ROUTE = ((CENTER_START_X_MM, 2250), (2075, 2075), (2075, 1200), (1200, 1200))
FULL_ROUTE = (
    (2250, 2250), (2075, 2075), (2075, 1200), (1200, 1200),
    (1200, 2075), (350, 2075), (350, 1200), (350, 350),
    (1200, 350), (2075, 350), (2250, 150),
)


def write_config(config, folder, chassis_baud, mode, *, first_leg_test=False, to_center=False, full_route=False, key1_field=False):
    nav, radar = config["navigation"], config["radar"]
    fixed_route = to_center or full_route or key1_field
    if fixed_route:
        nav = {**nav, "station_tolerance_mm": 8, "linear_mm_s": 60}
    stations = trial_stations(config)
    for key in ("linear_mm_s", "angular_deg_s", "yaw_tolerance_deg", "station_tolerance_mm"):
        if type(nav[key]) is not int:
            raise ValueError(f"固件配置 {key} 需要整数")
    names = NAMES[:2] if first_leg_test else NAMES
    if key1_field:
        coordinates = ((2270, 2240), (2240, 2240), (2075, 2240), (2075, 1200), (1200, 1200))
    elif full_route:
        coordinates = FULL_ROUTE
    elif to_center:
        coordinates = CENTER_ROUTE
    else:
        coordinates = [stations[name][:2] for name in names]
    if any(type(axis) is not int for point in coordinates for axis in point):
        raise ValueError("固件路点需要整数毫米")
    field = Field(nav, stations)
    body_extents = (ceil(field.transit), ceil(field.transit))
    start_edge_extents = body_extents
    if fixed_route:
        yaw = radians(nav["yaw_tolerance_deg"])
        half_width, half_length = BODY_WIDTH_MM / 2, BODY_LENGTH_MM / 2
        body_x = half_width * cos(yaw) + half_length * sin(yaw)
        body_y = half_length * cos(yaw) + half_width * sin(yaw)
        start_edge_extents = (ceil(body_x), ceil(body_y))
        body_extents = (ceil(body_x + nav["clearance_mm"]), ceil(body_y + nav["clearance_mm"]))
        # Apply the physical footprint at the field boundary during departure and
        # parking in the blue zones. Fixed obstacles always retain clearance.
        last_leg = len(coordinates) - 1
        route_name = "十段通道中线" if full_route else "十字中心"
        for leg, (start, goal) in enumerate(zip(coordinates, coordinates[1:]), 1):
            near_blue_zone = leg == 1 or (full_route and leg == last_leg)
            edge_extents = start_edge_extents if near_blue_zone else body_extents
            if key1_field and leg == 1:
                # The body is aligned with the left field edge and moves straight in.
                # Fixed and sensed obstacles keep the full collision envelope.
                if start != (2400 - half_width, 2100 + half_length) or goal != (start[0] - 30, start[1]):
                    raise ValueError("贴边离开段需由标定起点向场内横移 30 mm")
                edge_extents = (ceil(half_width), body_extents[1])
            if not field.clear(start, goal, body_extents, edge_radius=edge_extents):
                raise ValueError(f"{route_name}试跑路段 {leg} 与车身净空冲突")
    else:
        route(field, names)
    if first_leg_test:
        start, target = coordinates
        if start[0] != target[0] or target[1] >= start[1] or not field.clear(start, target, field.transit):
            raise ValueError("首段试跑需要朝图下方直接前进的名义路线")
    if not fixed_route and max(body_extents) + nav["station_tolerance_mm"] > 150:
        raise ValueError("车身、航向余量和停车误差之和无法保证整车进蓝区")
    count = radar.get("expected_obstacle_count")
    pose = radar["expected_pose"]["1"]
    if pose is not None:
        validate_radar(radar, (1,), require_coverage=False)
        if any(type(value) is not int for value in pose[:2]):
            raise ValueError("雷达保存位姿 X/Y 必须是整数毫米")
    if count is not None and (type(count) is not int or not 0 <= count <= 27):
        raise ValueError("雷达预期障碍数须为 0–27")
    a, b, tx, c, d, ty = radar["field_transform"]
    if (any(type(value) is not int for value in (a, b, tx, c, d, ty))
            or any(value not in (-1, 0, 1) for value in (a, b, c, d))
            or abs(a * d - b * c) != 1 or a * c + b * d):
        raise ValueError("雷达转换需要整数正交轴和整数位移")
    if type(radar["node"]) is not int or not 1 <= radar["node"] <= 254:
        raise ValueError("雷达节点号须为 1–254")
    pad = measurement(radar["obstacle_pad_mm"], "障碍余量 mm", 1, 60)
    x, y, h = pose or (0, 0, 0)
    values = {
        "BOOT_MS": 3000, "CHASSIS_BAUD": chassis_baud, "EMPTY_DEFAULT": int(mode == "empty"),
        "FIRST_LEG_TEST": int(first_leg_test),
        "TO_CENTER": int(to_center), "FULL_ROUTE": int(full_route), "KEY1_FIELD": int(key1_field),
        "START_EDGE_X": start_edge_extents[0], "START_EDGE_Y": start_edge_extents[1],
        "DEPART_SPEED": (50 if key1_field else 46) if fixed_route else nav["linear_mm_s"],
        "SPEED": nav["linear_mm_s"], "YAW_SPEED": nav["angular_deg_s"],
        "YAW_TOLERANCE": nav["yaw_tolerance_deg"], "POINT_TOLERANCE": nav["station_tolerance_mm"],
        "BODY_LENGTH_MM": BODY_LENGTH_MM, "BODY_WIDTH_MM": BODY_WIDTH_MM,
        "BODY_EXTENT_X": body_extents[0], "BODY_EXTENT_Y": body_extents[1], "RADAR_NODE": radar["node"],
        "RADAR_EXPECT_COUNT": -1 if count is None else count, "RADAR_PAD_MM": ceil(pad),
        "RADAR_POSE_REQUIRED": int(pose is not None), "RADAR_POSE_X": x, "RADAR_POSE_Y": y,
        "RADAR_POSE_H": round(h * 64) % 23040,
        "RADAR_A": a, "RADAR_B": b, "RADAR_TX": tx, "RADAR_C": c, "RADAR_D": d, "RADAR_TY": ty,
    }
    lines = ["#ifndef AUTO_CONFIG_H", "#define AUTO_CONFIG_H", ""]
    lines += [f"#define TRIAL_{key} ({value})" for key, value in values.items()]
    continuation = chr(92)
    for key, elements in (("TRIAL_POINTS", coordinates), ("TRIAL_BLOCKED", field.blocked)):
        lines += ["", f"#define {key} {{ {continuation}"]
        lines += ["    {" + ", ".join(map(str, entry)) + "}, " + continuation for entry in elements]
        lines += ["}"]
    lines += ["", "#endif", ""]
    (folder / "auto_config.h").write_text("\n".join(lines), encoding="ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default=EXAMPLE, help="底盘试跑 JSON，尺寸和雷达映射")
    parser.add_argument("--chassis-baud", type=int, choices=(115200, 500000), default=115200,
                        help="与底板 USART1 匹配的波特率，此车实测为 115200")
    parser.add_argument("--mode", choices=("radar", "empty"), default="radar",
                        help="上电默认雷达模式，或专用于人工清空试验场的空场模式")
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument("--first-leg-test", action="store_true", help="空场首段专项试跑，驶到二维码板前后停机")
    trial.add_argument("--to-center", action="store_true", help="KEY1 启动，空场走至十字中心停机")
    trial.add_argument("--full-route", action="store_true", help="KEY1 启动，沿十段通道中线走至启停区 2")
    trial.add_argument("--key1-field", action="store_true", help="KEY1 伸出扫场、收回、绕障、实际读码后沿中线到场地中心")
    qr = parser.add_mutually_exclusive_group()
    qr.add_argument("--qr-cn4", dest="qr_port", action="store_const", const="cn4", help="KEY1 从 CN4 以 9600 接收任务码")
    qr.add_argument("--qr-cn8", dest="qr_port", action="store_const", const="cn8", help="KEY1 从 CN8 以 115200 接收任务码")
    parser.add_argument("--key2-scan", action="store_true", help="保留 KEY1 全程跑图，KEY2 原地伸出雷达并记录启停区 1 扫描")
    args = parser.parse_args()
    if args.key1_field and (args.mode != "radar" or args.chassis_baud != 115200):
        parser.error("--key1-field 需要雷达模式和此车的 115200 底盘串口")
    if args.qr_port and not args.key1_field:
        parser.error(f"--qr-{args.qr_port} 需要 --key1-field")
    if args.key2_scan and (not args.full_route or args.chassis_baud != 115200):
        parser.error("--key2-scan 需要 --full-route 和底板波特率 115200")
    if (args.first_leg_test or args.to_center or args.full_route) and args.mode != "empty":
        parser.error("专项试跑需要 --mode empty")
    test_suffix = "_first_leg_key1" if args.first_leg_test else ""
    if args.to_center:
        test_suffix = "_to_center_left_line_key1_stop_verify"
    if args.full_route:
        test_suffix = "_full_route_key1_stop_verify"
    if args.key2_scan:
        test_suffix += "_key2_scan_batch32_retract_settled"
    if args.key1_field:
        test_suffix = "_key1_u31_1797_right_first_stop3_yaw15"
    if args.qr_port:
        test_suffix += f"_qr_{args.qr_port}"
    variation = f"{args.chassis_baud}_{args.mode}{test_suffix}_imu_wheel_log"
    name = f"auto_trial_f407_{variation}"
    build = FOLDER / "build" / f"auto_trial_{variation}"
    build.mkdir(parents=True, exist_ok=True)
    try:
        write_config(load(args.config), build, args.chassis_baud, args.mode,
                     first_leg_test=args.first_leg_test, to_center=args.to_center, full_route=args.full_route,
                     key1_field=args.key1_field)
        elf = build / f"{name}.elf"
        compiler = [
            "arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-std=c11", "-Os",
            "-Wall", "-Wextra", "-Werror", "-ffreestanding", "-ffunction-sections", "-fdata-sections",
            "-nostdlib", "-DAUTO_TRIAL", f"-I{build}",
        ]
        scan_objects = []
        layout = []
        if args.qr_port:
            compiler.append(f"-DTRIAL_QR_{args.qr_port.upper()}")
        if args.key2_scan or args.key1_field:
            compiler.append("-DTRIAL_KEY2_SCAN=1")
            layout.append("-Wl,--defsym=reserve_key2_flash=1")
            sources = ["key2_field", "key2_log", "key2_servo", "key2_radar"]
            if args.key1_field:
                sources.extend(["route_planner", "qr_alignment"])
            for stem in sources:
                obj = build / (stem + ".o")
                subprocess.run([*compiler, "-c", stem + ".c", "-o", str(obj)], cwd=FOLDER, check=True)
                scan_objects.append(str(obj))
        subprocess.run([
            *compiler, *layout, "-Tstm32f407.ld", "-Wl,--gc-sections",
            *scan_objects, "main.c", "auto_trial.c", "auto_radar.c", "-Wl,--start-group", "-lm", "-lc", "-lgcc",
            "-Wl,--end-group", "-o", str(elf),
        ], cwd=FOLDER, check=True)
        subprocess.run(["arm-none-eabi-size", str(elf)], cwd=FOLDER, check=True)
        image = (build if args.qr_port else FOLDER) / f"{name}.hex"
        subprocess.run(["arm-none-eabi-objcopy", "-O", "ihex", str(elf), str(image)], cwd=FOLDER, check=True)
        print(image)
    except (OSError, KeyError, TypeError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"构建失败：{error}\n")


if __name__ == "__main__":
    main()
