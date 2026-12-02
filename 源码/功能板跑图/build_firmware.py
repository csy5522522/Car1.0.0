"""用 Arm GNU Toolchain 生成 STM32F407VET6 功能板跑图固件。"""

import argparse
import contextlib
import io
from itertools import pairwise
from math import dist, ceil
from pathlib import Path
import subprocess
import sys


FOLDER = Path(__file__).resolve().parent
sys.path.insert(0, str(FOLDER.parent))
from run_course import COURSE, HEADING, parse_obstacle, plan_route


def make_routes(args):
    lines = [f"#define COURSE_SPEED_MM_S {args.speed}u"]
    hx, hy = HEADING[args.heading]
    routes = []
    for start, full in (("start1", False), ("start2", False), ("start1", True), ("start2", True)):
        name = f"{start}_{'full' if full else 'qr'}"
        with contextlib.redirect_stdout(io.StringIO()):
            points = plan_route(start, (*COURSE, start) if full else ("qr",), args.size, args.obstacle)
        ox, oy = points[0]
        relative = [((x - ox) * hx + (y - oy) * hy, -(x - ox) * hy + (y - oy) * hx)
                    for x, y in points[1:]]
        if not 1 <= len(relative) <= 128:
            raise ValueError(f"{name} 超出底盘任务路点容量。")
        distance_mm = sum(dist(a, b) for a, b in pairwise(points))
        timeout_ms = ceil(10000 + 3000 * len(relative) + 2000 * distance_mm / args.speed)
        entries = ", ".join(f"{{{x}, {y}}}" for x, y in relative)
        lines.append(f"static const Point {name}[] = {{{entries}}};")
        routes.append(f"    {{{name}, {len(relative)}, {timeout_ms}u}},")
        print(f"{name}: {len(relative)} 段，{distance_mm:.0f} mm，{args.speed} mm/s")
    return "\n".join((*lines, "static const Route ROUTES[] = {", *routes, "};", ""))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--heading", choices=HEADING, default="west", help="车头朝向，west 为图上向左")
    parser.add_argument("--speed", type=int, default=60, help="速度，单位 mm/s")
    parser.add_argument("--size", type=int, default=300, help="车身外接正方形边长，单位 mm")
    parser.add_argument("--obstacle", type=parse_obstacle, action="append", default=[], help="X,Y[,半径]，单位 mm")
    args = parser.parse_args()
    if not 1 <= args.speed <= 1000 or not 1 <= args.size <= 300:
        parser.error("速度须为 1～1000 mm/s，车身外接正方形边长须为 1～300 mm。")

    try:
        header = make_routes(args)
        (FOLDER / "build").mkdir(exist_ok=True)
        (FOLDER / "build" / "routes.h").write_text(header, encoding="ascii")
        commands = (
            ["arm-none-eabi-gcc", "-mcpu=cortex-m4", "-mthumb", "-std=c11", "-Os",
             "-Wall", "-Wextra", "-Werror", "-ffreestanding", "-ffunction-sections",
             "-fdata-sections", "-nostdlib", "-Ibuild", "-Tstm32f407.ld",
             "-Wl,--gc-sections", "main.c", "-lc", "-lgcc", "-o", "build/course_f407.elf"],
            ["arm-none-eabi-size", "build/course_f407.elf"],
            ["arm-none-eabi-objcopy", "-O", "ihex", "build/course_f407.elf", "course_f407.hex"],
        )
        for command in commands:
            subprocess.run(command, cwd=FOLDER, check=True)
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"构建失败：{error}\n")
    print(FOLDER / "course_f407.hex")


if __name__ == "__main__":
    main()
