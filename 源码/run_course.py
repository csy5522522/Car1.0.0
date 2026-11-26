"""2027 工创赛智能物流搬运初赛，创源启明 V3 底盘跑图。

以规则图 1 左下角为原点，X 向右，Y 向上，坐标单位为毫米。
省略 --port 时只打印路线。实车执行前核对车身尺寸、起点、朝向和现场障碍。
"""

import argparse
from collections import defaultdict
from heapq import heappop, heappush
from itertools import pairwise
from math import dist, hypot, isfinite
from secrets import randbelow
import struct
import sys
import time

from chassis_test import BAUD_RATE, Chassis


FIELD_MM = 2400
LANES_MM = (325, 1200, 2075)  # 外侧线避开靠边的装置，中间线在十字车道中央。
CLEARANCE_MM = 15
STATIONS = {
    "start1": (2250, 2250),
    "start2": (2250, 150),
    "qr": (2075, 1200),
    "raw": (1200, 2075),
    "process": (1200, 325),
    "storage": (325, 1200),
}
STATION_NAMES = {
    "start1": "启停区 1", "start2": "启停区 2", "qr": "二维码板前",
    "raw": "原料区前", "process": "粗加工区前", "storage": "暂存区前",
}
COURSE = ("qr", "raw", "process", "storage", "raw", "process", "storage")
FIXTURES = (
    (0, 910, 150, 1490),       # 暂存区 150 × 580
    (910, 0, 1490, 150),       # 粗加工区 580 × 150
    (950, 2315, 1450, 2400),   # 原料转盘在顶部的保守占用范围
)
HEADING = {"east": (1, 0), "north": (0, 1), "west": (-1, 0), "south": (0, -1)}


def clear_segment(start, end, size_mm, obstacles):
    """检查固定朝向的方形车身沿一条水平或竖直路段扫过的区域。"""
    half = size_mm / 2
    x1, x2 = sorted((start[0], end[0]))
    y1, y2 = sorted((start[1], end[1]))
    if min(x1, y1) < half or max(x2, y2) > FIELD_MM - half:
        return False
    pad = half + CLEARANCE_MM
    x1, y1, x2, y2 = x1 - pad, y1 - pad, x2 + pad, y2 + pad
    yellow = (
        (x, y, x + 450, y + 450)
        for x in (550, 1400) for y in (550, 1400)
    )
    for left, bottom, right, top in (*FIXTURES, *yellow):
        if x1 <= right and x2 >= left and y1 <= top and y2 >= bottom:
            return False
    for ox, oy, radius in obstacles:
        dx = max(x1 - ox, 0, ox - x2)
        dy = max(y1 - oy, 0, oy - y2)
        if hypot(dx, dy) <= radius:
            return False
    return True


def course_graph(size_mm, obstacles):
    edges = [
        ((a, fixed), (b, fixed))
        for fixed in LANES_MM for a, b in pairwise(LANES_MM)
    ] + [
        ((fixed, a), (fixed, b))
        for fixed in LANES_MM for a, b in pairwise(LANES_MM)
    ]
    for name, lane_y in (("start1", LANES_MM[-1]), ("start2", LANES_MM[0])):
        start = STATIONS[name]
        edges.extend(pairwise((start, (start[0], lane_y), (LANES_MM[-1], lane_y))))

    graph = defaultdict(list)
    for a, b in edges:
        if clear_segment(a, b, size_mm, obstacles):
            graph[a].append(b)
            graph[b].append(a)
    return graph


def shortest_path(graph, start, goal):
    queue = [(0, start)]
    distances = {start: 0}
    previous = {}
    while queue:
        cost, point = heappop(queue)
        if point == goal:
            path = [goal]
            while path[-1] != start:
                path.append(previous[path[-1]])
            return path[::-1]
        if cost != distances[point]:
            continue
        for neighbor in graph[point]:
            candidate = cost + dist(point, neighbor)
            if candidate < distances.get(neighbor, float("inf")):
                distances[neighbor] = candidate
                previous[neighbor] = point
                heappush(queue, (candidate, neighbor))
    raise ValueError("当前车道网没有可用路线")


def plan_route(start, goals, size_mm, obstacles):
    graph = course_graph(size_mm, obstacles)
    points = [STATIONS[start]]
    for destination in goals:
        try:
            leg = shortest_path(graph, points[-1], STATIONS[destination])
        except ValueError as error:
            raise ValueError(f"{STATION_NAMES[start]} → {STATION_NAMES[destination]}：{error}") from error
        print(f"{STATION_NAMES[start]} → {STATION_NAMES[destination]}  "
              + " → ".join(str(point) for point in leg))
        points.extend(leg[1:])
        start = destination
    return points


def move_payload(task_id, index, origin, point, heading, speed_mm_s):
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    hx, hy = HEADING[heading]
    forward = dx * hx + dy * hy
    left = -dx * hy + dy * hx
    speed = speed_mm_s * 10
    # 任务模式 2，所有目标相对同一个准备起点。每段走直线、定航向、到点停车。
    return struct.pack("<HHiiiBBBIIBII", task_id, index, forward * 10, left * 10, 0,
                       0, 0, 1, speed, speed, 0, 0, 0)


def wait_task(chassis, task_id, count, expected, waiting, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        reply = chassis.request(0x55, struct.pack("<H", task_id), reply_size=32)
        reported_id = struct.unpack_from("<H", reply, 2)[0]
        received, total, current, bad_index = struct.unpack_from("<HHHH", reply, 8)
        if reported_id != task_id or received != count or total != count:
            raise RuntimeError("任务回读的编号或指令数量不一致。")
        state = reply[4]
        if state == expected:
            if state == 5 and current != count:
                raise RuntimeError("底盘报告完成，但当前指令序号与任务长度不符。")
            return
        if state not in waiting:
            index = "无" if bad_index == 0xFFFF else str(bad_index + 1)
            raise RuntimeError(f"任务状态 {state}，原因 {reply[6]:02X}，错误路点 {index}。")
        if state == 4:
            chassis.request(0x09)
        time.sleep(0.1)
    raise RuntimeError(f"等待任务状态 {expected} 超时。")


def drive(chassis, points, heading, speed, distance_mm):
    info = chassis.request(0x01, reply_size=28)
    if info[2] != 3:
        raise RuntimeError("需要创源启明 V3 底盘协议。")
    capabilities = chassis.request(0x37, reply_size=22)
    features = struct.unpack_from("<I", capabilities, 18)[0]
    if not features & (1 << 8):
        raise RuntimeError("底盘固件不支持 50–55 完整任务接口。")
    layout = chassis.request(0x0E, reply_size=95)
    if layout[18] != 1:
        raise RuntimeError("当前路线需要支持定航向横移的麦克纳姆底盘。")
    limits = chassis.request(0x3C, reply_size=59)
    if limits[2] != 1:
        raise RuntimeError("底盘 RAM 参数未确认，请先在底盘上位机应用并回读参数。")
    if speed * 10 > struct.unpack_from("<I", limits, 3)[0]:
        raise RuntimeError("设置速度超过底盘当前线速度上限。")
    if input("确认起点、车头方向和障碍位置均已核对，且物理急停可用，输入 YES 启动：").strip() != "YES":
        return

    chassis.request(0x06)
    flags, velocities = chassis.status()
    if flags & (1 | 1 << 8) or any(velocities):
        raise RuntimeError("底盘未停稳、仍处于使能状态或报告安全故障。")

    task_id = 1 + randbelow(65535)
    count = len(points) - 1
    chassis.request(0x50, struct.pack("<HHB", task_id, count, 2))
    for index, point in enumerate(points[1:]):
        chassis.request(0x51, move_payload(task_id, index, points[0], point, heading, speed))
    chassis.request(0x53, struct.pack("<H", task_id))
    wait_task(chassis, task_id, count, expected=3, waiting=(1, 2), timeout=8)

    try:
        chassis.request(0x54, struct.pack("<HB", task_id, 1))
        print(f"任务 {task_id} 已启动，正在等待底盘完成。")
        run_timeout = 10 + 3 * count + 2 * distance_mm / speed
        wait_task(chassis, task_id, count, expected=5, waiting=(4,), timeout=run_timeout)
    finally:
        try:
            chassis.request(0x06)
            flags, _ = chassis.status()
            if flags & 1:
                raise RuntimeError("底盘仍报告使能。")
        except (OSError, RuntimeError) as error:
            print(f"无法确认 STOP 已禁用驱动，请立即使用物理急停。{error}", file=sys.stderr)
            raise
    print("底盘报告路线完成，已确认驱动禁用。")


def parse_obstacle(text):
    try:
        values = tuple(map(float, text.split(",")))
        if len(values) == 2:
            values += (25.0,)
        x, y, radius = values
        if all(map(isfinite, values)) and 0 <= x <= FIELD_MM and 0 <= y <= FIELD_MM and radius > 0:
            return values
    except ValueError:
        pass
    raise argparse.ArgumentTypeError("障碍用 X,Y 或 X,Y,半径（mm），例如 2075,1650。")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", type=int, choices=(1, 2), default=1, help="规则图上的启停区编号")
    parser.add_argument("--goal", choices=COURSE[:4], help="只试跑到指定站点；省略则跑两批路线并返回")
    parser.add_argument("--heading", choices=HEADING, default="west", help="发车时车头朝向，west 是图上向左")
    parser.add_argument("--speed", type=int, default=100, help="巡航速度，单位 mm/s")
    parser.add_argument("--size", type=int, default=300, help="包含伸出部件的车身外接正方形边长，单位 mm")
    parser.add_argument("--obstacle", type=parse_obstacle, action="append", default=[], help="障碍坐标 X,Y，可重复")
    parser.add_argument("--port", help="实车控制串口，例如 COM5 或 /dev/ttyUSB0")
    args = parser.parse_args()
    if args.speed <= 0 or not 0 < args.size <= 300:
        parser.error("速度必须大于零，车身外接正方形边长须在 1～300 mm 内。")

    start = f"start{args.start}"
    goals = (args.goal,) if args.goal else (*COURSE, start)
    try:
        points = plan_route(start, goals, args.size, args.obstacle)
        distance_mm = sum(dist(a, b) for a, b in pairwise(points))
        print(f"{len(points) - 1} 段，约 {distance_mm:.0f} mm。发车车头朝 {args.heading}，速度 {args.speed} mm/s。")
        if not args.port:
            return

        import serial

        with serial.Serial(args.port, BAUD_RATE, timeout=0.01, write_timeout=0.08) as port:
            port.reset_input_buffer()
            drive(Chassis(port), points, args.heading, args.speed, distance_mm)
    except ImportError:
        parser.exit(1, "请先运行 python -m pip install pyserial\n")
    except KeyboardInterrupt:
        parser.exit(130, "程序已中断，请现场确认小车停稳。\n")
    except (OSError, RuntimeError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
