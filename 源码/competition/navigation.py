"""从场地图规划直角路线，以 V3 租约速度和里程计执行逐工位移动。"""

from collections import defaultdict
from itertools import pairwise, product
from math import cos, dist, hypot, radians, sin, sqrt
import struct
from time import monotonic, sleep

from run_course import FIELD_MM, FIXTURES, LANES_MM, shortest_path


def angular_error(target, actual):
    return (target - actual + 180) % 360 - 180


def rotate(x, y, angle):
    cs, sn = cos(radians(angle)), sin(radians(angle))
    return x * cs - y * sn, x * sn + y * cs


class Field:
    def __init__(self, geometry, stations, obstacles=()):
        self.stations = stations
        self.obstacles = tuple(obstacles)
        self.yaw_tolerance = geometry["yaw_tolerance_deg"]
        half = geometry["body_mm"] / 2
        margin = geometry["clearance_mm"]
        self.transit = half * sum(rotate(1, 0, self.yaw_tolerance)) + margin
        self.turn = half * sqrt(2) + margin
        self.blocked = tuple(FIXTURES) + tuple(
            (x, y, x + 450, y + 450) for x, y in product((550, 1400), repeat=2))

    def clear(self, a, b, radius, *, edge_radius=None):
        left, right = sorted((a[0], b[0]))
        bottom, top = sorted((a[1], b[1]))
        radius_x, radius_y = radius if isinstance(radius, tuple) else (radius, radius)
        if edge_radius is None:
            edge_radius = (radius_x, radius_y)
        edge_x, edge_y = edge_radius if isinstance(edge_radius, tuple) else (edge_radius, edge_radius)
        if left < edge_x or bottom < edge_y or right > FIELD_MM - edge_x or top > FIELD_MM - edge_y:
            return False
        left, bottom, right, top = left - radius_x, bottom - radius_y, right + radius_x, top + radius_y
        if any(left <= x2 and right >= x1 and bottom <= y2 and top >= y1
               for x1, y1, x2, y2 in self.blocked):
            return False
        return all(hypot(max(left - x, 0, x - right), max(bottom - y, 0, y - top)) > r
                   for x, y, r in self.obstacles)

    def path(self, start, end):
        """加密名义车道的可通行中心线。"""
        coordinates = set(LANES_MM)
        coordinates.update(range(150, FIELD_MM, 50))
        xs = sorted(coordinates | {start[0], end[0]})
        ys = sorted(coordinates | {start[1], end[1]})
        graph = defaultdict(list)
        for fixed, axis, horizontal in [(y, xs, True) for y in ys] + [(x, ys, False) for x in xs]:
            line = [(p, fixed) if horizontal else (fixed, p) for p in axis]
            for a, b in pairwise(line):
                if self.clear(a, b, self.transit):
                    graph[a].append(b)
                    graph[b].append(a)
        return shortest_path(graph, start, end)


def compress(points):
    compressed = [points[0]]
    for point in points[1:]:
        if len(compressed) > 1 and any(compressed[-2][i] == compressed[-1][i] == point[i]
                                       for i in (0, 1)):
            compressed[-1] = point
        else:
            compressed.append(point)
    return compressed


class Navigator:
    def __init__(self, chassis, radar, config, start, clock=monotonic, pause=sleep, *, stations=None):
        self.chassis = chassis
        self.radar = radar
        self.config = config
        self.clock = clock
        self.pause = pause
        self.field = None
        self.origin = None
        self.current = "start"
        if stations is None:
            stations = {station: tuple(pose) for station, pose in config["stations"].items()
                        if station in {"qr", "raw", "process", "storage"}}
            stations["start"] = tuple(config["stations"][f"start{start}"])
        self.stations = stations
        self.speed = config["linear_mm_s"]
        self.yaw_speed = config["angular_deg_s"]
        self.tolerance = config["station_tolerance_mm"]
        self.routes = {}

    def _request(self, command, data=b"", reply_size=2, timeout=.08):
        return self.chassis.request(command, data, reply_size=reply_size, timeout=timeout)

    def _sample(self):
        reply = self._request(0x3B, reply_size=54)
        flags = struct.unpack_from("<H", reply, 6)[0]
        vx, vy, w, x, y, heading = struct.unpack_from("<iiiiii", reply, 14)
        if flags & (1 << 8):
            raise RuntimeError("底盘报告安全故障")
        return flags, (vx / 10, vy / 10, w / 100), (x / 10, y / 10, heading / 100)

    def preflight(self):
        info = self._request(0x01, reply_size=28)
        layout = self._request(0x0E, reply_size=95)
        limits = self._request(0x3C, reply_size=59)
        linear = struct.unpack_from("<I", limits, 3)[0]
        angular = struct.unpack_from("<I", limits, 15)[0]
        if info[2] != 3 or layout[18] != 1:
            raise RuntimeError("需要 V3 麦克纳姆底盘")
        if limits[2] != 1 or round(self.speed * 10) > linear or round(self.yaw_speed * 100) > angular:
            raise RuntimeError("底盘 RAM 未确认或巡航上限不符")
        flags, velocity, _ = self._sample()
        if flags & 1 or any(velocity):
            raise RuntimeError("启动检查要求底盘停稳且驱动已禁用")

    def prepare_field(self, deadline, guard, *, obstacles=None):
        flags, velocity, self.origin = self._sample()
        if flags & 1 or any(velocity):
            raise RuntimeError("启停区内底盘未停稳")
        if obstacles is None:
            obstacles = self.radar.scan(deadline, guard)
        self.field = Field(self.config, self.stations, obstacles)

    def verify_start_pose(self):
        flags, velocity, sample = self._sample()
        if (flags & 1 or any(velocity) or dist(sample[:2], self.origin[:2]) > self.tolerance
                or abs(angular_error(sample[2], self.origin[2])) > 1):
            raise RuntimeError("扫描或等待后车辆已偏离原始启停位姿，请重新摆车扫描")

    def prepare(self, deadline, guard):
        self.prepare_field(deadline, guard)
        self._plan(deadline, guard)

    def _plan(self, deadline, guard):
        for source, target in pairwise(("start", "qr", "raw", "process", "storage", "raw",
                                        "process", "storage", "start")):
            guard()
            if self.clock() >= deadline:
                raise TimeoutError("初始扫描和规划超时")
            if (source, target) in self.routes:
                continue
            a, b = self.stations[source], self.stations[target]
            points = self.field.path(a[:2], b[:2])
            if a[2] == b[2]:
                self.routes[source, target] = [(point, a[2], False) for point in compress(points)[1:]]
                continue
            pivot = next((i for i in range(len(points) - 1, -1, -1)
                          if self.field.clear(points[i], points[i], self.field.turn)), None)
            if pivot is None:
                raise ValueError(f"工位 {target} 路段缺少可安全转向的空间")
            self.routes[source, target] = (
                [(point, a[2], False) for point in compress(points[:pivot + 1])[1:]]
                + [(points[pivot], b[2], True)]
                + [(point, b[2], False) for point in compress(points[pivot:])[1:]])

    def _pose(self, sample):
        x, y, heading = sample
        ox, oy, oh = self.origin
        sx, sy, sh = self.stations["start"]
        dx, dy = rotate(x - ox, y - oy, sh - oh)
        return sx + dx, sy + dy, heading - oh + sh

    def halt(self):
        self._request(0x06)
        deadline = self.clock() + .6
        while self.clock() < deadline:
            flags, velocity, _ = self._sample()
            if not flags & 1 and not any(velocity):
                return
            self.pause(.025)
        raise RuntimeError("底盘停止后仍未确认驱动禁用和零速度")

    def _move(self, point, heading, deadline, guard, turning=False):
        guard()
        try:
            self._request(0x0F, struct.pack("<BII", 1,
                          round(self.speed * 10), round(self.yaw_speed * 100)))
            while self.clock() < deadline:
                cycle = self.clock()
                guard()
                flags, velocity, sample = self._sample()
                if not flags & 1 or flags & (1 << 7):
                    raise RuntimeError("底盘授权中断或速度租约失效")
                if hypot(*velocity[:2]) >= 4 or abs(velocity[2]) >= 2:
                    guard(moving=True)
                x, y, yaw = self._pose(sample)
                angle = angular_error(heading, yaw)
                dx, dy = point[0] - x, point[1] - y
                remaining = hypot(dx, dy)
                radius = self.field.turn if turning else self.field.transit
                if not self.field.clear((x, y), point, radius):
                    raise RuntimeError("当前里程计位置或剩余路线不能确认车辆投影安全")
                if remaining <= self.tolerance and abs(angle) <= 1.0:
                    return
                if (turning and remaining > self.tolerance) or (
                        not turning and abs(angle) > self.field.yaw_tolerance):
                    raise RuntimeError("超出标定的位置或航向跟踪范围")
                forward, left = rotate(dx, dy, -yaw)
                gain = 0 if turning or remaining <= self.tolerance else min(self.speed / remaining, 2.0)
                turn_speed = max(-self.yaw_speed, min(self.yaw_speed, angle * 2.5))
                velocity_data = struct.pack("<iiiI", round(forward * gain * 10),
                                            round(left * gain * 10), round(turn_speed * 100), 150)
                guard()
                self._request(0x10, velocity_data)
                self.pause(max(0, .05 - (self.clock() - cycle)))
            raise TimeoutError("工位导航超时")
        finally:
            self.halt()

    def go(self, name, deadline, guard):
        x, y, heading = self.stations[name]
        for point, angle, turning in self.routes[self.current, name]:
            self._move(point, angle, deadline, guard, turning=turning)
        _, _, sample = self._sample()
        px, py, yaw = self._pose(sample)
        if dist((x, y), (px, py)) > self.tolerance or abs(angular_error(heading, yaw)) > 1:
            raise RuntimeError("停车后位姿未达到工位验证范围")
        if name == "start" and not inside_start_zone((px, py), (x, y), self.field.transit):
            raise RuntimeError("未确认整车投影进入启停区")
        self.current = name
        return px, py, yaw


def inside_start_zone(point, center, radius):
    return max(abs(point[0] - center[0]), abs(point[1] - center[1])) + radius <= 150
