"""CY-lidar01 协议 6，读取启停区内的一次完整障碍扫描。"""

from binascii import crc_hqx
from math import dist
import struct
from time import monotonic


def cobs_encode(data):
    encoded = bytearray()
    for block in data.split(b"\0"):
        while len(block) >= 254:
            encoded.extend(b"\xff" + block[:254])
            block = block[254:]
        encoded.append(len(block) + 1)
        encoded.extend(block)
    return bytes(encoded)


def cobs_decode(data):
    result = bytearray()
    index = 0
    while index < len(data):
        code = data[index]
        end = index + code
        if code == 0 or end > len(data):
            raise ValueError("COBS 段长度非法")
        result.extend(data[index + 1:end])
        if code < 255 and end < len(data):
            result.append(0)
        index = end
    return bytes(result)


def encode(node, kind, sequence, payload):
    raw = struct.pack("<2sBBBHH", b"LR", 6, node, kind, sequence, len(payload)) + payload
    return cobs_encode(raw + struct.pack("<H", crc_hqx(raw, 0xFFFF))) + b"\0"


def decode(encoded):
    raw = cobs_decode(encoded)
    if len(raw) < 11:
        raise ValueError("雷达帧不足最小长度")
    magic, version, node, kind, sequence, size = struct.unpack_from("<2sBBBHH", raw)
    if (magic != b"LR" or version != 6 or size > 224 or len(raw) != size + 11
            or crc_hqx(raw[:-2], 0xFFFF) != struct.unpack_from("<H", raw, len(raw) - 2)[0]):
        raise ValueError("雷达帧校验失败")
    return node, kind, raw[9:-2]


class Radar:
    def __init__(self, port, config, start, clock=monotonic):
        self.port, self.clock, self.config = port, clock, config
        self.zone = start
        self.node = config["node"]
        self.sequence = 0
        self.buffer = bytearray()
        self.heartbeat = -1e9
        self.last_hello = -1e9

    def _send(self, kind, payload=b""):
        frame = encode(self.node, kind, self.sequence, payload)
        self.sequence = (self.sequence + 1) % 65536
        if self.port.write(frame) != len(frame):
            raise OSError("雷达命令写入不完整")

    def _events(self, id_command, deadline, guard):
        while self.clock() < deadline:
            guard()
            now = self.clock()
            if now - self.heartbeat >= .5:
                self._send(0x02)
                self.heartbeat = now
            if id_command == 0x07 and now - self.last_hello >= 2:
                self._send(0x01)
                self.last_hello = now
            self.buffer.extend(self.port.read(min(self.port.in_waiting or 1, 2048)))
            while b"\0" in self.buffer:
                stop = self.buffer.index(0)
                encoded = bytes(self.buffer[:stop])
                del self.buffer[:stop + 1]
                try:
                    node, kind, payload = decode(encoded)
                except ValueError:
                    continue
                if node != self.node:
                    continue
                if kind == 0x8A and len(payload) == 3 and id_command != 0x04:
                    code, detail = struct.unpack("<BH", payload)
                    raise RuntimeError(f"雷达错误 {code}, detail={detail}")
                if kind == 0x82 and len(payload) == 2 and payload[0] == id_command and payload[1]:
                    raise RuntimeError(f"雷达拒绝 {id_command:02X}，结果 {payload[1]}")
                yield kind, payload
            if len(self.buffer) > 256:
                self.buffer.clear()
        raise TimeoutError(f"等待雷达 {id_command:02X} 超时")

    def _query(self, command, payload, expect, deadline, guard):
        self._send(command, payload)
        received = None
        ack = False
        for kind, data in self._events(command, deadline, guard):
            if kind == 0x82 and data == bytes((command, 0)):
                ack = True
            if kind == expect:
                received = data
            if ack and received is not None:
                return received

    def _check_pose(self, data):
        major, minor, protocol, zone, x, y, heading, _, _ = struct.unpack("<BBBBhhHBH", data)
        if (major, minor, protocol) != (1, 35, 6) or zone != self.zone:
            raise RuntimeError("雷达固件、协议或选区和比赛配置不一致")
        ex, ey, eh = self.config["expected_pose"][str(self.zone)]
        angle_error = (heading / 64 - eh + 180) % 360 - 180
        if dist((x, y), (ex, ey)) > 10 or abs(angle_error) > 1:
            raise RuntimeError("雷达回读位姿与本启停区的标定值不一致")

    def _scan_results(self, deadline, guard):
        self._send(0x07)
        deadline = min(deadline, self.clock() + 8)
        last_progress = self.clock()
        ack = False
        progress = -1
        grid = None
        obstacles = None

        def require_progress():
            guard()
            if self.clock() - last_progress >= 3.5:
                raise TimeoutError("雷达扫描进度超过 3.5 秒未更新")

        for kind, data in self._events(0x07, deadline, require_progress):
            if kind == 0x82 and data == b"\x07\x00":
                ack = True
            if not ack:
                continue
            if kind == 0x83 and len(data) == 5:
                status, mode, _, frames, overflow = data
                if mode == 1 and status in (1, 2, 4):
                    if overflow or frames > 14:
                        raise RuntimeError("雷达报告结果溢出或圈数异常")
                    if frames > progress:
                        progress, last_progress = frames, self.clock()
                if status == 4 and mode in (1, 4) and not overflow and obstacles is not None and progress == 14:
                    return obstacles
            if kind == 0x8D and progress == 14 and len(data) >= 5:
                sequence, count = struct.unpack_from("<IB", data)
                if len(data) == 5 + count and all(n <= 24 or n == 255 for n in data[5:]):
                    grid = (sequence, count)
            if kind == 0x87 and progress == 14 and len(data) >= 8:
                sequence, frames, locked, overflow, count = struct.unpack_from("<IBBBB", data)
                if overflow:
                    raise RuntimeError("雷达障碍坐标结果溢出")
                if grid != (sequence, count) or frames != 14 or locked != 1 or len(data) != 8 + 8 * count:
                    raise RuntimeError("雷达坐标和障碍方格结果不匹配")
                obstacles = self._to_field(data[8:])

    def _to_field(self, data):
        a, b, tx, c, d, ty = self.config["field_transform"]
        radius = 25 + self.config["obstacle_pad_mm"]
        points = []
        for x, y, _, confidence, _ in struct.iter_unpack("<hhBBH", data):
            px, py = a * x + b * y + tx, c * x + d * y + ty
            if not 0 <= confidence <= 100 or not (0 <= px <= 2400 and 0 <= py <= 2400):
                raise RuntimeError("雷达返回的障碍置信度或转换后的场地坐标无效")
            points.append((px, py, radius))
        expected = self.config.get("expected_obstacle_count")
        if expected is not None and expected != len(points):
            raise RuntimeError("识别障碍数量与本轮核对值不一致")
        return points

    def _stop(self, guard):
        self._send(0x04)
        for kind, data in self._events(0x04, self.clock() + .4, guard):
            if kind == 0x82 and data == b"\x04\x00":
                return
            if kind == 0x83 and len(data) == 5 and data[0] == 3:
                return

    def scan(self, deadline, guard):
        self.port.reset_input_buffer()
        self.port.reset_output_buffer()
        self.buffer.clear()
        try:
            info = self._query(0x01, b"", 0x81, min(deadline, self.clock() + 1.5), guard)
            self.last_hello = self.clock()
            if len(info) != 13:
                raise RuntimeError("雷达设备信息长度错误")
            if info[10]:
                self._stop(guard)
                self.port.reset_input_buffer()
                self.buffer.clear()
            if info[3] != self.zone:
                info = self._query(0x05, bytes((self.zone,)), 0x81,
                                   min(deadline, self.clock() + 1.5), guard)
            self._check_pose(info)
            saved = self._query(0x13, b"", 0x8E, min(deadline, self.clock() + 1.5), guard)
            if len(saved) < 33 or len(saved) != 33 + saved[10] or saved[17 if self.zone == 1 else 24] != 1:
                raise RuntimeError("雷达未回读本启停区有效的保存位姿")
            return self._scan_results(deadline, guard)
        finally:
            self._stop(lambda: None)
