"""Serial CY-RPP adapter for a taught three-axis transfer on the full vendor firmware."""

from dataclasses import dataclass
from math import hypot, isfinite
from struct import pack, unpack_from
from time import monotonic, sleep


HEADER = b"\xAA\x55"
POSITION_TOLERANCE = (300, 250, 600)  # R/Z in µm, YAW in mdeg
TARGET_KEYS = (
    "raw/pick",
    *(f"process/{kind}/{slot}" for kind in ("pick", "place") for slot in (1, 2, 3)),
    *(f"storage/{level}/{slot}" for level in (0, 1) for slot in (1, 2, 3)),
)


def _numbers(value, size, label):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(type(part) not in (int, float) or not isfinite(part) for part in value)):
        raise ValueError(f"机械臂 {label} 需要 {size} 个实测数字")
    return tuple(value)


def _pose(value, label):
    r, z, yaw = _numbers(value, 3, label)
    if not -180 <= yaw <= 180 or max(abs(r), abs(z)) > 1500:
        raise ValueError(f"机械臂 {label} 超出可表示的 R/Z/YAW 范围")
    return round(r * 1000), round(z * 1000), round(yaw * 1000)


@dataclass(frozen=True)
class TaughtTarget:
    pose: tuple[int, int, int]
    plane: str
    reference: tuple[float, float]
    correction: tuple[float, float, float, float]
    max_offset: float


def validate_arm_config(config):
    if (config.get("schema") != 1 or config.get("model") != "CY-RPP"
            or config.get("calibration_verified") is not True):
        raise ValueError("需要装配 CY-RPP、核对完整固件并完成机械臂轨迹标定")
    if not isinstance(config.get("port"), str) or not config["port"].strip():
        raise ValueError("机械臂串口为空")
    safe_limits = tuple(
        tuple(round(part * 1000) for part in _numbers(config.get(axis), 2, axis))
        for axis in ("r_limits_mm", "z_limits_mm")
    )
    if any(not -1500000 <= low < high <= 1500000 for low, high in safe_limits):
        raise ValueError("机械臂 R/Z 实测安全范围无效")
    stow = _pose(config.get("stow_rzy"), "stow_rzy")
    cargo_data, target_data = config.get("cargo"), config.get("targets")
    if not isinstance(cargo_data, dict) or not isinstance(target_data, dict):
        raise ValueError("机械臂需要车载料位和场地目标的示教数据")
    cargo = {slot: _pose(cargo_data.get(str(slot)), f"cargo/{slot}") for slot in (1, 2, 3)}
    targets = {}
    for key in TARGET_KEYS:
        data = target_data.get(key)
        if not isinstance(data, dict) or not isinstance(data.get("plane"), str) or not data["plane"]:
            raise ValueError(f"机械臂目标 {key} 缺少示教和投影平面")
        point = _pose(data.get("rzy"), key)
        reference = _numbers(data.get("reference_xy_mm"), 2, f"{key} 投影参考点")
        correction = _numbers(data.get("correction"), 4, f"{key} R/YAW 修正系数")
        offset = data.get("max_offset_mm")
        if (type(offset) not in (int, float) or not isfinite(offset) or offset <= 0
                or abs(correction[0] * correction[3] - correction[1] * correction[2]) < 1e-8):
            raise ValueError(f"机械臂目标 {key} 需要实测正数偏差范围和满秩 R/YAW 修正")
        radial_margin = offset * hypot(*correction[:2]) * 1000
        yaw_margin = offset * hypot(*correction[2:])
        if (not isfinite(radial_margin) or point[0] - radial_margin < stow[0]
                or point[0] + radial_margin > safe_limits[0][1]
                or not isfinite(yaw_margin) or yaw_margin >= 90):
            raise ValueError(f"机械臂目标 {key} 的视觉修正超出已标定的运动包络")
        targets[key] = TaughtTarget(point, data["plane"], reference, correction, offset)
    for point in (stow, *cargo.values(), *(target.pose for target in targets.values())):
        if not (safe_limits[0][0] <= stow[0] <= point[0] <= safe_limits[0][1]
                and safe_limits[1][0] <= point[1] <= stow[1] <= safe_limits[1][1]):
            raise ValueError("机械臂示教点超限，或收拢点未处于最高通行平面和最小回转半径")
    if any(point[1] >= stow[1] for point in (*cargo.values(), *(target.pose for target in targets.values()))):
        raise ValueError("取放示教高度必须低于收拢通行高度")
    opening, closing, raw_recheck = _numbers(
        [config.get("open_permyriad"), config.get("close_permyriad"), config.get("raw_recheck_mm")],
        3, "夹爪开闭和原料复查阈值",
    )
    if (type(opening) is not int or type(closing) is not int or not 0 <= closing < opening <= 10000
            or not 0 < raw_recheck <= targets["raw/pick"].max_offset):
        raise ValueError("机械臂开闭设置或原料复查阈值无效")
    return stow, cargo, targets, safe_limits, opening, closing, raw_recheck


def crc16_modbus(data):
    crc = 0xFFFF
    for value in data:
        crc ^= value
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    return crc


def make_frame(sequence, command, payload=b""):
    data = bytes((1, sequence, command, len(payload))) + payload
    return HEADER + data + pack("<H", crc16_modbus(data))


def _error(expected, actual):
    yaw = (expected[2] - actual[2] + 180000) % 360000 - 180000
    return abs(expected[0] - actual[0]), abs(expected[1] - actual[1]), abs(yaw)


class Arm:
    def __init__(self, config, refresh_target=None, *, serial_port=None):
        (self.stow, self.cargo, self.targets, self.limits, self.opening, self.closing,
         self.raw_recheck) = validate_arm_config(config)
        self.device = config["port"]
        self.refresh_target = refresh_target
        self.port = serial_port
        self.sequence = 0
        self.buffer = bytearray()
        self.position = None
        self.started = False

    @staticmethod
    def _check(deadline, guard):
        guard()
        if monotonic() >= deadline:
            raise TimeoutError("机械臂动作超时")

    def _send(self, command, payload, deadline, guard):
        self._check(deadline, guard)
        self.sequence = (self.sequence + 1) % 256
        frame = make_frame(self.sequence, command, payload)
        if self.port.write(frame) != len(frame):
            raise RuntimeError(f"机械臂命令 {command:02X} 写入不完整，结果未知")
        return self.sequence

    def _receive(self, sequence, command, deadline, guard):
        while True:
            self._check(deadline, guard)
            while len(self.buffer) >= 8:
                start = self.buffer.find(HEADER)
                if start < 0:
                    del self.buffer[:-1]
                    break
                del self.buffer[:start]
                if len(self.buffer) < 8:
                    break
                version, seq, code, size = self.buffer[2:6]
                if version != 1 or size > 243:
                    del self.buffer[0]
                    continue
                length = size + 8
                if len(self.buffer) < length:
                    break
                body = self.buffer[2:length - 2]
                if crc16_modbus(body) != unpack_from("<H", self.buffer, length - 2)[0]:
                    del self.buffer[0]
                    continue
                del self.buffer[:length]
                if seq == sequence and code == command:
                    self._check(deadline, guard)
                    return body[4:]
            self.buffer.extend(self.port.read(min(self.port.in_waiting or 1, 512)))

    def _request(self, command, payload, size, deadline, guard):
        sequence = self._send(command, payload, deadline, guard)
        result = self._receive(sequence, command | 0x80, deadline, guard)
        if not result or result[0] or len(result) != size:
            reason = str(result[0]) if result else "空应答"
            raise RuntimeError(f"机械臂命令 {command:02X} 失败，状态 {reason}，长度 {len(result)}")
        return sequence, result

    def _status(self, deadline, guard):
        return self._request(0x05, b"", 10, min(deadline, monotonic() + .4), guard)[1]

    def _read_position(self, deadline, guard):
        _, result = self._request(0x2B, b"", 14, min(deadline, monotonic() + .4), guard)
        if result[1] != 7:
            raise RuntimeError("机械臂未返回完整三轴位置")
        point = unpack_from("<iii", result, 2)
        if not -180000 <= point[2] <= 180000:
            raise RuntimeError("机械臂回转轴反馈异常")
        return point

    def _require_stow(self, deadline, guard):
        status = self._status(deadline, guard)
        if status[1] != 7 or status[2] != 7 or status[3] != 2 or status[4] or status[7]:
            raise RuntimeError("机械臂须在调试时完成三轴归零并收拢，且处于空闲无故障状态")
        self.position = self._read_position(deadline, guard)
        if any(err > tol for err, tol in zip(_error(self.stow, self.position), POSITION_TOLERANCE)):
            raise RuntimeError("机械臂未在已标定收拢位置")

    def preflight(self):
        if self.refresh_target is None:
            raise ValueError("原料转盘取件需要接入新鲜的实拍复查")
        if self.port is None:
            import serial

            self.port = serial.Serial(self.device, 115200, timeout=.01, write_timeout=.05, exclusive=True)
            self.port.reset_input_buffer()
        deadline = monotonic() + 1
        _, data = self._request(0x12, b"\x01", 18, deadline, lambda: None)
        if data[1] != 1:
            raise RuntimeError("机械臂没有返回当前机械限位配置")
        r_home, r_travel, z_home, z_travel = unpack_from("<iiii", data, 2)
        for (low, high), home, travel in zip(self.limits, (r_home, z_home), (r_travel, z_travel)):
            if not home - travel <= low < high <= home:
                raise RuntimeError("示教运动包络超出机械臂当前固件软限位")
        self._require_stow(deadline, lambda: None)

    def start(self, deadline, guard):
        if self.position is None or self.started:
            raise RuntimeError("机械臂需要先通过静态启动检查，每轮只允许发车一次")
        self._require_stow(deadline, guard)
        self.started = True

    def _move_axis(self, axis, target, deadline, guard):
        self._check(deadline, guard)
        expected = list(self.position)
        expected[axis] = target
        difference = _error(expected, self.position)[axis]
        if difference <= POSITION_TOLERANCE[axis]:
            return
        sequence, _ = self._request(0x02, pack("<Bi", axis, target), 1,
                                    min(deadline, monotonic() + .4), guard)
        result = self._receive(sequence, 0x90, deadline, guard)
        if result != b"\x02\x02\x00\x00":
            raise RuntimeError(f"机械臂点位任务失败，轴 {axis}，事件 {result.hex(' ')}")
        position = self._read_position(deadline, guard)
        if any(err > tol for err, tol in zip(_error(expected, position), POSITION_TOLERANCE)):
            raise RuntimeError(f"机械臂点位完成事件与三轴实测位置不一致，轴 {axis}")
        progress = _error(self.position, position)[axis]
        self.position = position
        guard(moving=progress > POSITION_TOLERANCE[axis] // 2)

    def _claw(self, opening, deadline, guard):
        _, data = self._request(0x0E, pack("<H", opening), 5, min(deadline, monotonic() + 7), guard)
        if unpack_from("<H", data, 1)[0] != opening:
            raise RuntimeError("夹爪开度结果与动作请求不符")

    def _field_pose(self, target, before, color):
        if (before.color != color or before.plane != target.plane
                or not 0 <= monotonic() - before.timestamp <= .5
                or not all(isfinite(part) for part in (before.x_mm, before.y_mm))):
            raise RuntimeError("机械臂目标物料、平面或观测时间与示教不匹配")
        dx, dy = before.x_mm - target.reference[0], before.y_mm - target.reference[1]
        if hypot(dx, dy) > target.max_offset:
            raise RuntimeError("物料位置超出机械臂已实测的视觉补偿区")
        rr, ry, yr, yy = target.correction
        r, z, yaw = target.pose
        r += round((rr * dx + ry * dy) * 1000)
        yaw = (yaw + round((yr * dx + yy * dy) * 1000) + 180000) % 360000 - 180000
        if not self.stow[0] <= r <= self.limits[0][1]:
            raise RuntimeError("补偿后的伸缩位置超出机械臂安全范围")
        return r, z, yaw

    def _clearance(self, point, deadline, guard):
        self._move_axis(1, self.stow[1], deadline, guard)
        self._move_axis(0, self.stow[0], deadline, guard)
        self._move_axis(2, point[2], deadline, guard)
        self._move_axis(0, point[0], deadline, guard)

    def transfer(self, operation, before, deadline, guard):
        if not self.started:
            raise RuntimeError("机械臂未进入本轮比赛状态")
        kind, station, color, cargo = (operation[key] for key in ("kind", "station", "color", "cargo"))
        slot = operation.get("slot")
        if before.slot != slot or (kind == "place" and not operation["level"] and not before.ring_confirmed):
            raise RuntimeError("机械臂取放位置缺少匹配的赛场视觉证据")
        if station == "storage":
            target_key = f"storage/{operation['level']}/{slot}"
        else:
            target_key = f"process/{kind}/{slot}" if station == "process" else "raw/pick"
        target = self.targets[target_key]
        field = self._field_pose(target, before, color)
        source, destination = (field, self.cargo[cargo]) if kind == "pick" else (self.cargo[cargo], field)

        self._require_stow(deadline, guard)
        self._claw(self.opening, deadline, guard)
        self._clearance(source, deadline, guard)
        if station == "raw":
            current = self.refresh_target(operation, deadline)
            offset = hypot(current.x_mm - before.x_mm, current.y_mm - before.y_mm)
            refreshed = self._field_pose(target, current, color)
            r_error, _, yaw_error = _error(refreshed, self.position)
            if (current.frame_id <= before.frame_id or offset > self.raw_recheck
                    or r_error > POSITION_TOLERANCE[0] or yaw_error > POSITION_TOLERANCE[2]):
                raise RuntimeError("转盘目标已移动，拒绝下探抓取")
        self._move_axis(1, source[1], deadline, guard)
        self._claw(self.closing, deadline, guard)
        self._clearance(destination, deadline, guard)
        self._move_axis(1, destination[1], deadline, guard)
        self._claw(self.opening, deadline, guard)
        self._clearance(self.stow, deadline, guard)
        self._require_stow(deadline, guard)

    def halt(self):
        if self.port is None:
            return
        self.started = False
        self.buffer.clear()
        self.port.reset_input_buffer()
        deadline = monotonic() + 2.5
        self._request(0x04, b"", 1, min(deadline, monotonic() + .4), lambda: None)
        while monotonic() < deadline:
            if not self._status(deadline, lambda: None)[1] & 0x78:
                return
            sleep(.04)
        raise TimeoutError("机械臂 STOP 尚未确认三轴退出任务，按下物理急停")

    def close(self):
        if self.port is not None:
            self.port.close()
            self.port = None
