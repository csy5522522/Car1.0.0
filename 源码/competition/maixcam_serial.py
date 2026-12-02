"""MaixCAM vision requests and responses over a dedicated UART."""

from collections import OrderedDict
from dataclasses import asdict
import json
import math
import re
import time
import uuid
import zlib

from vision_robot.task import TaskCode

from .perception import Target


BAUDRATE = 115200
PREFIX = b"MV1 "
MAX_LINE = 1024
MAX_WAIT_MS = 30_000
BASELINE_LIFETIME = 20
REQUEST_ID = re.compile(r"[0-9a-f]{32}")


def encode(message):
    payload = json.dumps(message, separators=(",", ":"), ensure_ascii=False,
                         allow_nan=False).encode("utf-8")
    line = PREFIX + f"{zlib.crc32(payload):08x} ".encode("ascii") + payload
    if len(line) > MAX_LINE:
        raise ValueError("MaixCAM 串口消息过长")
    return b"\n" + line + b"\n"


class LineReader:
    def __init__(self):
        self.buffer = bytearray()
        self.overflow = False

    def feed(self, data):
        for character in data:
            if character != 10:
                if len(self.buffer) < MAX_LINE and not self.overflow:
                    self.buffer.append(character)
                else:
                    self.overflow = True
                continue
            line = bytes(self.buffer).rstrip(b"\r") if not self.overflow else b""
            self.buffer.clear()
            self.overflow = False
            if not line.startswith(PREFIX) or line[12:13] != b" ":
                continue
            payload = line[13:]
            if line[4:12] != f"{zlib.crc32(payload):08x}".encode("ascii"):
                continue
            try:
                message = json.loads(payload)
            except (ValueError, RecursionError):
                continue
            if isinstance(message, dict):
                yield message


def write_message(stream, message):
    packet = encode(message)
    if stream.write(packet) != len(packet):
        raise OSError("MaixCAM 串口消息发送不完整")


def operation_fields(operation):
    if not isinstance(operation, dict):
        raise ValueError("缺少取放操作")
    kind, station = operation.get("kind"), operation.get("station")
    color, cargo = operation.get("color"), operation.get("cargo")
    slot, level = operation.get("slot"), operation.get("level", 0)
    if (type(color) is not int or color not in range(1, 7)
            or type(cargo) is not int or cargo not in (1, 2, 3)
            or type(level) is not int or level not in (0, 1)):
        raise ValueError("无效颜色、车载槽或码垛层")
    if station == "raw":
        valid = kind == "pick" and slot is None and level == 0
    else:
        valid = (type(slot) is int and slot in (1, 2, 3)
                 and ((station == "process" and kind in ("pick", "place") and level == 0)
                      or (station == "storage" and kind == "place")))
    if not valid:
        raise ValueError("无效工位或取放操作")
    return {"kind": kind, "station": station, "color": color, "cargo": cargo,
            "slot": slot, "level": level}


class VisionRequests:
    """Execute the same evidence checks on board, keeping before-images in the camera's clock domain."""

    def __init__(self, vision, *, preflight=None, clock=time.monotonic):
        self.vision = vision
        self.preflight = preflight or vision.preflight
        self.clock = clock
        self.ready = False
        self.baselines = OrderedDict()

    def handle(self, message):
        request_id = message.get("id")
        if not isinstance(request_id, str) or not REQUEST_ID.fullmatch(request_id):
            return None
        started = self.clock()
        try:
            budget = message.get("ms")
            if type(budget) is not int or not 1 <= budget <= MAX_WAIT_MS:
                raise ValueError("无效视觉请求时限")
            value = self._execute(message, started + budget / 1000)
            response = {"ok": True, "value": value}
        except TimeoutError as error:
            response = {"ok": False, "code": "timeout", "error": str(error)[:200]}
        except (KeyError, OSError, RuntimeError, TypeError, ValueError) as error:
            response = {"ok": False, "code": "error", "error": str(error)[:200]}
        response.update(id=request_id, elapsed_ms=max(0, int((self.clock() - started) * 1000)))
        return response

    def _execute(self, message, deadline):
        command = message.get("cmd")
        if command == "preflight":
            self.ready = False
            self.baselines.clear()
            self.preflight()
            self.ready = True
            return True
        if command == "capture":
            self.vision.check_capture(deadline)
            return True
        if command == "read_task":
            return self.vision.read_task(deadline)
        if command not in ("observe", "verify"):
            raise ValueError("未知 MaixCAM 视觉请求")
        if not self.ready:
            raise ValueError("请先通过 MaixCAM 视觉标定检查")
        operation = operation_fields(message.get("op"))
        if command == "observe":
            target = self.vision.observe_target(operation, deadline)
            age = self.clock() - target.timestamp
            if not 0 <= age <= .4:
                raise TimeoutError("MaixCAM 目标帧已过期")
            request_id = message["id"]
            self.baselines[request_id] = (operation, target)
            self.baselines.move_to_end(request_id)
            if len(self.baselines) > 8:
                self.baselines.popitem(last=False)
            value = asdict(target)
            del value["observation_id"], value["timestamp"]
            value["age_ms"] = math.ceil(age * 1000)
            return value
        token = message.get("target")
        baseline = self.baselines.get(token) if isinstance(token, str) else None
        if not baseline or baseline[0] != operation:
            raise ValueError("抓放校验与动作前的观测不匹配")
        before = baseline[1]
        if self.clock() - before.timestamp > BASELINE_LIFETIME:
            del self.baselines[token]
            raise ValueError("动作前观测已过期")
        del self.baselines[token]
        return self.vision.verify_transfer(operation, before, deadline)


class SerialVision:
    """Competition perception interface backed by the MaixCAM UART."""

    def __init__(self, stream, *, clock=time.monotonic, sleep=time.sleep):
        self.stream = stream
        self.reader = LineReader()
        self.clock = clock
        self.sleep = sleep
        self.guard = lambda: None

    def _request(self, command, deadline, **fields):
        self.guard()
        sent_at = self.clock()
        budget = min(MAX_WAIT_MS, int((deadline - sent_at - .12) * 1000))
        if budget <= 0:
            raise TimeoutError(f"MaixCAM {command} 请求已超时")
        request_id = uuid.uuid4().hex
        write_message(self.stream, {"id": request_id, "cmd": command, "ms": budget, **fields})
        while self.clock() < deadline:
            self.guard()
            chunk = self.stream.read(min(int(self.stream.in_waiting), MAX_LINE + 2))
            for response in self.reader.feed(chunk):
                received_at = self.clock()
                if response.get("id") != request_id or received_at >= deadline:
                    continue
                self.guard()
                if response.get("ok") is not True:
                    message = f"MaixCAM {command}: {response.get('error', '无效回包')}"
                    if response.get("code") == "timeout":
                        raise TimeoutError(message)
                    raise ValueError(message)
                elapsed_ms = response.get("elapsed_ms")
                if type(elapsed_ms) is not int or elapsed_ms < 0:
                    raise ValueError("MaixCAM 回包缺少处理时长")
                transport = max(0., received_at - sent_at - elapsed_ms / 1000)
                return request_id, response.get("value"), received_at, transport
            self.sleep(max(0., min(.01, deadline - self.clock())))
        raise TimeoutError(f"MaixCAM {command} 串口应答超时")

    def preflight(self):
        if self._request("preflight", self.clock() + 5)[1] is not True:
            raise ValueError("MaixCAM 视觉标定未就绪")

    def check_capture(self, deadline):
        if self._request("capture", deadline)[1] is not True:
            raise ValueError("MaixCAM 未取得可分析画面")

    def read_task(self, deadline):
        value = self._request("read_task", deadline)[1]
        if not isinstance(value, str):
            raise ValueError("MaixCAM 未返回任务码")
        return TaskCode.parse(value).raw

    def observe_target(self, operation, deadline):
        op = operation_fields(operation)
        identifier, result, received, transport = self._request("observe", deadline, op=op)
        if not isinstance(result, dict):
            raise ValueError("MaixCAM 未返回目标坐标")
        age_ms = result.pop("age_ms", None)
        if type(age_ms) is not int or not 0 <= age_ms <= 400 or age_ms / 1000 + transport > .4:
            raise TimeoutError("MaixCAM 目标帧到达主控时已过期")
        target = Target(**result, timestamp=received - age_ms / 1000 - transport,
                        observation_id=identifier)
        if (type(target.frame_id) is not int or target.frame_id < 1 or target.color != op["color"]
                or target.slot != op["slot"] or not isinstance(target.plane, str) or not target.plane
                or target.ring_confirmed is not (op["kind"] == "place" and op["level"] == 0)
                or not all(type(v) in (int, float) and math.isfinite(v) for v in (target.x_mm, target.y_mm))):
            raise ValueError("MaixCAM 目标坐标与请求不匹配")
        return target

    def verify_transfer(self, operation, before, deadline):
        if not before.observation_id:
            raise ValueError("缺少 MaixCAM 动作前观测编号")
        _, value, _, _ = self._request("verify", deadline, op=operation_fields(operation),
                                       target=before.observation_id)
        if type(value) is not bool:
            raise ValueError("MaixCAM 回包缺少抓放确认")
        return value
