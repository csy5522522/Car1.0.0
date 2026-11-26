"""任务语义与闭环模拟。此模块不打开串口、不驱动物理执行机构。"""
from dataclasses import dataclass, asdict
from collections import deque
import re
import threading
import time


@dataclass(frozen=True)
class TaskCode:
    raw: str
    first_colors: tuple
    first_slots: tuple
    second_colors: tuple
    second_process_slots: tuple

    @classmethod
    def parse(cls, text):
        text = text.strip()
        if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", text):
            raise ValueError("任务码格式应为156+123+516+231，共四组三位数")
        a, b, c, d = [tuple(map(int, group)) for group in text.split("+")]
        if len(set(a)) != 3 or len(set(c)) != 3:
            raise ValueError("每批必须是三种不同颜色")
        if set(a) != set(c):
            raise ValueError("两批颜色集合应一致，才能按同色码垛")
        if sorted(b) != [1, 2, 3] or sorted(d) != [1, 2, 3]:
            raise ValueError("放置位置必须分别为1、2、3的排列")
        return cls(text, a, b, c, d)

    def operations(self):
        result = [{"kind": "navigate", "station": "qr", "batch": 0}]
        storage_map = dict(zip(self.first_colors, self.first_slots))
        for batch, colors, slots in [(1, self.first_colors, self.first_slots),
                                      (2, self.second_colors, self.second_process_slots)]:
            result.append({"kind": "navigate", "station": "raw", "batch": batch})
            for i, color in enumerate(colors):
                result.append({"kind": "pick", "station": "raw", "color": color,
                               "cargo": i + 1, "batch": batch, "level": 0})
            result.append({"kind": "navigate", "station": "process", "batch": batch})
            for i, (color, slot) in enumerate(zip(colors, slots)):
                result.append({"kind": "place", "station": "process", "color": color,
                               "slot": slot, "cargo": i + 1, "batch": batch, "level": 0})
            for i, (color, slot) in enumerate(zip(colors, slots)):
                result.append({"kind": "pick", "station": "process", "color": color,
                               "slot": slot, "cargo": i + 1, "batch": batch, "level": 0})
            result.append({"kind": "navigate", "station": "storage", "batch": batch})
            for i, color in enumerate(colors):
                result.append({"kind": "place", "station": "storage", "color": color,
                               "slot": storage_map[color], "cargo": i + 1,
                               "batch": batch, "level": batch - 1})
        result.append({"kind": "navigate", "station": "start", "batch": 2})
        faces = {"qr": "east", "raw": "north", "process": "south",
                 "storage": "west", "start": "configured_start_heading"}
        for op in result:
            if op["kind"] == "navigate":
                op["observation_heading"] = faces[op["station"]]
                op["navigation"] = "nominal_simulation_only"
        return result


class TaskLatch:
    def __init__(self):
        self.candidate = ""
        self.count = 0
        self.last = 0
        self.confirmed = None

    def feed(self, raw, now):
        try:
            task = TaskCode.parse(raw)
        except ValueError:
            self.candidate, self.count = "", 0
            return None
        if raw == self.candidate and 0 <= now - self.last <= 1:
            self.count += 1
        else:
            self.candidate, self.count = raw, 1
        self.last = now
        if self.count >= 2:
            self.confirmed = task
            return task
        return None


class Simulation:
    """反馈驱动模拟器，只有验证动作成功后才更新载荷与计数。"""
    def __init__(self):
        self.lock = threading.RLock()
        self.state = "idle"
        self.operations = []
        self.index = 0
        self.phase = ""
        self.phase_at = 0.0
        self.started_at = 0.0
        self.last_tick = None
        self.elapsed = 0.0
        self.stable = 0
        self.error_mm = 12.0
        self.fault = None
        self.message = "未启动；任务执行仅为模拟，不连接物理硬件"
        self.events = deque(maxlen=160)
        self.cargo = {}
        self.process = {}
        self.storage = {}
        self.picks = 0
        self.places = 0
        self.task = None

    def log(self, message):
        self.events.append({"at": round(self.elapsed, 2), "message": message})

    def start(self, raw):
        task = TaskCode.parse(raw)
        with self.lock:
            if self.state == "running":
                raise ValueError("模拟正在运行，请先停止")
            self.task, self.operations = task, task.operations()
            self.index, self.phase, self.stable = 0, "", 0
            self.elapsed, self.last_tick, self.error_mm = 0., None, 12.
            self.cargo, self.process, self.storage = {}, {}, {}
            self.picks = self.places = 0
            self.fault = None
            self.events.clear()
            self.state, self.message = "running", "模拟启动；不会向底盘或机械臂发送命令"
            self.log(self.message)

    def stop(self, reason="用户停止模拟"):
        with self.lock:
            self.state, self.message, self.phase = "stopped", reason, "STOP"
            self.log(reason + "；重新开始需明确启动新一轮")

    def inject(self, fault):
        if fault not in {"lost_target", "wrong_color", "grip_failure", "place_failure", "timeout"}:
            raise ValueError("未知故障类型")
        with self.lock:
            self.fault = fault
            self.log("已注入模拟故障：" + fault)

    def fail(self, reason):
        self.state, self.phase, self.message = "fault", "STOP", reason
        self.log("模拟停止：" + reason)

    def _commit(self, op):
        key = op.get("cargo")
        color = op.get("color")
        if op["kind"] == "pick":
            if key in self.cargo:
                raise ValueError("车载料位已占用")
            if op["station"] == "process":
                if self.process.get(op["slot"]) != color:
                    raise ValueError("粗加工取件颜色或位置不一致")
                del self.process[op["slot"]]
            self.cargo[key] = color
            self.picks += 1
        elif op["kind"] == "place":
            if self.cargo.get(key) != color:
                raise ValueError("车载料位与任务颜色不一致")
            if op["station"] == "process":
                if op["slot"] in self.process:
                    raise ValueError("粗加工槽位已占用")
                self.process[op["slot"]] = color
            else:
                layers = self.storage.get(op["slot"], [])
                if op["level"] == 0:
                    if layers:
                        raise ValueError("暂存平面位置已占用")
                    self.storage[op["slot"]] = [color]
                else:
                    if layers != [color]:
                        raise ValueError("码垛底层颜色不匹配")
                    layers.append(color)
            del self.cargo[key]
            self.places += 1

    def tick(self, now, speed=1.0):
        with self.lock:
            if self.state != "running":
                return
            if self.last_tick is None:
                self.last_tick = now
            dt = now - self.last_tick
            self.last_tick = now
            if dt < 0 or dt > 2:
                self.fail("调度时钟中断或跳变")
                return
            self.elapsed += dt * speed
            if self.elapsed > 180:
                self.fail("超过180秒模拟赛程预算")
                return
            if self.index >= len(self.operations):
                self.state, self.phase, self.message = "complete", "DONE", "模拟两批任务完成，已回启停区"
                self.log(self.message)
                return
            op = self.operations[self.index]
            if not self.phase:
                self.phase = "NAVIGATE" if op["kind"] == "navigate" else "OBSERVE"
                self.phase_at = self.elapsed
                self.error_mm, self.stable = 12., 0
                self.log("开始：" + str(op))
            age = self.elapsed - self.phase_at
            if self.fault == "timeout" or age > 5:
                self.fail("当前动作反馈超时")
                return
            if op["kind"] == "navigate":
                if age >= .45:
                    self.index += 1
                    self.phase = ""
                return
            if self.phase in {"OBSERVE", "ALIGN"}:
                if self.fault in {"lost_target", "wrong_color"}:
                    fault, self.fault = self.fault, None
                    self.fail("目标丢失，停止微调" if fault == "lost_target" else "目标颜色与任务不一致")
                    return
                self.phase = "ALIGN"
                self.error_mm = max(0., self.error_mm - dt * speed * 24)
                self.stable = self.stable + 1 if self.error_mm <= .7 else 0
                if self.stable >= 3:
                    self.phase, self.phase_at = "ACTUATE", self.elapsed
                    self.log("模拟误差收敛并连续确认，执行一次" + op["kind"])
            elif self.phase == "ACTUATE" and age >= .25:
                self.phase, self.phase_at = "VERIFY", self.elapsed
            elif self.phase == "VERIFY" and age >= .2:
                if self.fault == "grip_failure" and op["kind"] == "pick":
                    self.fault = None
                    self.fail("未确认抓取成功，载荷与计数保持不变")
                    return
                if self.fault == "place_failure" and op["kind"] == "place":
                    self.fault = None
                    self.fail("未确认放置成功；不尝试推动或二次挪正物料")
                    return
                try:
                    self._commit(op)
                except ValueError as error:
                    self.fail(str(error))
                    return
                self.log("模拟反馈确认成功，才更新载荷与完成计数")
                self.index += 1
                self.phase = ""

    def snapshot(self):
        with self.lock:
            return {"mode": "SIMULATION_ONLY", "state": self.state, "phase": self.phase,
                    "message": self.message, "task": asdict(self.task) if self.task else None,
                    "index": self.index, "total": len(self.operations),
                    "current": self.operations[self.index] if self.index < len(self.operations) else None,
                    "elapsed": round(self.elapsed, 2), "error_mm": round(self.error_mm, 2),
                    "picks": self.picks, "places": self.places,
                    "cargo": dict(self.cargo), "process": dict(self.process),
                    "storage": {k: list(v) for k, v in self.storage.items()},
                    "events": list(self.events)}
