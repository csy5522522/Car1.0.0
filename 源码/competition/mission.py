"""比赛时序、取放状态和显示数据，独立于任何硬件协议。"""

from dataclasses import asdict, dataclass
from time import monotonic

from vision_robot.task import TaskCode


ROUND_BUDGET = 177.0  # Reserve 3 s for the delay after the referee's start signal and for stopping.


@dataclass
class RunStatus:
    phase: str = "待机"
    task: str = ""
    picks: int = 0
    places: int = 0
    elapsed: float = 0
    detail: str = "等待车载启动键"


class Round:
    def __init__(self, navigation, arm, perception, publish, cancelled, clock=monotonic):
        self.navigation = navigation
        self.arm = arm
        self.perception = perception
        self.publish = publish
        self.cancelled = cancelled
        self.clock = clock
        self.status = RunStatus()
        self.started = None
        self.last_motion = None
        self.waiting_for_turntable = False
        self.cargo = {}
        self.process = {}
        self.storage = {}

    def show(self, phase, detail):
        self.status.phase = phase
        self.status.detail = detail
        if self.started is not None:
            self.status.elapsed = round(self.clock() - self.started, 2)
        self.publish(asdict(self.status))

    def guard(self, moving=False):
        if self.cancelled():
            raise RuntimeError("急停或程序停止信号")
        if self.started is None:
            return
        now = self.clock()
        if now - self.started >= ROUND_BUDGET:
            raise TimeoutError("车载运行预算用完，预留裁判计时与停车余量")
        idle_limit = 22.5 if self.waiting_for_turntable else 14.5
        if now - self.last_motion >= idle_limit:
            raise TimeoutError("停滞接近赛规定时")
        if moving:
            self.last_motion = now
            self.waiting_for_turntable = False

    def deadline(self, seconds):
        return min(self.clock() + seconds, self.started + ROUND_BUDGET)

    def _check_material(self, operation):
        kind, station, color = (operation[key] for key in ("kind", "station", "color"))
        cargo, slot = operation["cargo"], operation.get("slot")
        if kind == "pick":
            if cargo in self.cargo or (station == "process" and self.process.get(slot) != color):
                raise RuntimeError("取料顺序、粗加工位置或空车载位状态异常")
            return
        if self.cargo.get(cargo) != color:
            raise RuntimeError("放料颜色与已验证车载物料不符")
        if station == "process" and slot in self.process:
            raise RuntimeError("粗加工位置仍有物料")
        if station == "storage":
            required = [color] if operation["level"] else []
            if self.storage.get(slot, []) != required:
                raise RuntimeError("暂存位置已占用，或没有已验证的同色底件")

    def _record_material(self, operation):
        kind, station, color = (operation[key] for key in ("kind", "station", "color"))
        cargo, slot = operation["cargo"], operation.get("slot")
        if kind == "pick":
            if station == "process":
                del self.process[slot]
            self.cargo[cargo] = color
            self.status.picks += 1
        else:
            del self.cargo[cargo]
            if station == "process":
                self.process[slot] = color
            else:
                self.storage.setdefault(slot, []).append(color)
            self.status.places += 1

    def run(self):
        if self.started is not None:
            raise RuntimeError("此轮已使用启动机会")
        self.started = self.last_motion = self.clock()
        try:
            self.guard()
            self.show("场地检测", "扫描本轮障碍并核对路线")
            self.navigation.prepare(self.deadline(12), self.guard)
            self.arm.start(self.deadline(5), self.guard)
            self.show("读取任务码", "驶向二维码板")
            self.navigation.go("qr", self.deadline(24), self.guard)
            task = TaskCode.parse(self.perception.read_task(self.deadline(4)))
            self.status.task = task.raw
            self.show("任务码已确认", "开始第一批搬运")

            for operation in task.operations()[1:]:
                self.guard()
                kind, station, batch = (operation[k] for k in ("kind", "station", "batch"))
                if kind == "navigate":
                    self.show("移动", f"第 {batch} 批 · {station}")
                    self.navigation.go(station, self.deadline(24), self.guard)
                    continue
                self._check_material(operation)
                self.show("抓取" if kind == "pick" else "放置",
                          f"第 {batch} 批 · {station} · 颜色 {operation['color']} · "
                          f"位置 {operation.get('slot', operation['cargo'])}")
                self.waiting_for_turntable = kind == "pick" and station == "raw"
                before = self.perception.observe_target(
                    operation, self.deadline(19 if self.waiting_for_turntable else 5))
                self.arm.transfer(operation, before, self.deadline(9), self.guard)
                if not self.perception.verify_transfer(operation, before, self.deadline(3)):
                    raise RuntimeError("缺少源位与目的位的抓放确认，保留已确认计数")
                self.guard()
                self._record_material(operation)
                self.waiting_for_turntable = False
                self.show(self.status.phase, "已确认本次动作")

            if (self.cargo or self.process or self.status.picks != 12 or self.status.places != 12
                    or sorted(map(len, self.storage.values())) != [2, 2, 2]):
                raise RuntimeError("回停后的物料账与完整流程不一致")
            self.navigation.halt()
            self.show("完成", "已返回本轮出发区")
        except BaseException as error:
            problems = []
            for device in (self.navigation, self.arm):
                try:
                    device.halt()
                except Exception as stop_error:
                    problems.append(str(stop_error))
            detail = str(error) or type(error).__name__
            if problems:
                detail += "。停车回执异常，确认物理急停。" + " / ".join(problems)
            self.show("中止", detail)
            raise
