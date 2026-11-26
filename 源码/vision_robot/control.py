"""供后续硬件适配使用的纯计算闭环。此模块本身不发送任何命令。

视觉点先转换为车体系；标定、观测时效或回执缺失都会产生STOP意图。
实际夹爪/底盘适配尚未配置，不能把本模块或软件模拟当作实机验证。
"""
from dataclasses import dataclass
from typing import Protocol
import math


@dataclass(frozen=True)
class Observation:
    frame_id: int
    received_at: float
    error_forward_mm: float
    error_left_mm: float
    color_matches: bool
    plane_validated: bool
    handeye_validated: bool


@dataclass(frozen=True)
class Intent:
    state: str
    forward_mm_s: float = 0.
    left_mm_s: float = 0.
    lease_ms: int = 100
    reason: str = ""


class Alignment:
    def __init__(self, tolerance_mm=1., max_speed_mm_s=25., max_age=.25, stable_frames=4):
        if min(tolerance_mm, max_speed_mm_s, max_age, stable_frames) <= 0:
            raise ValueError("闭环限制必须为正")
        self.tolerance = tolerance_mm
        self.max_speed = max_speed_mm_s
        self.max_age = max_age
        self.required = stable_frames
        self.last_id = None
        self.stable = 0

    def update(self, observation, now):
        if observation is None:
            self.stable = 0
            return Intent("STOP", reason="目标不可见")
        values = [observation.received_at, observation.error_forward_mm, observation.error_left_mm, now]
        if not all(math.isfinite(v) for v in values):
            self.stable = 0
            return Intent("STOP", reason="观测含无效数")
        if not 0 <= now - observation.received_at <= self.max_age:
            self.stable = 0
            return Intent("STOP", reason="观测过期或时间戳在未来")
        if not observation.plane_validated or not observation.handeye_validated:
            self.stable = 0
            return Intent("STOP", reason="平面或车体/夹爪标定未通过")
        if not observation.color_matches:
            self.stable = 0
            return Intent("STOP", reason="颜色与任务不匹配")
        if self.last_id is not None and observation.frame_id <= self.last_id:
            return Intent("STOP", reason="必须使用新的观测帧")
        self.last_id = observation.frame_id
        ex, ey = observation.error_forward_mm, observation.error_left_mm
        if math.hypot(ex, ey) <= self.tolerance:
            self.stable += 1
            return Intent("ALIGNED" if self.stable >= self.required else "SETTLING")
        self.stable = 0
        # Body-frame target error: move the robot toward the target, bounded in magnitude.
        vx, vy = 1.2*ex, 1.2*ey
        factor = min(1., self.max_speed/max(1e-9, math.hypot(vx, vy)))
        return Intent("MOVE", vx*factor, vy*factor)


@dataclass(frozen=True)
class ActionFeedback:
    action_id: str
    received_at: float
    complete: bool
    success: bool
    physically_verified: bool
    contact: bool = False


class RobotPort(Protocol):
    """适配器的确认必须来自设备与实物反馈，不允许由固定sleep伪造成功。"""
    def navigate(self, station: str, observation_heading: str, action_id: str): ...
    def velocity(self, forward_mm_s: float, left_mm_s: float, lease_ms: int): ...
    def stop(self): ...
    def pick(self, color: int, cargo_slot: int, action_id: str): ...
    def place(self, station: str, slot: int, level: int, action_id: str): ...
    def poll(self) -> ActionFeedback: ...


class ActionVerifier:
    def __init__(self, action_id, started_at, timeout=5.):
        self.action_id, self.started_at, self.timeout = action_id, started_at, timeout
        self.terminal = None

    def update(self, feedback, now):
        if self.terminal:
            return self.terminal
        if now < self.started_at or now-self.started_at > self.timeout:
            self.terminal = "FAULT_TIMEOUT"
        elif feedback and feedback.action_id == self.action_id:
            if not self.started_at <= feedback.received_at <= now:
                return "WAIT"
            if now-feedback.received_at > .5:
                return "WAIT"
            if feedback.complete:
                self.terminal = ("CONFIRMED" if feedback.success and feedback.physically_verified
                                 else "FAULT_UNVERIFIED")
        return self.terminal or "WAIT"
