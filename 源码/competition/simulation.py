"""在虚拟时间中用赛用状态机跑两批流程和实际地图规划。"""

from math import dist

from .mission import Round
from .navigation import Field, Navigator, angular_error


class SimulatedHardware(Navigator):
    def __init__(self, config, task, obstacles, fault):
        super().__init__(None, None, config["navigation"], config["start_zone"], clock=self.now)
        self.task = task
        self.obstacles = obstacles
        self.fault = fault
        self.elapsed = 0.
        self.halted = False
        self.guard = None

    def now(self):
        return self.elapsed

    def _advance(self, duration, deadline, guard, moving=False):
        while duration > 0:
            delta = min(.1, duration)
            self.elapsed += delta
            duration -= delta
            guard(moving=moving)
            if self.elapsed >= deadline:
                raise TimeoutError("模拟动作超时")

    def prepare(self, deadline, guard):
        self._advance(2., deadline, guard)
        self.field = Field(self.config, self.stations, self.obstacles)
        self._plan(deadline, guard)

    def start(self, deadline, guard):
        self._advance(.45, deadline, guard, moving=True)

    def go(self, name, deadline, guard):
        now = self.stations[self.current][:2]
        yaw = self.stations[self.current][2]
        for point, target_yaw, turning in self.routes[self.current, name]:
            motion = (abs(angular_error(target_yaw, yaw)) / self.yaw_speed if turning
                      else dist(now, point) / self.speed)
            self._advance(motion + .4, deadline, guard, moving=True)
            now, yaw = point, target_yaw
        self.current = name

    def read_task(self, deadline):
        self._advance(.6, deadline, self.guard)
        return self.task

    def observe_target(self, operation, deadline):
        self._advance(.4, deadline, self.guard)
        return operation

    def transfer(self, operation, before, deadline, guard):
        if self.fault == "timeout":
            self._advance(15, deadline, guard)
        self._advance(1.8, deadline, guard, moving=True)

    def verify_transfer(self, operation, before, deadline):
        self._advance(.35, deadline, self.guard)
        return self.fault != operation["kind"]

    def halt(self):
        self.halted = True


def simulate(config, task, obstacles, fault, publish):
    hardware = SimulatedHardware(config, task, obstacles, fault)
    run = Round(hardware, hardware, hardware, publish, lambda: False, clock=hardware.now)
    hardware.guard = run.guard
    run.run()
    return run
