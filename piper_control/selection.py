"""Route each request to its explicit arm, with one operator and one action at a time."""

import time

from .motion import Refused


def views_for(arm, cameras):
    return {name: cam for name, cam in cameras.items() if name in ("top", f"wrist_{arm}")}


class ControlSession:
    def __init__(self, controllers, client):
        self.controllers = controllers
        self.client = client

    @property
    def epoch(self):
        # Revisions only increase. A change on either arm invalidates a delayed click.
        return sum(c.rev for c in self.controllers.values())

    def busy(self):
        return any(
            c.owner is not None and c.owner is not self.client for c in self.controllers.values()
        )

    def running(self):
        return any(c.driver.stage not in ("ready", "locked") for c in self.controllers.values())

    def state(self):
        return dict(
            type="state",
            arms={name: c.state(self.client) for name, c in self.controllers.items()},
            epoch=self.epoch,
            stamp=time.monotonic(),
            busy=self.busy(),
            running=self.running(),
        )

    def leave(self):
        for ctrl in self.controllers.values():
            ctrl.leave(self.client)

    def dispatch(self, data, frame_ok):
        kind = data.get("type")
        if kind == "stop":
            for ctrl in self.controllers.values():
                ctrl.command(self.client, data)
            return
        if kind == "speed":
            percent = data.get("percent")
            if type(percent) is not int or not 1 <= percent <= 100:
                raise Refused("速度需为 1～100 的整数")
            if self.busy():
                raise Refused("其他窗口正在控制")
            for ctrl in self.controllers.values():
                ctrl.set_speed(percent)
            return
        arm = data.get("arm")
        if type(arm) is not str or arm not in self.controllers:
            raise Refused("请指定已启用的机械臂")
        ctrl = self.controllers[arm]
        if kind not in ("unlock", "activate", "move", "grip", "home", "heartbeat"):
            raise Refused("未知请求")
        if self.busy():
            raise Refused("其他窗口正在控制")
        # Arms act independently: the target arm is checked for its own stage
        # and revision in Controller.command, so another arm may be mid-action.
        if ctrl.mode == "live" and not frame_ok:
            if ctrl.owner is self.client:
                ctrl.lock("画面过期，已锁定")
            raise Refused("请先确认该臂的实时画面")
        ctrl.command(self.client, data)
