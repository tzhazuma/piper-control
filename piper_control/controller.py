"""One command in flight. No queue, retries or automatic live takeover."""

import logging
from dataclasses import replace
import time

from .motion import ManualHold, Pose, Refused, plan


class Simulator:
    def __init__(self, limits):
        self.tool = 145
        self.pose = self.anchor = self.home_pose = Pose(
            250, 0, 220, 0, 60, 0, min(40, limits.grip_max_mm)
        )
        self.stage, self.goal = "ready", None

    def arm(self):
        self.stage = "ready"

    def at_home(self):
        return all(
            abs(a - b) <= 0.5 for a, b in zip(self.pose.vector()[:6], self.home_pose.vector()[:6])
        )

    def move(self, target, gripper, before):
        self.start, self.goal, self.started = before, target, time.monotonic()
        self.stage = "moving"

    def home(self, before):
        if self.at_home():
            raise Refused("机械臂已在原位")
        target = replace(self.home_pose, grip=before.grip)
        self.anchor = target
        self.move(target, False, before)

    def poll(self):
        if self.goal:
            t = min(1.0, (time.monotonic() - self.started) / 0.42)
            k = t * t * (3 - 2 * t)
            self.pose = Pose(
                *(a + (b - a) * k for a, b in zip(self.start.vector(), self.goal.vector()))
            )
            if t == 1:
                self.pose, self.goal, self.stage = self.goal, None, "ready"
        return self.pose

    def stop(self):
        moving = self.stage == "moving"
        self.goal, self.stage = None, "locked"
        return moving

    def close(self):
        pass


class Controller:
    def __init__(self, driver, mode, limits):
        self.driver, self.mode, self.limits = driver, mode, limits
        self.owner = None
        self.last_seen = self.last_action = 0
        self.message = "等待操作" if mode == "sim" else "尚未解锁"
        self.rev = 0
        self.pose = None
        self.error = ""
        self.manual_mode = None
        self.manual_detail = self.joint_issue = ""
        self.action = ""
        self.homing = False
        self.completed = 0
        self.auto_unlock = False

    def lock(self, text):
        try:
            if self.driver.stop() and self.mode == "live":
                text += " · 已请求原位保持，请现场确认"
        except Exception:
            logging.exception("Hold failed")
            text += " · 无法确认保持，请立即现场处理"
        self.message = text
        self.owner = None
        self.action = ""
        self.homing = False
        self.rev += 1

    def tick(self):
        now = time.monotonic()
        if self.owner is not None:
            if now - self.last_seen > 1.2 or now - self.last_action > 90:
                self.lock("控制超时，已锁定")
        stage = self.driver.stage
        previous_path = getattr(self.driver, "entry_path", None)
        try:
            self.pose = self.driver.poll()
            self.error = ""
        except ManualHold as hold:
            # The operator repositioned and enabled the arm externally. Report
            # that state without granting ownership or retrying the old goal.
            if stage != "locked":
                self.lock("已交回现场控制")
            if self.manual_mode != hold.kind:
                self.rev += 1
            self.manual_mode = hold.kind
            self.manual_detail, self.joint_issue = str(hold), hold.issue
            self.pose, self.error = hold.pose, ""
            return
        except Exception as e:
            if self.manual_mode or (stage == "locked" and previous_path):
                self.rev += 1
            self.manual_mode, self.pose = None, None
            self.manual_detail = self.joint_issue = ""
            self.error = str(e) if isinstance(e, Refused) else "设备异常，请检查服务日志"
            if stage != "locked":
                logging.warning("Feedback error: %s", e)
                self.lock(f"{self.error}，已锁定")
            return
        if getattr(self.driver, "fault", None):
            self.error = ""
            self.message = "检测到控制器故障，正在自动复位…"
        if getattr(self.driver, "recovered", False):
            self.driver.recovered = False
            self.error = ""
            self.message = "控制器故障已自动复位"
            self.auto_unlock = True
            self.rev += 1
        if self.manual_mode:
            self.manual_mode = None
            self.manual_detail = self.joint_issue = ""
            self.rev += 1
            if "立即现场处理" not in self.message:
                self.message = "已更新复位反馈，请重新核验" if self.mode == "live" else "只读模式"
        if stage == "locked" and previous_path and previous_path != self.driver.entry_path:
            self.rev += 1
        if stage != self.driver.stage:
            self.rev += 1
            if self.driver.stage == "prepared":
                self.message = "MOVE P 已确认，等待现场确认使能"
            if self.driver.stage == "ready":
                if self.homing:
                    self.completed += 1
                    self.homing = False
                    self.action = ""
                    self.message = "已回原位"
                elif stage == "moving":
                    self.completed += 1
                    self.message = "动作完成"
                else:
                    self.message = "已解锁，等待操作"
                    self.action = ""

    def leave(self, client):
        if client is self.owner:
            self.lock("连接中断，已锁定")

    def command(self, client, data):
        kind = data.get("type")
        if kind == "stop":
            if self.mode != "observe":
                self.lock("点动已锁定")
            return
        self.tick()
        now = time.monotonic()
        if self.owner is not None and client is not self.owner:
            raise Refused("其他窗口正在控制")
        if self.manual_mode:
            raise Refused(self.manual_detail)
        if self.mode == "observe" or self.error or self.pose is None:
            raise Refused(self.error or "只读模式")
        if type(data.get("rev")) is not int or data["rev"] != self.rev:
            raise Refused("界面已更新，请查看最新反馈")
        if kind == "heartbeat":
            if self.owner is client:
                self.last_seen = now
            return
        if kind == "unlock":
            if self.driver.stage != "locked":
                raise Refused("当前无法解锁")
            if self.mode == "live" and data.get("confirm") != "ENABLE":
                raise Refused("需确认现场条件")
            path = getattr(self.driver, "entry_path", None)
            if self.mode == "live" and path is not None:
                if data.get("entryPath") != path:
                    raise Refused("接管方式已变化，请核对反馈并重新确认")

                def operation():
                    self.driver.arm(expected_path=path)
            else:
                operation = self.driver.arm
            self.action = ""
            self.message = "正在解锁" if self.mode == "live" else "等待操作"
        elif kind == "activate":
            if (
                self.mode != "live"
                or self.owner is not client
                or self.driver.stage != "prepared"
                or data.get("confirm") != "POWER"
            ):
                raise Refused("请在 MOVE P 已确认后单独确认使能")
            operation = self.driver.activate
            self.message = "等待六轴使能反馈"
        elif kind in ("move", "grip"):
            if self.driver.stage != "ready" or (self.mode == "live" and client is not self.owner):
                raise Refused("尚未就绪")
            action = data.get("action")
            gripper = action in ("open", "close")
            # Never reinterpret a legacy incremental click as a full-stroke command.
            if gripper != (kind == "grip") or (gripper and "step" in data):
                raise Refused("夹爪仅接受独立的全开或全闭指令")
            goal = plan(
                self.pose,
                action,
                data.get("step"),
                self.driver.anchor,
                self.limits,
                self.driver.tool,
            )
            self.action, self.message = action, "执行中"

            def operation():
                self.driver.move(goal, gripper, self.pose)
        elif kind == "home":
            if self.driver.stage != "ready" or (self.mode == "live" and client is not self.owner):
                raise Refused("尚未就绪")
            self.action, self.message = "home", "正在回原位"
            self.homing = True

            def operation():
                self.driver.home(self.pose)
        else:
            raise Refused("未知请求")
        self.owner, self.last_action, self.last_seen = client, now, now
        self.auto_unlock = False
        self.rev += 1
        try:
            operation()
        except Exception as exc:
            self.lock("指令异常，已锁定")
            if isinstance(exc, Refused):
                raise
            logging.exception("SDK error")
            raise Refused("执行失败，请检查服务日志") from exc

    def set_speed(self, percent):
        setattr(self.driver, "speed_percent", percent)
        self.rev += 1

    def state(self, client):
        return dict(
            type="state",
            stage=self.driver.stage,
            autoUnlock=self.auto_unlock,
            speedPercent=getattr(self.driver, "speed_percent", self.limits.speed_percent),
            rev=self.rev,
            action=self.action,
            pose=self.pose.vector() if self.pose else None,
            rawGrip=getattr(self.driver, "raw_grip", None) if self.pose else None,
            teachingLocked=self.manual_mode == "teaching",
            manualMode=self.manual_mode,
            manualDetail=self.manual_detail,
            hasManualReference=getattr(self.driver, "manual_reference", None) is not None,
            jointIssue=self.joint_issue,
            entryPath=getattr(self.driver, "entry_path", None)
            if not self.error and not self.manual_mode
            else None,
            atHome=bool(self.pose and hasattr(self.driver, "at_home") and self.driver.at_home()),
            error=self.error,
            mine=self.owner is client,
            busy=self.owner is not None and self.owner is not client,
            message=self.message,
            completed=self.completed,
            stamp=time.monotonic(),
        )
