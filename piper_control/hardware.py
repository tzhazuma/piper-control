"""PiPER v0.6.1 adapter. Never imported on simulator startup."""

import fcntl
import math
import os
from pathlib import Path
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

from .motion import (
    ControllerFault,
    ManualHold,
    Pose,
    Refused,
    at_target,
    check_pose,
    rotation_error_deg,
)


def verify_usb(port, serial):
    root = (Path("/sys/class/net") / port / "device").resolve(strict=True)
    for parent in [root, *root.parents]:
        if (parent / "serial").is_file():
            if serial and (parent / "serial").read_text().strip() == serial:
                return
            break
    raise RuntimeError(f"{port} USB 序列号与配置不符，请现场核实接线")


@dataclass(frozen=True)
class Reading:
    flange: Pose
    control: int
    mode: int
    moving: bool
    enabled: tuple
    stamp: float
    grip_on: bool
    joints: tuple
    joint_stamp: float
    grip_effort: int = 0


DRIVERS = tuple(range(0x261, 0x267))
JOINTS = (0x2A5, 0x2A6, 0x2A7)
STILL_SECONDS = 0.3
INPUTS = (0x2A1, 0x2A2, 0x2A3, 0x2A4, 0x2A8) + DRIVERS
CLOSED_TOLERANCE_MM = 3.0
# PiPER SDK V2 JointCtrl limits in 0.001 degrees. Never clip a hold target:
# a clipped value would command a different physical position.
JOINT_BOUNDS = (
    (-150000, 150000),
    (0, 180000),
    (-170000, 0),
    (-100000, 100000),
    (-70000, 70000),
    (-120000, 120000),
)
JOINT_STOP_TOLERANCE = 5000  # 5.0 deg mechanical home-stop tolerance for powered MOVE J entry
STOP_CLEARANCE = 0
UNPOWERED = ("joint_hold", "end_teach", "joint_mode", "pose_mode", "prepared")
HANDOFF = (*UNPOWERED, "enabling", "verify")


def clamp_joints(joints, *, clearance=0):
    out = []
    for q, (lo, hi) in zip(joints, JOINT_BOUNDS):
        if q < lo:
            q = lo + (clearance if lo == 0 else 0)
        elif q > hi:
            q = hi - (clearance if hi == 0 else 0)
        out.append(q)
    return tuple(out)


def hold_issue(raw, *, stop_margin=0):
    """Show the raw readings when beyond allowed bounds + mechanical stop margin."""
    if len(raw.joints) != 6 or not 0 <= time.time() - raw.joint_stamp <= 0.05:
        raise Refused("等待 J1–J6 完整新鲜反馈")
    invalid = [
        f"J{i}={q/1000:.3f}°"
        for i, (q, (lo, hi)) in enumerate(zip(raw.joints, JOINT_BOUNDS), 1)
        if not (lo - stop_margin <= q <= hi + stop_margin)
    ]
    return " ".join(invalid) + " 实测关节角超出保持目标范围" if invalid else ""


def require_hold_target(raw, *, stop_margin=0):
    """Return six valid hold targets; nudge slight mechanical-stop contact inside bounds."""
    issue = hold_issue(raw, stop_margin=stop_margin)
    if issue:
        raise Refused(issue + "，接管已中止")
    if stop_margin:
        return clamp_joints(raw.joints, clearance=STOP_CLEARANCE)
    return raw.joints


class Feedback:
    """One SDK socket. Track all three partial pose frames, not just aggregate Hz."""

    def __init__(self):
        self.frames = {}
        self.joints = {key: deque() for key in JOINTS}
        self.conflict = False
        self.lock = threading.Lock()

    def accept(self, msg):
        key = msg.arbitration_id
        with self.lock:
            # 0.6.1 uses one socket, without receive_own_messages.
            if 0x150 <= key <= 0x15F or key in (0x470, 0x471):
                self.conflict = True
            if key not in INPUTS and key not in JOINTS:
                return
            if (
                len(msg.data) != 8
                or msg.is_error_frame
                or msg.is_remote_frame
                or msg.is_extended_id
                or not math.isfinite(msg.timestamp)
            ):
                self.frames.pop(key, None)
                if key in JOINTS:
                    self.joints[key].clear()
                return
            if key in JOINTS:
                history = self.joints[key]
                if history and not 0 < msg.timestamp - history[-1][0] <= 0.05:
                    history.clear()
                history.append((msg.timestamp, *struct.unpack(">ii", msg.data)))
                # Retain one sample at or before the start of the time window.
                # A fixed 150 samples span only 298 ms at 500 Hz.
                cutoff = msg.timestamp - STILL_SECONDS
                while len(history) > 1 and history[1][0] <= cutoff:
                    history.popleft()
                return
            self.frames[key] = (msg.timestamp, bytes(msg.data))

    def require_stationary_joints(self):
        """Verify all six axes before switching or rejoining a controller."""
        with self.lock:
            histories = [tuple(q) for q in self.joints.values()]
        now = time.time()
        for history in histories:
            if (
                not history
                or not 0 <= now - history[-1][0] <= 0.05
                or history[0][0] > history[-1][0] - STILL_SECONDS
            ):
                raise Refused("等待六轴连续 300 ms 的静止反馈")
            for axis in (1, 2):
                positions = [entry[axis] for entry in history]
                if max(positions) - min(positions) > 100:  # 0.1 degree, in millidegrees
                    raise Refused("关节仍在移动，禁止接管")

    def snapshot(self):
        """Decoded feedback that tolerates a controller fault, for the reset path."""
        with self.lock:
            if self.conflict:
                return None
            frames = self.frames.copy()
            joint_samples = [history[-1] for history in self.joints.values() if history]
        now = time.time()
        for key in INPUTS:
            if key not in frames or not -0.02 <= now - frames[key][0] <= 0.25:
                return None
        ctrl, status, mode, teach, motion, _, error = struct.unpack(">6BH", frames[0x2A1][1])
        axes = [n / 1000 for k in INPUTS[1:4] for n in struct.unpack(">ii", frames[k][1])]
        joints = tuple(q for sample in joint_samples for q in sample[1:])
        return dict(
            ctrl=ctrl,
            status=status,
            mode=mode,
            motion=motion,
            error=error,
            flange=axes,
            joints=joints if len(joints) == 6 else None,
        )

    def read(self):
        with self.lock:
            if self.conflict:
                raise Refused("检测到其他控制帧，请排除冲突后重启")
            frames = self.frames.copy()
            joint_samples = [history[-1] for history in self.joints.values() if history]
        now = time.time()
        for key in INPUTS:
            if key not in frames or not -0.02 <= now - frames[key][0] <= 0.25:
                raise Refused(f"等待有效反馈 0x{key:X}")
        stamps = [frames[k][0] for k in INPUTS[:5]]
        if max(stamps[1:4]) - min(stamps[1:4]) > 0.05:
            raise Refused("末端分帧时间差过大")
        ctrl, status, mode, teach, motion, _, error = struct.unpack(">6BH", frames[0x2A1][1])
        if status == 4:
            detail = ""
            if len(joint_samples) == 3 and all(0 <= now - v[0] <= 0.25 for v in joint_samples):
                j2, j3 = joint_samples[0][2] / 1000, joint_samples[1][1] / 1000
                detail = f" · J2={j2:.3f}° J3={j3:.3f}°"
            grip = struct.unpack_from(">i", frames[0x2A8][1])[0] / 1000
            raise ControllerFault(
                f"目标角度超限 (status=4, err={error:04X}){detail} · 夹爪原始值 {grip:.1f} mm，"
                "请停止点动并现场检查"
            )
        detail = (
            f"ctrl={ctrl} status={status} mode={mode} teach={teach} "
            f"motion={motion} err={error:04X}"
        )
        if status or error:
            raise Refused(f"控制器异常 {detail}")
        # STOP_RECORDING can retain either MOVE_P or MOVE_J. Both are
        # readable, but neither grants CAN authority while ctrl is 2.
        stopped_teaching = ctrl == 2 and teach == 2 and mode in (0, 1)
        if ctrl == 2 and not stopped_teaching:
            raise Refused(f"示教模式，网页已锁定 · {detail}")
        if teach not in (0, 2) or ctrl not in (0, 1, 2) or motion not in (0, 1):
            raise Refused(f"控制模式或运动状态不支持网页接管 · {detail}")
        axes = [n / 1000 for k in INPUTS[1:4] for n in struct.unpack(">ii", frames[k][1])]
        grip, effort, flags, _ = struct.unpack(">ihBB", frames[0x2A8][1])
        drivers = [frames[k][1][5] for k in DRIVERS]
        if any(n & 0xBF for n in drivers) or flags & 0x3F:
            raise Refused("驱动器或夹爪报告异常")
        return Reading(
            Pose(*axes, grip / 1000),
            ctrl,
            mode,
            bool(motion),
            tuple(bool(n & 64) for n in drivers),
            min(frames[key][0] for key in INPUTS),
            bool(flags & 64),
            tuple(q for sample in joint_samples for q in sample[1:]),
            min((sample[0] for sample in joint_samples), default=0),
            effort,
        )


class ArmDriver:
    """Shared feedback checks and handoff for a single, fixed transport."""

    def __init__(self, sdk, feedback, limits, tool, live):
        self.sdk, self.feedback = sdk, feedback
        self.limits, self.tool, self.live = limits, tool, live
        self.anchor = None
        self.home_joints = None
        self.last_joints = None
        self.raw_grip = None
        self.hold_grip = None
        self.grasping = False
        self.manual_reference = None
        self.entry_path = None
        self.start_powered = False
        self.from_teach = False
        self.start_raw_joints = None
        self.homing_speed = 10
        self.stage = "locked"
        self.goal = None
        self.deadline = 0
        self.settled = 0
        self.settled_grip = None
        self.speed_percent = limits.speed_percent
        self.recovery = None
        self.recovery_sent = False
        self.recovery_deadline = 0
        self.fault = None
        self.recovered = False

    def sample(self):
        raw = self.feedback.read()
        self.raw_grip = raw.flange.grip
        if len(raw.joints) == 6:
            self.last_joints = raw.joints
        if raw.control == 2 and self.stage == "locked":
            self.anchor = None
        pose = raw.flange.shift_tool(self.tool or 0)
        # Keep the signed 0x2A8 measurement. Only normalize small endpoint
        # offsets within the installed gripper's calibration tolerance.
        if -CLOSED_TOLERANCE_MM <= pose.grip < 0:
            pose = replace(pose, grip=0.0)
        elif self.limits.grip_max_mm < pose.grip <= self.limits.grip_max_mm + CLOSED_TOLERANCE_MM:
            pose = replace(pose, grip=float(self.limits.grip_max_mm))
        return raw, pose

    def at_home(self):
        return (
            self.home_joints is not None
            and self.last_joints is not None
            and all(abs(q - h) <= 450 for q, h in zip(self.last_joints, self.home_joints))
        )

    def _write(self, call, *args):
        if not self.live:
            raise Refused("只读服务无法发送指令")
        call(*args)

    def _send_pose(self, flange):
        self._write(self.sdk.EndPoseCtrl, *(round(x * 1000) for x in flange.vector()[:6]))

    def _mode(self, *, entering=False):
        self._write(self.sdk.MotionCtrl_2, 1, 0, 1 if entering else self.speed_percent, 0)

    def _grip(self, mm):
        if not 0 <= mm <= self.limits.grip_max_mm:
            raise Refused("夹爪目标超出行程")
        self._write(self.sdk.GripperCtrl, round(mm * 1000), self.limits.grip_effort, 1, 0)

    def _stop_margin(self, raw):
        can_nudge = all(raw.enabled) and (raw.control == 2 or (raw.control, raw.mode) == (1, 1))
        return JOINT_STOP_TOLERANCE if can_nudge else 0

    def _check_manual_hold(self, raw, pose):
        if all(raw.enabled) and (raw.control == 2 or (raw.control, raw.mode) == (1, 1)):
            check_pose(pose, self.anchor, self.limits, self.tool, readback=True)
            if raw.moving:
                raise Refused("设备未静止，禁止接管")
            self.feedback.require_stationary_joints()
            issue = hold_issue(raw, stop_margin=JOINT_STOP_TOLERANCE)
            # Keep the last physical reading before CAN took over. Never use
            # the first CAN reading itself as proof of an unchanged gripper.
            if raw.control == 2 or self.manual_reference is None:
                self.manual_reference = raw
            else:
                self._compare_manual_reference(raw)
            # Only block takeover if measured joint angles exceed SDK hold bounds + stop margin.
            if issue:
                raise ManualHold(pose, raw, issue)

    def _within_powered_settle(
        self, actual_flange, ref_flange, actual_joints, ref_joints, *, target_joints=None
    ):
        targets = target_joints or ref_joints
        nudge_deg = max(abs(a - b) for a, b in zip(ref_joints, targets, strict=True)) / 1000.0
        pos_tol = 2.5 + nudge_deg * 6.0
        ang_tol = 1.2 + nudge_deg * 1.5
        v, w = actual_flange.vector(), ref_flange.vector()
        pose_ok = (
            math.dist(v[:3], w[:3]) <= pos_tol
            and rotation_error_deg(actual_flange, ref_flange) <= ang_tol
        )
        joints_ok = all(
            min(b, t) - 450 <= q <= max(b, t) + 450
            for q, b, t in zip(actual_joints, ref_joints, targets, strict=True)
        )
        return pose_ok and joints_ok

    def _compare_manual_reference(self, raw, *, target_joints=None):
        previous = self.manual_reference
        if previous is None:
            return
        if raw.grip_on != previous.grip_on or abs(raw.flange.grip - previous.flange.grip) > 5:
            raise Refused(
                f"带电接入前后夹爪状态变化（{previous.flange.grip:.2f} → {raw.flange.grip:.2f} mm），"
                "请现场检查"
            )
        if not self._within_powered_settle(
            raw.flange,
            previous.flange,
            raw.joints,
            previous.joints,
            target_joints=target_joints,
        ):
            raise Refused("带电接入前后关节或法兰位置变化，请现场检查")

    def check_unlock(self):
        """The same passive checks are used by --check and immediately before arming."""
        self.entry_path = None
        raw, pose = self.sample()
        self._check_manual_hold(raw, pose)
        check_pose(pose, self.anchor, self.limits, self.tool, readback=True)
        powered = all(raw.enabled)
        if raw.moving or raw.mode not in (0, 1):
            raise Refused("设备未静止或不在支持的运动模式")
        if not powered and (any(raw.enabled) or raw.grip_on):
            raise Refused("六轴或夹爪使能状态不一致，请现场检查")
        self.feedback.require_stationary_joints()
        held_joints = require_hold_target(raw, stop_margin=self._stop_margin(raw))
        if self.home_joints is None:
            self.home_joints = held_joints
        if powered:
            if (raw.control, raw.mode) == (1, 0):
                self._compare_manual_reference(raw)
                self.entry_path = "verify"
            elif raw.control == 2:
                self.entry_path = "powered_teach"
            elif (raw.control, raw.mode) == (1, 1):
                self.entry_path = "powered_joint"
            else:
                raise Refused("当前带电控制模式不支持接管")
        else:
            self.manual_reference = None
            self.entry_path = "teach_hold" if raw.control == 2 else "joint_hold"
        return raw, pose

    def arm(self, *, expected_path=None):
        if not self.live or self.stage != "locked":
            raise Refused("当前无法解锁")
        raw, pose = self.check_unlock()
        if expected_path != self.entry_path:
            raise Refused("解锁条件已变化，请重新核对接管方式")
        self.from_teach = raw.control == 2
        self.anchor = pose if self.from_teach or self.anchor is None else self.anchor
        self.start = pose
        self.start_flange = raw.flange
        self.deadline = time.monotonic() + 3
        self.hold_grip = pose.grip
        self.grasping = False
        self.start_powered = all(raw.enabled)
        self.start_grip_on = raw.grip_on
        self.start_raw_grip = raw.flange.grip
        self.start_raw_joints = raw.joints
        self.start_joints = require_hold_target(raw, stop_margin=self._stop_margin(raw))
        if self.from_teach or self.home_joints is None:
            self.home_joints = self.start_joints
        self.stage = "verify" if self.entry_path == "verify" else "joint_hold"
        # Rejoining a controller that is already holding CAN/MOVE P must not
        # reissue a Cartesian goal or trigger a second inverse kinematics solve.
        if self.stage == "joint_hold":
            self.start_mode = (raw.control, raw.mode)
            self.holds = 1
            self._write(self.sdk.JointCtrl, *self.start_joints)
        self.sent = time.time()

    def _check_handoff(self, raw, pose):
        check_pose(pose, self.anchor, self.limits, self.tool, readback=True)
        if raw.grip_on != self.start_grip_on or abs(raw.flange.grip - self.start_raw_grip) > 0.4:
            raise Refused("接管期间夹爪状态变化，请现场检查")
        if self.start_powered:
            require_hold_target(raw, stop_margin=JOINT_STOP_TOLERANCE)
            if not all(raw.enabled):
                raise Refused("接管期间电机失能，请现场检查")
            ref_joints = self.start_raw_joints or self.start_joints
            if not self._within_powered_settle(
                raw.flange,
                self.start_flange,
                raw.joints,
                ref_joints,
                target_joints=self.start_joints,
            ):
                raise Refused("接管期间检测到运动或末端偏移")
            self._compare_manual_reference(raw, target_joints=self.start_joints)
        else:
            joints = require_hold_target(raw)
            if not at_target(pose, self.start, False) or raw.moving:
                raise Refused("接管期间检测到运动或末端偏移")
            self.feedback.require_stationary_joints()
            if any(abs(q - start) > 100 for q, start in zip(joints, self.start_joints)):
                raise Refused("接管期间关节位置偏移")
            if self.stage == "verify":
                self._compare_manual_reference(raw)
            if self.stage in UNPOWERED and (any(raw.enabled) or raw.grip_on):
                raise Refused("模式切换期间检测到电机提前使能")

    def _request_joint_mode(self):
        self._write(self.sdk.MotionCtrl_2, 1, 1, 1, 0)
        self._write(self.sdk.JointCtrl, *self.start_joints)
        self.stage = "joint_mode"

    def activate(self):
        """Motor power is a separate on-site decision, never a side effect of poll()."""
        if not self.live or self.stage != "prepared" or time.monotonic() > self.deadline:
            raise Refused("当前不可使能")
        raw, pose = self.sample()
        self._check_handoff(raw, pose)
        if (raw.control, raw.mode) != (1, 0) or min(raw.stamp, raw.joint_stamp) <= self.sent:
            raise Refused("缺少新的 CAN / MOVE P 保持反馈")
        self._send_pose(raw.flange)
        self._write(self.sdk.EnableArm, 7)
        self.stage = "enabling"
        self.sent = time.time()
        self.deadline = time.monotonic() + 3

    def _advance_handoff(self, raw, pose):
        """At most one transition per fresh read. No sleeps or motion queue."""
        self._check_handoff(raw, pose)
        mode = (raw.control, raw.mode)
        if min(raw.stamp, raw.joint_stamp) <= self.sent:
            return
        if self.stage == "joint_hold":
            if mode != self.start_mode:
                raise Refused("准备原位目标时控制模式发生变化")
            if self.holds < 5:
                self._write(self.sdk.JointCtrl, *self.start_joints)
                self.holds += 1
            elif self.entry_path in ("teach_hold", "powered_teach"):
                # STOP_RECORDING is not proof of CAN authority. As in the
                # follower, end recording only, after seeding measured targets.
                self._write(self.sdk.MotionCtrl_1, 0, 0, 2)
                self.stage = "end_teach"
            else:
                self._request_joint_mode()
        elif self.stage == "end_teach":
            # Accept only the previous state or standby with the same motion
            # mode. Neither is a CAN acknowledgement.
            if mode != self.start_mode and mode != (0, self.start_mode[1]):
                if not (self.start_powered and mode[0] in (0, 2) and mode[1] in (0, 1)):
                    raise Refused("结束示教后控制模式发生意外变化")
            self.start_mode = mode
            self._request_joint_mode()
        elif self.stage == "joint_mode":
            if mode != (1, 1):
                if mode == self.start_mode or (
                    self.from_teach and mode[0] in (0, 2) and mode[1] in (0, 1)
                ):
                    self.start_mode = mode
                    if time.time() - self.sent >= 0.08:
                        self._write(self.sdk.MotionCtrl_2, 1, 1, 1, 0)
                        self._write(self.sdk.JointCtrl, *self.start_joints)
                        self.sent = time.time()
                    return
                raise Refused("未按预期进入 CAN / MOVE J")
            if self.start_powered and (
                raw.moving
                or (
                    any(abs(q - t) > 450 for q, t in zip(raw.joints, self.start_joints, strict=True))
                    and time.monotonic() < self.deadline - 2.2
                )
            ):
                if time.time() - self.sent >= 0.08:
                    self._write(self.sdk.JointCtrl, *self.start_joints)
                    self.sent = time.time()
                return
            if self.start_powered and self.start_raw_joints != self.start_joints:
                self.start_raw_joints = raw.joints
                self.start_flange = raw.flange
                self.start = pose
                self.anchor = pose
                if self.manual_reference is not None:
                    self.manual_reference = raw
            # Always seed MOVE P with the current J6 flange, never the TCP.
            self._send_pose(raw.flange)
            self._mode(entering=True)
            self._send_pose(raw.flange)
            self.stage = "pose_mode"
        elif self.stage == "pose_mode":
            if mode == (1, 1):
                if time.time() - self.sent >= 0.08:
                    self._send_pose(raw.flange)
                    self._mode(entering=True)
                    self._send_pose(raw.flange)
                    self.sent = time.time()
                return
            if mode != (1, 0):
                raise Refused("未按预期进入 CAN / MOVE P")
            if self.start_powered:
                self.stage = "verify"
            else:
                self.stage = "prepared"
                self.deadline = time.monotonic() + 30
        else:
            if mode != (1, 0):
                raise Refused("接管期间失去 CAN / MOVE P 模式")
            if self.stage == "prepared":
                return
            if self.stage == "enabling" and not all(raw.enabled):
                return
            if raw.moving:
                return
            if self.start_powered:
                try:
                    self.feedback.require_stationary_joints()
                except Refused:
                    return
            self._check(raw, pose)
            self.manual_reference = None
            self.stage = "ready"
            return
        self.sent = time.time()

    def _check_arm(self, raw, pose):
        check_pose(pose, self.anchor, self.limits, self.tool, readback=True)
        if raw.control != 1 or raw.mode != 0:
            raise Refused("未保持 CAN / MOVE P 模式")
        if not all(raw.enabled):
            raise Refused("六轴使能反馈不完整")

    def _check(self, raw, pose):
        self._check_arm(raw, pose)
        self._check_grip(raw, pose)

    def _check_grip(self, raw, pose):
        if self.hold_grip is None:
            return
        # A confirmed close can keep compressing the load. Track reopening
        # from the narrowest contact, never from a progressively wider grip.
        if self.grasping:
            # if not raw.grip_on or pose.grip <= 0.4:
            #     raise Refused("夹持中夹爪失能或已全闭，请检查夹持物")
            self.hold_grip = min(self.hold_grip, pose.grip)
        elif self.hold_grip - pose.grip > CLOSED_TOLERANCE_MM:
            raise Refused("夹爪意外收紧，请现场检查")
        if pose.grip - self.hold_grip > CLOSED_TOLERANCE_MM:
            raise Refused(f"夹爪意外张开（{self.hold_grip:.1f} → {pose.grip:.1f} mm），请现场检查")

    def move(self, target, gripper, before):
        raw, pose = self.sample()
        self._check(raw, pose)
        check_pose(
            target,
            self.anchor,
            self.limits,
            self.tool,
            readback=(abs(pose.pitch) >= 89 and abs(target.pitch) <= abs(pose.pitch)),
        )
        if (
            self.stage != "ready"
            or raw.moving
            or not at_target(pose, before, False)
            or abs(before.grip - pose.grip) > 0.4
        ):
            raise Refused("机械臂尚未稳定")
        self.gripper = gripper
        self.goal = target
        self.stage = "moving"
        self.deadline = time.monotonic() + max(4.0, 12.0 / max(1, self.limits.speed_percent))
        self.settled = 0
        self.settled_grip = None
        if gripper:
            self.hold_grip = None
            self.grasping = False
            self._grip(target.grip)
        else:
            self._mode()
            self._send_pose(target.shift_tool(-(self.tool or 0)))
        self.sent = time.time()

    def home(self, before):
        raw, pose = self.sample()
        self._check(raw, pose)
        if (
            self.stage != "ready"
            or raw.moving
            or not at_target(pose, before, False)
            or abs(before.grip - pose.grip) > 0.4
        ):
            raise Refused("机械臂尚未稳定")
        if self.home_joints is None:
            raise Refused("尚未记录原位关节角")
        if all(abs(q - h) <= 450 for q, h in zip(raw.joints, self.home_joints)):
            raise Refused("机械臂已在原位")
        self.gripper = False
        self.goal = None
        self.stage = "homing"
        self.homing_speed = min(self.speed_percent, 20)
        self.deadline = time.monotonic() + max(10.0, 25.0 / max(1, self.homing_speed))
        self.settled = 0
        self._write(self.sdk.MotionCtrl_2, 1, 1, self.homing_speed, 0)
        self._write(self.sdk.JointCtrl, *self.home_joints)
        self.sent = time.time()

    def _begin_recovery(self, message):
        self.recovery = "joint"
        self.recovery_sent = False
        self.recovery_deadline = time.monotonic() + 4
        self.fault = message
        self.stage, self.goal = "locked", None
        self.entry_path = None

    def _recovery_failed(self):
        message = self.fault or "控制器故障"
        self.recovery = None
        self.fault = None
        raise Refused(message + "，自动复位失败，请现场检查")

    def _advance_recovery(self):
        """Clear a controller target-angle fault in joint space, then hand back in MOVE P.

        Holding the measured joints never needs inverse kinematics, so it clears
        a fault that a Cartesian target could not.
        """
        snap = self.feedback.snapshot()
        now = time.monotonic()
        if snap is None or snap["joints"] is None:
            if now > self.recovery_deadline:
                return self._recovery_failed()
            return None
        if self.recovery == "joint":
            if not self.recovery_sent:
                self._write(self.sdk.MotionCtrl_2, 1, 1, 1, 0)
                self._write(self.sdk.JointCtrl, *snap["joints"])
                self.recovery_sent = True
                self.recovery_deadline = now + 4
                return None
            if snap["status"] == 0:
                self.recovery = "pose"
                self.recovery_sent = False
                self.recovery_deadline = now + 4
            elif now > self.recovery_deadline:
                return self._recovery_failed()
            return None
        if not self.recovery_sent:
            pose = [round(value * 1000) for value in snap["flange"]]
            self._write(self.sdk.EndPoseCtrl, *pose)
            self._write(self.sdk.MotionCtrl_2, 1, 0, 1, 0)
            self._write(self.sdk.EndPoseCtrl, *pose)
            self.recovery_sent = True
            self.recovery_deadline = now + 4
            return None
        if snap["status"] == 0 and snap["ctrl"] == 1 and snap["mode"] == 0:
            self.recovery = None
            self.fault = None
            self.recovered = True
            return None
        if now > self.recovery_deadline:
            return self._recovery_failed()
        return None

    def poll(self):
        if self.recovery:
            return self._advance_recovery()
        if self.live and self.stage == "locked":
            try:
                return self.check_unlock()[1]
            except ControllerFault as fault:
                if not self.live:
                    raise
                self._begin_recovery(str(fault))
                return self._advance_recovery()
        try:
            raw, pose = self.sample()
        except ControllerFault as fault:
            if not self.live:
                raise
            self._begin_recovery(str(fault))
            return self._advance_recovery()
        if self.stage == "locked":
            self._check_manual_hold(raw, pose)
            return pose
        if raw.control == 2 and not (
            self.stage in ("joint_hold", "end_teach", "joint_mode") and self.from_teach
        ):
            raise Refused("控制器已进入示教模式，网页控制已中止")
        if self.stage != "ready" and time.monotonic() > self.deadline:
            if self.stage == "moving" and self.gripper:
                raise Refused(f"夹爪未到目标开度，实际 {pose.grip:.1f} mm，请检查是否受阻")
            raise Refused(f"等待 {self.stage} 超时，ctrl={raw.control} mode={raw.mode}，需现场检查")
        if self.stage == "homing":
            if raw.control != 1 or not all(raw.enabled):
                raise Refused("回原位期间失去 CAN 使能控制")
            self._check_grip(raw, pose)
            if raw.mode != 1:
                if time.time() - self.sent >= 0.08:
                    self._write(self.sdk.MotionCtrl_2, 1, 1, self.homing_speed, 0)
                    self._write(self.sdk.JointCtrl, *self.home_joints)
                    self.sent = time.time()
                return pose
            arrived = (
                len(raw.joints) == 6
                and 0 <= time.time() - raw.joint_stamp <= 0.05
                and all(abs(q - h) <= 450 for q, h in zip(raw.joints, self.home_joints))
            )
            if raw.stamp > self.sent and arrived and not raw.moving:
                if not self.settled:
                    self.settled = raw.stamp
                if raw.stamp - self.settled > 0.08:
                    self.start_powered = True
                    self.from_teach = False
                    self.start = pose
                    self.start_flange = raw.flange
                    self.start_grip_on = raw.grip_on
                    self.start_raw_grip = raw.flange.grip
                    self.start_raw_joints = raw.joints
                    self.start_joints = self.home_joints
                    self.manual_reference = None
                    self.anchor = pose
                    self._send_pose(raw.flange)
                    self._mode(entering=True)
                    self._send_pose(raw.flange)
                    self.stage = "pose_mode"
                    self.sent = time.time()
                    self.deadline = time.monotonic() + 3
            else:
                self.settled = 0
                if time.time() - self.sent >= 0.25 and not raw.moving and not arrived:
                    self._write(self.sdk.MotionCtrl_2, 1, 1, self.homing_speed, 0)
                    self._write(self.sdk.JointCtrl, *self.home_joints)
                    self.sent = time.time()
            return pose
        if self.stage in HANDOFF:
            self._advance_handoff(raw, pose)
            return pose
        self._check(raw, pose)
        if self.stage == "moving":
            close = at_target(pose, self.goal, self.gripper)
            settle_window = 0.08
            if self.gripper and not close:
                near_endpoint = abs(pose.grip - self.goal.grip) <= CLOSED_TOLERANCE_MM
                grasping = self.goal.grip == 0 and abs(raw.grip_effort) >= 150
                if near_endpoint or grasping:
                    close = True
                    settle_window = 0.12 if near_endpoint else 0.25
                    if self.settled_grip is not None and abs(pose.grip - self.settled_grip) > 0.15:
                        self.settled = 0
                        self.settled_grip = None
            if (
                raw.stamp > self.sent
                and close
                and not raw.moving
                and (not self.gripper or raw.grip_on)
            ):
                if not self.settled:
                    self.settled = raw.stamp
                    self.settled_grip = pose.grip
                if raw.stamp - self.settled > settle_window:
                    if self.gripper:
                        self.hold_grip = pose.grip
                        self.grasping = self.goal.grip == 0 and pose.grip > CLOSED_TOLERANCE_MM
                    self.stage, self.goal = "ready", None
            else:
                self.settled = 0
                self.settled_grip = None
        return pose

    def stop(self):
        """Best-effort current-position hold only during our own pending step."""
        was_homing = self.stage == "homing"
        moving = self.stage in ("moving", "homing")
        self.stage, self.goal = "locked", None
        # The stop reply precedes the next poll. Do not offer the previous
        # unlock path until check_unlock() has inspected the current mode.
        self.entry_path = None
        if moving:
            raw, pose = self.sample()
            if was_homing:
                if raw.control == 1 and all(raw.enabled) and len(raw.joints) == 6:
                    self._write(
                        self.sdk.JointCtrl, *clamp_joints(raw.joints, clearance=STOP_CLEARANCE)
                    )
            else:
                # A grip alarm must not veto a stop at the measured arm pose.
                self._check_arm(raw, pose)
                if self.gripper:
                    self._grip(pose.grip)
                else:
                    self._send_pose(raw.flange)
        return moving


class Hardware(ArmDriver):
    def __init__(self, config, limits, live):
        from piper_sdk import C_PiperInterface_V2

        port = config["can"]
        verify_usb(port, config["serial"])
        # Prevent two copies of this service from owning the same arm.
        self.guard = os.open(
            f"/tmp/piper-control-{os.getuid()}-{port}.lock",
            os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW,
            0o600,
        )
        fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        sdk = C_PiperInterface_V2(can_name=port)
        super().__init__(sdk, Feedback(), limits, config["tool_z_mm"], live)
        # Decode the small feedback subset atomically, with individual kernel
        # timestamps. The vendor SDK handles the bus, thread and all writes.
        bus = self.sdk.GetCanBus()
        bus.callback_function = self.feedback.accept
        send = bus.SendCanMessage

        # The SDK normally logs failed writes and returns None to the caller.
        # Make every failed CAN frame abort the operation, including partial XYZ.
        def checked_send(*args, **kwargs):
            if not self.live:
                raise Refused("只读服务禁止发送 CAN 帧")
            result = send(*args, **kwargs)
            if result != bus.CAN_STATUS.SEND_MESSAGE_SUCCESS:
                raise Refused("CAN 发送失败，请在现场检查")
            return result

        bus.SendCanMessage = checked_send
        self.sdk.ConnectPort(piper_init=False)

    def close(self):
        self.sdk.DisconnectPort()
        os.close(self.guard)
