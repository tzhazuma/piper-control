"""Millimetres / degrees internally. Only the SDK adapter uses wire units."""

import math
from dataclasses import dataclass, replace

# Index into a pose and direction. All browser input is selected from these lists.
ACTIONS = {
    "forward": (0, 1),
    "back": (0, -1),
    "left": (1, 1),
    "right": (1, -1),
    "up": (2, 1),
    "down": (2, -1),
    "pitch_up": (4, 1),
    "pitch_down": (4, -1),
    "open": (6, 1),
    "close": (6, -1),
}
# First entry is the default for each independent selector.
LINEAR_STEPS_MM = (10, 20, 50)
PITCH_STEPS_DEG = (1, 2, 5)
# Continuous slider ranges accepted from the console.
LINEAR_STEP_RANGE = (1, 200)
PITCH_STEP_RANGE = (0.5, 30)


class Refused(Exception):
    """An operation cannot proceed under the current conditions."""


class ControllerFault(Refused):
    """The arm controller itself reports a fault (status=4, target angle over limit)."""


class ManualHold(Refused):
    """Valid, stationary, externally powered readback. No web motion authority."""

    def __init__(self, pose, raw, joint_issue):
        teaching = raw.control == 2
        self.kind = "teaching" if teaching else "move_j"
        self.issue = joint_issue
        source = (
            "示教模式，记录已结束，未进入 CAN 控制" if teaching else "CAN / MOVE J，未进入 MOVE P"
        )
        super().__init__(
            f"{source}（ctrl={raw.control}, mode={raw.mode}{', teach=2' if teaching else ''}）。"
            f"已使能 {sum(raw.enabled)}/6 轴，六轴静止，夹爪{'已使能' if raw.grip_on else '未使能'}，"
            "网页只读，禁止带电切换" + (f" · {joint_issue}" if joint_issue else "")
        )
        self.pose, self.raw = pose, raw


@dataclass(frozen=True)
class Limits:
    speed_percent: int
    grip_max_mm: int
    grip_effort: int
    travel_mm: int
    pitch_travel_deg: int
    min_z_mm: int
    free: bool = False

    def __post_init__(self):
        for key, lo, hi in (
            ("speed_percent", 1, 100),
            ("grip_max_mm", 1, 100),
            ("grip_effort", 1, 1000),
            ("travel_mm", 1, 100000),
            ("pitch_travel_deg", 1, 36000),
            ("min_z_mm", -1000, 800),
        ):
            n = getattr(self, key)
            if type(n) is not int or not lo <= n <= hi:
                raise ValueError(f"{key} 需为 {lo}～{hi} 的整数")


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    grip: float

    def vector(self):
        return (self.x, self.y, self.z, self.roll, self.pitch, self.yaw, self.grip)

    def shift_tool(self, length):
        """Local +Z expressed in the base frame, R = Rz(yaw) Ry(pitch) Rx(roll)."""
        r, p, y = map(math.radians, (self.roll, self.pitch, self.yaw))
        a, b = math.sin(p) * math.cos(r), math.sin(r)
        return replace(
            self,
            x=self.x + length * (math.cos(y) * a + math.sin(y) * b),
            y=self.y + length * (math.sin(y) * a - math.cos(y) * b),
            z=self.z + length * math.cos(p) * math.cos(r),
        )


def check_pose(pose, anchor, limits, tool, *, readback=False):
    if not all(map(math.isfinite, pose.vector())):
        raise Refused("位姿反馈无效")
    if not 0 <= pose.grip <= limits.grip_max_mm:
        raise Refused("已到夹爪行程边界")
    max_pitch = 90.05 if readback else 89.0
    if abs(pose.pitch) >= max_pitch or max(abs(pose.yaw), abs(pose.roll)) > 180:
        raise Refused("姿态超出点动范围，请现场检查欧拉角")
    if limits.free:
        # Free mode keeps validity checks only: no workspace box, no minimum
        # height, no travel radius or pitch window around the session anchor.
        return
    for position in (pose, pose.shift_tool(-(tool or 0))):
        if max(map(abs, position.vector()[:3])) > 950 or position.z < limits.min_z_mm:
            raise Refused("超出位置或最低高度限制")
    if anchor is not None:
        if math.dist(pose.vector()[:3], anchor.vector()[:3]) > limits.travel_mm + 1e-6:
            raise Refused("已到本次启动的移动范围边界")
        if abs(pose.pitch - anchor.pitch) > limits.pitch_travel_deg:
            raise Refused("已到本次启动的俯仰范围边界")


def plan(current, action, step, anchor, limits, tool):
    if type(action) is not str or action not in ACTIONS:
        raise Refused("未知动作")
    check_pose(current, anchor, limits, tool, readback=True)
    i, sign = ACTIONS[action]
    values = list(current.vector())
    if i == 6:
        # The configured travel is authoritative. No client-provided width.
        values[i] = limits.grip_max_mm if action == "open" else 0
        if values[i] == current.grip:
            raise Refused("夹爪已到行程边界")
    else:
        low, high = PITCH_STEP_RANGE if i == 4 else LINEAR_STEP_RANGE
        if type(step) not in (int, float) or not math.isfinite(step) or not low <= step <= high:
            kind, unit = ("俯仰", "°") if i == 4 else ("平移", " mm")
            raise Refused(f"{kind}步长需在 {low}～{high}{unit} 之间")
        if i == 4 and tool is None:
            raise Refused("请先在配置中确认工具偏移 tool_z_mm")
        values[i] += sign * step
    target = Pose(*values)
    decreasing_pitch = i == 4 and abs(values[4]) < abs(current.pitch)
    check_pose(
        target,
        anchor,
        limits,
        tool,
        readback=(decreasing_pitch or (i != 4 and abs(current.pitch) >= 89)),
    )
    return target


def _rot_matrix(pose):
    r, p, y = map(math.radians, (pose.roll, pose.pitch, pose.yaw))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def rotation_error_deg(a, b):
    ra, rb = _rot_matrix(a), _rot_matrix(b)
    trace = sum(ra[i][k] * rb[i][k] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) * 0.5))))


def at_target(actual, goal, gripper):
    if gripper:
        return abs(actual.grip - goal.grip) <= 0.4
    v, w = actual.vector(), goal.vector()
    return  math.dist(v[:3], w[:3]) <= 2 and rotation_error_deg(actual, goal) <= 2
