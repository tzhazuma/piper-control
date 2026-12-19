"""In-memory PiPER feedback for exercising the live controller without devices."""

import struct
import time
from dataclasses import replace

from can import Message

from .controller import Simulator
from .hardware import ArmDriver, DRIVERS, Feedback, JOINTS, require_hold_target
from .motion import ManualHold, Pose, Refused


class _VirtualDevice(Feedback):
    """Decode synthetic frames through Feedback. No CAN bus or SDK instance."""

    # Fixed joint fixture for the initial hold. The simulator interpolates in
    # Cartesian space and does not model joint kinematics.
    joints_at_rest = (1200, 22000, -35000, -2700, 16000, 5000)

    def __init__(self, limits, tool):
        super().__init__()
        self.model = Simulator(limits)
        self.model.pose = self.home_flange = self.model.pose.shift_tool(-(tool or 0))
        self.control, self.mode = 2, 0
        self.enabled = self.grip_on = True
        self.last_joint_stamp = None

    def read(self):
        pose = self.model.poll()
        now = time.time()

        def emit(key, data):
            self.accept(Message(timestamp=now, arbitration_id=key, is_extended_id=False, data=data))

        moving = int(self.model.stage == "moving")
        teach = 2 if self.control == 2 else 0
        emit(0x2A1, bytes((self.control, 0, self.mode, teach, moving, 0, 0, 0)))
        values = [round(n * 1000) for n in pose.vector()]
        for i, key in enumerate(JOINTS):
            pair = slice(2 * i, 2 * i + 2)
            emit(0x2A2 + i, struct.pack(">ii", *values[pair]))
            # Multiple checks in a single simulation tick share the joint sample.
            if now != self.last_joint_stamp:
                emit(key, struct.pack(">ii", *self.joints_at_rest[pair]))
        self.last_joint_stamp = now
        emit(0x2A8, struct.pack(">ihBB", values[6], 0, 64 * self.grip_on, 0))
        for key in DRIVERS:
            emit(key, bytes((0, 0, 0, 0, 0, 64 * self.enabled, 0, 0)))
        return super().read()

    def JointCtrl(self, *joints):
        if joints != self.joints_at_rest:
            raise Refused("仿真接管只能保持实测关节角")
        if self.enabled and (self.control, self.mode) == (1, 1):
            goal = replace(self.home_flange, grip=self.model.pose.grip)
            if any(
                round(a * 1000) != round(b * 1000)
                for a, b in zip(goal.vector(), self.model.pose.vector())
            ):
                self.model.move(goal, False, self.model.pose)

    def MotionCtrl_1(self, emergency, track, teach):
        if (
            (emergency, track, teach) != (0, 0, 2)
            or self.control != 2
            or self.enabled
            or self.grip_on
        ):
            raise Refused("仿真只允许未使能时结束示教")
        self.control = 0

    def MotionCtrl_2(self, control, mode, speed, mit):
        self.control, self.mode = control, mode

    def EnableArm(self, motors):
        self.enabled = True

    def _target(self, goal, gripper):
        if all(
            round(x * 1000) == round(y * 1000)
            for x, y in zip(goal.vector(), self.model.pose.vector())
        ):
            self.model.stop()
            self.model.pose = goal
        elif self.enabled and (self.control, self.mode) == (1, 0):
            self.model.move(goal, gripper, self.model.pose)
        else:
            raise Refused("仿真机械臂尚未进入控制模式")

    def EndPoseCtrl(self, *axes):
        self._target(Pose(*(v / 1000 for v in axes), self.model.pose.grip), False)

    def GripperCtrl(self, width, effort, enabled, zero):
        self.grip_on = bool(enabled)
        self._target(replace(self.model.pose, grip=width / 1000), True)


class FeedbackSimulator(ArmDriver):
    """Only this transport can release a simulated, powered teaching state."""

    def __init__(self, limits, tool, *, powered=False):
        device = _VirtualDevice(limits, tool)
        self.powered = powered
        super().__init__(device, device, limits, tool, live=True)

    def check_unlock(self):
        raw, pose = super().check_unlock()
        if self.entry_path == "powered_teach":
            self.entry_path = "sim_powered" if self.powered else "exit_teaching"
        return raw, pose

    def arm(self, *, expected_path=None):
        if expected_path in ("exit_teaching", "sim_powered"):
            self.check_unlock()
            if self.stage != "locked" or self.entry_path != expected_path:
                raise Refused("仿真示教状态已变化，请重新确认")
            if expected_path == "sim_powered":
                # Generate a synthetic acknowledgement. No equivalent SDK
                # call: a virtual status transition cannot prove motor safety.
                self.sdk.control, self.sdk.mode = 1, 0
                return super().arm(expected_path="verify")
            # Only mutate the virtual model. The normal handoff re-reads all
            # feedback and must see all axes and the gripper off before MOVE J.
            self.sdk.enabled = self.sdk.grip_on = False
            expected_path = "teach_hold"
        super().arm(expected_path=expected_path)

    def close(self):
        self.sdk.model.stop()
