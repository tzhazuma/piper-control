"""Offline controls and packet tests. No sockets, devices or SDK bus instances."""

import json
from dataclasses import replace
from pathlib import Path
import struct
import sys
import time
import types
import unittest
from unittest.mock import MagicMock, patch

from piper_control.controller import Controller, Simulator
from piper_control.hardware import DRIVERS, JOINTS, Feedback, Hardware
from piper_control.motion import Limits, Pose, Refused, plan
from piper_control.server import check_feedback, main

CFG = json.loads((Path(__file__).resolve().parents[1] / "config.json").read_text())
# Test bounded moves and SDK packets with a fixed fixture independent of site settings.
LIMITS = Limits(
    speed_percent=5,
    grip_max_mm=100,
    grip_effort=500,
    travel_mm=50,
    pitch_travel_deg=15,
    min_z_mm=10,
)
BASE = Pose(250, -20, 200, 0, 45, 0, 40)


class TestPlan(unittest.TestCase):
    def test_all_controls(self):
        for axis, plus, minus, sign in (
            (0, "forward", "back", -1),
            (1, "left", "right", 1),
            (2, "up", "down", 1),
            (4, "pitch_up", "pitch_down", 1),
        ):
            for size in (1, 2, 5) if axis == 4 else (10, 20, 50):
                with self.subTest(axis=axis, step=size):
                    goal = plan(BASE, plus, size, BASE, LIMITS, 145)
                    v = list(BASE.vector())
                    v[axis] += sign * size
                    self.assertEqual(goal, Pose(*v))
                    self.assertEqual(plan(goal, minus, size, BASE, LIMITS, 145), BASE)

    def test_translation_buttons_follow_top_camera(self):
        for action, axis, sign in (
            ("forward", 0, -1),
            ("back", 0, 1),
            ("left", 1, 1),
            ("right", 1, -1),
            ("up", 2, 1),
            ("down", 2, -1),
        ):
            with self.subTest(action=action):
                goal = plan(BASE, action, 10, BASE, LIMITS, 145)
                self.assertEqual(goal.vector()[axis], BASE.vector()[axis] + sign * 10)

    def test_step_ranges_and_types_refused(self):
        for size in (0, -1, 30.5, 31, 100.0, True, None, "10"):
            with self.assertRaisesRegex(Refused, "俯仰步长需在"):
                plan(BASE, "pitch_down", size, BASE, LIMITS, 145)
        for size in (0, -1, 201, True, None, "10"):
            with self.assertRaisesRegex(Refused, "平移步长需在"):
                plan(BASE, "up", size, BASE, LIMITS, 145)
        self.assertEqual(plan(BASE, "up", 37, BASE, LIMITS, 145).z, BASE.z + 37)
        self.assertEqual(plan(BASE, "pitch_down", 2.5, BASE, LIMITS, 145).pitch, BASE.pitch - 2.5)

    def test_pitch_total_and_calibration_still_checked(self):
        edge = replace(BASE, pitch=BASE.pitch + LIMITS.pitch_travel_deg)
        with self.assertRaisesRegex(Refused, "俯仰范围边界"):
            plan(edge, "pitch_up", 1, BASE, LIMITS, 145)
        with self.assertRaisesRegex(Refused, "工具偏移"):
            plan(BASE, "pitch_down", 1, BASE, LIMITS, None)

    def test_gripper_uses_configured_endpoints_only(self):
        for limit in (70, 100):
            limits = replace(LIMITS, grip_max_mm=limit)
            for step in (None, 1, 2, 5, 10, 20, 50):
                opened = plan(BASE, "open", step, BASE, limits, None)
                self.assertEqual(opened, replace(BASE, grip=limit))
                self.assertEqual(
                    plan(opened, "close", step, BASE, limits, None), replace(BASE, grip=0)
                )
                with self.assertRaises(Refused):
                    plan(opened, "open", step, BASE, limits, None)
                with self.assertRaises(Refused):
                    plan(replace(BASE, grip=0), "close", step, BASE, limits, None)

    def test_tool_and_pivot(self):
        for roll, yaw in [(0, 0), (33, 20), (-179, 170)]:
            flange = replace(BASE, roll=roll, yaw=yaw)
            tcp = flange.shift_tool(140)
            new = plan(tcp, "pitch_up", 5, tcp, LIMITS, 140)
            moved = new.shift_tool(-140)
            self.assertNotEqual(moved.vector()[:3], flange.vector()[:3])
            for a, b in zip(tcp.vector()[:3], moved.shift_tool(140).vector()[:3]):
                self.assertAlmostEqual(a, b)
        self.assertEqual(replace(BASE, pitch=0).shift_tool(100).z, 300)

    def test_limits(self):
        for args in [
            ("forward", True),
            ("forward", 0),
            ("forward", 201),
            ("arbitrary", 1),
            ("up", -1),
            ("up", 0),
            ("up", None),
            ("pitch_up", 31),
            (["open"], 1),
        ]:
            with self.assertRaises(Refused):
                plan(BASE, *args, BASE, LIMITS, None)
        with self.assertRaises(Refused):
            plan(replace(BASE, x=300), "back", 10, BASE, LIMITS, None)
        with self.assertRaises(Refused):
            plan(replace(BASE, z=11), "down", 10, None, LIMITS, None)
        with self.assertRaises(Refused):
            plan(replace(BASE, pitch=88), "pitch_up", 2, None, LIMITS, 145)
        with self.assertRaises(Refused):
            plan(replace(BASE, grip=100), "open", 5, BASE, LIMITS, None)
        self.assertEqual(plan(replace(BASE, grip=2), "close", 5, BASE, LIMITS, None).grip, 0)
        with self.assertRaises(ValueError):
            replace(LIMITS, speed_percent=101)


class TestController(unittest.TestCase):
    def setUp(self):
        self.d = Simulator(LIMITS)
        self.c = Controller(self.d, "sim", LIMITS)
        self.owner = object()
        self.cmd = dict(type="move", action="forward", step=10, rev=0)

    def test_incremental_grip_requests_are_rejected(self):
        for kind, action in (("move", "open"), ("grip", "close"), ("grip", "up")):
            with self.assertRaises(Refused):
                self.c.command(self.owner, dict(type=kind, action=action, step=1, rev=0))
        self.assertIsNone(self.d.goal)
        self.assertEqual(self.c.rev, 0)

    def test_busy_and_stale(self):
        self.c.command(self.owner, self.cmd)
        for client, rev in [(self.owner, 0), (self.owner, 1), (object(), 1)]:
            with self.assertRaises(Refused):
                self.c.command(client, dict(self.cmd, rev=rev))
        self.d.started -= 1
        self.c.tick()
        self.assertEqual(self.c.completed, 1)
        self.assertEqual(self.c.pose.x, 240)
        with self.assertRaises(Refused):
            self.c.command(self.owner, self.cmd)

    def test_disconnect_no_replay(self):
        self.c.command(self.owner, self.cmd)
        self.c.leave(object())
        self.assertEqual(self.d.stage, "moving")
        self.c.leave(self.owner)
        self.assertEqual(self.d.stage, "locked")
        self.c.tick()
        self.assertIsNone(self.d.goal)
        with self.assertRaises(Refused):
            self.c.command(object(), dict(self.cmd, rev=self.c.rev))

    def test_timeout_and_stop(self):
        self.c.command(self.owner, self.cmd)
        self.c.last_seen -= 2
        self.c.tick()
        self.assertEqual(self.d.stage, "locked")
        self.c.command(self.owner, dict(type="unlock", rev=self.c.rev))
        self.c.command(object(), dict(type="stop"))
        self.assertEqual(self.d.stage, "locked")
        self.assertIsNone(self.c.owner)

    def test_cli_default_no_hardware(self):
        with (
            patch.object(sys, "argv", ["piper_control"]),
            patch("piper_control.hardware.Hardware") as hw,
            patch("piper_control.server.devices") as cameras,
            patch("piper_control.server.web.run_app") as run,
        ):
            main()
            hw.assert_not_called()
            cameras.assert_not_called()
            self.assertEqual(run.call_args.kwargs["host"], "127.0.0.1")

    def test_live_needs_explicit_port(self):
        with (
            patch.object(
                sys, "argv", ["piper_control", "--mode", "live", "--arm", "a", "--cameras"]
            ),
            patch("piper_control.hardware.Hardware") as hw,
            patch("sys.stderr"),
            self.assertRaises(SystemExit),
        ):
            try:
                main()
            finally:
                hw.assert_not_called()


def frame(key, data, stamp=None):
    return types.SimpleNamespace(
        arbitration_id=key,
        data=data,
        is_error_frame=False,
        is_extended_id=False,
        is_remote_frame=False,
        timestamp=stamp or time.time(),
    )


def synth(
    feedback,
    pose=BASE,
    enabled=False,
    ctrl=0,
    mode=0,
    status=0,
    motion=0,
    stamp=None,
    *,
    grip_on=True,
    grip_effort=0,
    teach=0,
):
    stamp = stamp or time.time()
    feedback.accept(frame(0x2A1, bytes([ctrl, status, mode, teach, motion, 0, 0, 0]), stamp))
    for n in range(3):
        values = pose.vector()[2 * n : 2 * n + 2]
        feedback.accept(
            frame(0x2A2 + n, struct.pack(">ii", *(round(v * 1000) for v in values)), stamp)
        )
    feedback.accept(
        frame(0x2A8, struct.pack(">ihBB", round(pose.grip * 1000), grip_effort, 64 * grip_on, 0), stamp)
    )
    for key in DRIVERS:
        feedback.accept(frame(key, bytes([0] * 5 + [64 * enabled, 0, 0]), stamp))


JOINT_HOLD = (1200, 22000, -35000, -2700, 16000, 5000)


def entry_sample(feedback, *, initial=False, joints=JOINT_HOLD, grip_on=False, **kwargs):
    """Three fresh joint frames plus flange, arm, gripper and driver feedback."""
    stamp = time.time()
    synth(feedback, stamp=stamp, grip_on=grip_on, **kwargs)
    for t in range(70 if initial else 0, -1, -1):
        for i, key in enumerate(JOINTS):
            feedback.accept(
                frame(key, struct.pack(">ii", *joints[2 * i : 2 * i + 2]), stamp - t * 0.005)
            )


def enter_joint_mode(driver, **initial):
    driver.arm(expected_path="joint_hold")
    for _ in range(5):
        entry_sample(driver.feedback, **initial)
        driver.poll()


def stopped_feedback(feedback, *, grip=-2.0, moving_joint=False, teach=2, mode=1):
    """Recorded controller flags with a synthetic history, not a device connection."""
    now = time.time()
    synth(feedback, replace(BASE, grip=grip), enabled=True, ctrl=2, mode=mode, stamp=now)
    feedback.accept(frame(0x2A1, bytes([2, 0, mode, teach, 0, 0, 0, 0]), now))
    for n in range(71):
        for key in JOINTS:
            joint = 500 if moving_joint and n == 55 and key == 0x2A7 else 0
            feedback.accept(frame(key, struct.pack(">ii", 0, joint), now - (70 - n) * 0.005))


class TestFeedback(unittest.TestCase):
    def setUp(self):
        self.f = Feedback()
        synth(self.f)

    def test_parse(self):
        self.assertEqual(self.f.read().flange, BASE)
        self.assertFalse(any(self.f.read().enabled))

    def test_stationary_window_covers_300_ms_at_high_feedback_rates(self):
        now = time.time()
        for hz in (200, 500, 1000):
            with self.subTest(hz=hz):
                f = Feedback()
                for i in range(hz + 1):
                    for key in JOINTS:
                        f.accept(frame(key, bytes(8), now - (hz - i) / hz))
                f.require_stationary_joints()
                for history in f.joints.values():
                    self.assertLessEqual(history[0][0], now - 0.3)
                    self.assertGreater(history[1][0], now - 0.3)

    def test_high_rate_does_not_hide_recent_motion_or_a_gap(self):
        now = time.time()
        for i in range(400, -1, -1):
            for key in JOINTS:
                # 250 ms ago would fall outside a fixed 150-sample buffer.
                angle = 101 if i == 250 and key == JOINTS[0] else 0
                self.f.accept(frame(key, struct.pack(">ii", angle, 0), now - i / 1000))
        with self.assertRaisesRegex(Refused, "仍在移动"):
            self.f.require_stationary_joints()
        with patch("piper_control.hardware.time.time", return_value=now + 0.06):
            for key in JOINTS:
                self.f.accept(frame(key, bytes(8), now + 0.06))
            with self.assertRaisesRegex(Refused, "连续 300 ms"):
                self.f.require_stationary_joints()

    def test_dropped_or_malformed(self):
        for key in [0x2A1, 0x2A2, 0x2A3, 0x2A4, 0x2A8, 0x261, 0x266]:
            synth(self.f)
            self.f.accept(frame(key, b""))
            with self.assertRaises(Refused):
                self.f.read()
            synth(self.f)
            self.f.accept(frame(key, bytes(8), time.time() - 1))
            with self.assertRaises(Refused):
                self.f.read()

    def test_conflict_latched_and_fault(self):
        synth(self.f, status=3)
        with self.assertRaises(Refused):
            self.f.read()
        self.f.accept(frame(0x155, bytes(8)))
        synth(self.f)
        with self.assertRaises(Refused):
            self.f.read()

    def test_stopped_teaching_does_not_mask_fault_or_motion(self):
        for status, error, motion in ((1, 0, 0), (4, 0, 0), (0, 1, 0), (0, 0, 1)):
            stopped_feedback(self.f, mode=0)
            self.f.accept(frame(0x2A1, struct.pack(">6BH", 2, status, 0, 2, motion, 0, error)))
            with self.assertRaises(Refused):
                self.f.read()


class TestDriver(unittest.TestCase):
    def driver(self, live, tool_z_mm=None):
        sdk = MagicMock()
        bus = sdk.GetCanBus.return_value
        bus.SendCanMessage.return_value = bus.CAN_STATUS.SEND_MESSAGE_SUCCESS
        with (
            patch("piper_sdk.C_PiperInterface_V2", return_value=sdk),
            patch("piper_control.hardware.verify_usb"),
            patch("os.open", return_value=100),
            patch("fcntl.flock"),
        ):
            d = Hardware(dict(CFG["arms"]["a"], tool_z_mm=tool_z_mm), LIMITS, live)
        sdk.ConnectPort.assert_called_once_with(piper_init=False)
        entry_sample(d.feedback, initial=True)
        return d, sdk

    def ready(self):
        d, sdk = self.driver(True)
        enter_joint_mode(d)
        self.assertEqual(d.stage, "joint_mode")
        sdk.EnableArm.assert_not_called()
        sdk.GripperCtrl.assert_not_called()
        sdk.EndPoseCtrl.assert_not_called()
        entry_sample(d.feedback, ctrl=1, mode=1)
        d.poll()
        self.assertEqual(d.stage, "pose_mode")
        sdk.EnableArm.assert_not_called()
        entry_sample(d.feedback, ctrl=1, mode=0)
        d.poll()
        self.assertEqual(d.stage, "prepared")
        sdk.EnableArm.assert_not_called()
        entry_sample(d.feedback, ctrl=1, mode=0)
        d.activate()
        sdk.EnableArm.assert_called_once_with(7)
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
        d.poll()
        self.assertEqual(d.stage, "ready")
        return d, sdk

    def test_locked_readiness_checks_tool_pose_without_transmitting(self):
        for live in (False, True):
            d, sdk = self.driver(live, tool_z_mm=145)
            raw, pose = d.check_unlock()
            self.assertEqual(raw.flange, BASE)
            self.assertEqual(pose, BASE.shift_tool(145))
            self.assertEqual(d.poll(), pose)
            self.assertEqual(d.stage, "locked")
            self.assertIsNone(d.anchor)
            synth(d.feedback, ctrl=1, enabled=True, mode=1)
            self.assertEqual(d.check_unlock()[0].mode, 1)
            self.assertEqual(d.entry_path, "powered_joint")
            self.assertEqual(d.poll(), pose)
            sdk.EnableArm.assert_not_called()
            sdk.MotionCtrl_2.assert_not_called()
            sdk.EndPoseCtrl.assert_not_called()
            sdk.GripperCtrl.assert_not_called()

    def test_stopped_feedback_is_not_permission_to_send(self):
        for closed in (-3, -2, -1.1, -0.2, 0):
            d, sdk = self.driver(False, tool_z_mm=145)
            stopped_feedback(d.feedback, grip=closed)
            read, pose = d.sample()
            self.assertEqual(read.flange.grip, closed)
            self.assertEqual(pose.grip, 0)
            self.assertEqual(d.raw_grip, closed)
            self.assertEqual(read.control, 2)
            self.assertEqual(d.stage, "locked")
            with self.assertRaises(Refused):
                d.arm()
            sdk.MotionCtrl_1.assert_not_called()
            sdk.MotionCtrl_2.assert_not_called()
            sdk.EndPoseCtrl.assert_not_called()
            sdk.EnableArm.assert_not_called()
            sdk.GripperCtrl.assert_not_called()

    def test_takeover_refuses_active_teaching_motion_missing_samples_and_bad_zero(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        for options in (dict(teach=1), dict(teach=3), dict(moving_joint=True), dict(grip=-3.001)):
            stopped_feedback(d.feedback, **options)
            with self.assertRaises(Refused):
                d.arm()
        stopped_feedback(d.feedback)
        d.feedback.joints[0x2A5].clear()
        with self.assertRaises(Refused):
            d.arm()
        with self.assertRaises(Refused):
            d._grip(-0.2)
        sdk.MotionCtrl_1.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()
        sdk.EndPoseCtrl.assert_not_called()
        sdk.EnableArm.assert_not_called()
        sdk.GripperCtrl.assert_not_called()

    def test_teaching_requires_matching_entry_path_before_sending(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        stopped_feedback(d.feedback)
        c = Controller(d, "live", LIMITS)
        c.tick()
        self.assertEqual(c.error, "")
        self.assertEqual(c.state(object())["entryPath"], "powered_teach")
        with self.assertRaises(Refused):
            c.command(object(), dict(type="unlock", confirm="ENABLE", rev=0))
        self.assertEqual(d.stage, "locked")
        sdk.MotionCtrl_1.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()
        sdk.EndPoseCtrl.assert_not_called()
        sdk.EnableArm.assert_not_called()
        sdk.GripperCtrl.assert_not_called()
        sdk.EmergencyStop.assert_not_called()
        sdk.ResetPiper.assert_not_called()

    def test_stopped_teaching_pose_visible_and_requires_explicit_powered_takeover(self):
        for mode, grip in ((0, -1.1), (0, 0.5), (1, -2.0)):
            d, sdk = self.driver(True, tool_z_mm=145)
            stopped_feedback(d.feedback, mode=mode, grip=grip)
            c = Controller(d, "live", LIMITS)
            client = object()
            c.tick()
            state = c.state(client)
            self.assertEqual(state["entryPath"], "powered_teach")
            self.assertEqual(state["stage"], "locked")
            self.assertEqual(state["pose"][6], max(0, grip))
            self.assertEqual(state["rawGrip"], grip)
            self.assertEqual(state["error"], "")
            self.assertNotIn("控制器异常", state["error"])
            for kind in ("unlock", "move", "grip"):
                with self.assertRaises(Refused):
                    c.command(client, dict(type=kind, confirm="ENABLE", rev=c.rev))
            for call in (
                sdk.EnableArm,
                sdk.EndPoseCtrl,
                sdk.MotionCtrl_1,
                sdk.MotionCtrl_2,
                sdk.GripperCtrl,
            ):
                call.assert_not_called()
            # A later fault starts an automatic reset instead of surfacing an error.
            synth(d.feedback, status=4)
            c.tick()
            self.assertIsNone(c.pose)
            self.assertIsNone(c.manual_mode)
            self.assertEqual(c.error, "")
            self.assertIn("自动复位", c.message)

    def test_teaching_reentry_locks_active_control(self):
        d, sdk = self.ready()
        c = Controller(d, "live", LIMITS)
        sdk.reset_mock()
        stopped_feedback(d.feedback, mode=0)
        with self.assertLogs(level="WARNING"):
            c.tick()
        self.assertEqual(d.stage, "locked")
        c.tick()
        self.assertEqual(c.state(object())["entryPath"], "powered_teach")
        self.assertEqual(c.error, "")
        sdk.EndPoseCtrl.assert_not_called()
        sdk.GripperCtrl.assert_not_called()

    def test_manual_reset_samples_are_visible_without_ownership_or_writes(self):
        samples = (
            ((350, -6307, -2682, 1241, 19098, 0), -1.1, "J2=-6.307°"),
            ((-924, 1281, -2223, -3049, 21114, -2786), -0.7, ""),
        )
        for live in (True, False):
            for joints, grip, warning in samples:
                d, sdk = self.driver(live)
                c = Controller(d, "live" if live else "observe", LIMITS)
                sdk.reset_mock()
                entry_sample(
                    d.feedback,
                    initial=True,
                    joints=joints,
                    ctrl=2,
                    teach=2,
                    mode=0,
                    enabled=True,
                    grip_on=True,
                    pose=replace(BASE, grip=grip),
                )
                c.tick()
                state = c.state(object())
                self.assertEqual(state["error"], "")
                self.assertEqual(state["rawGrip"], grip)
                self.assertEqual(state["pose"][6], 0)
                if warning:
                    self.assertEqual(state["manualMode"], "teaching")
                    self.assertIn(warning, state["jointIssue"])
                    self.assertIsNone(state["entryPath"])
                else:
                    self.assertIsNone(state["manualMode"])
                    self.assertEqual(state["jointIssue"], "")
                    self.assertEqual(state["entryPath"], "powered_teach" if live else None)
                with self.assertRaises(Refused):
                    c.command(
                        object(),
                        dict(type="unlock", confirm="ENABLE", entryPath="teach_hold", rev=c.rev),
                    )
                self.assertFalse(sdk.mock_calls)

    def test_out_of_bounds_joint_readback_does_not_pass_web_preflight(self):
        d, sdk = self.driver(False)
        c = Controller(d, "observe", LIMITS)
        sdk.reset_mock()
        entry_sample(
            d.feedback,
            initial=True,
            joints=(350, -6307, -2682, 1241, 19098, 0),
            ctrl=2,
            teach=2,
            mode=0,
            enabled=True,
            grip_on=True,
        )
        with (
            patch("builtins.print") as output,
            patch("time.monotonic", side_effect=[0, 0, 5]),
            patch("time.sleep"),
        ):
            self.assertFalse(check_feedback({"a": c}))
        self.assertIn("现场已使能，网页只读", output.call_args.args[0])
        self.assertNotIn("控制器异常", output.call_args.args[0])
        self.assertFalse(sdk.mock_calls)

    def test_manual_reset_invalidates_previous_confirmation_and_requires_reverification(self):
        d, sdk = self.driver(True)
        c, user = Controller(d, "live", LIMITS), object()
        sdk.reset_mock()
        entry_sample(d.feedback, initial=True, ctrl=1, mode=0, enabled=True)
        c.tick()
        self.assertFalse(c.state(user)["hasManualReference"])
        old = dict(type="unlock", confirm="ENABLE", entryPath="verify", rev=c.rev)
        c.command(user, old)
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
        c.tick()
        self.assertEqual(d.stage, "ready")
        for ctrl, mode, expected in [(2, 1, "powered_teach"), (1, 1, "powered_joint")]:
            entry_sample(d.feedback, ctrl=ctrl, teach=2, mode=mode, enabled=True)
            if d.stage != "locked":
                with self.assertLogs(level="WARNING"):
                    c.tick()
            else:
                c.tick()
            self.assertEqual(d.stage, "locked")
            self.assertIsNone(c.owner)
            c.tick()
            self.assertEqual(c.state(user)["entryPath"], expected)
            self.assertEqual(c.error, "")
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
        c.tick()
        self.assertEqual(c.state(user)["entryPath"], "verify")
        self.assertTrue(c.state(user)["hasManualReference"])
        with self.assertRaisesRegex(Refused, "界面已更新"):
            c.command(user, old)
        c.command(user, dict(old, rev=c.rev))
        self.assertEqual(d.stage, "verify")
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
        c.tick()
        self.assertEqual(d.stage, "ready")
        self.assertFalse(c.state(user)["hasManualReference"])
        self.assertFalse(sdk.mock_calls)

    def test_powered_rejoin_checks_measured_position_and_gripper_before_confirmation(self):
        for change, warning in (
            (dict(joints=(1200, 22500, -35000, -2700, 16000, 5000)), "位置变化"),
            (dict(joints=(1200, -307, -35000, -2700, 16000, 5000)), "J2=-0.307"),
            (dict(pose=replace(BASE, z=205)), "位置变化"),
            (dict(pose=replace(BASE, pitch=47)), "位置变化"),
            (dict(grip_on=False), "夹爪状态变化"),
        ):
            with self.subTest(change=change):
                d, sdk = self.driver(True)
                c = Controller(d, "live", LIMITS)
                sdk.reset_mock()
                entry_sample(d.feedback, initial=True, ctrl=2, teach=2, enabled=True, grip_on=True)
                c.tick()
                self.assertEqual(c.state(object())["entryPath"], "powered_teach")
                fresh = dict(initial=True, ctrl=1, mode=0, enabled=True, grip_on=True)
                entry_sample(d.feedback, **(fresh | change))
                c.tick()
                self.assertIn(warning, c.error)
                self.assertIsNone(c.state(object())["entryPath"])
                self.assertEqual(d.stage, "locked")
                self.assertFalse(sdk.mock_calls)

    def test_controller_fault_starts_automatic_reset(self):
        d, sdk = self.driver(True)
        c = Controller(d, "live", LIMITS)
        sdk.reset_mock()
        entry_sample(d.feedback, initial=True, ctrl=2, teach=2, enabled=True, grip_on=True)
        c.tick()
        fresh = dict(initial=True, ctrl=1, mode=0, enabled=True, grip_on=True)
        entry_sample(d.feedback, **(fresh | dict(status=4)))
        c.tick()
        self.assertEqual(c.error, "")
        self.assertIn("自动复位", c.message)
        self.assertEqual(d.recovery, "joint")
        sdk.MotionCtrl_2.assert_called_once_with(1, 1, 1, 0)
        sdk.JointCtrl.assert_called_once()

    def test_powered_stopped_teaching_and_move_j_takeover_to_ready(self):
        for initial, path in (
            (dict(ctrl=2, teach=2, mode=0, enabled=True, grip_on=True), "powered_teach"),
            (dict(ctrl=1, teach=0, mode=1, enabled=True, grip_on=True), "powered_joint"),
        ):
            d, sdk = self.driver(True, tool_z_mm=145)
            entry_sample(d.feedback, initial=True, pose=replace(BASE, grip=-1.1), **initial)
            c = Controller(d, "live", LIMITS)
            operator = object()
            c.tick()
            self.assertEqual(c.state(operator)["entryPath"], path)
            c.command(operator, dict(type="unlock", confirm="ENABLE", entryPath=path, rev=c.rev))
            self.assertEqual(d.stage, "joint_hold")
            for _ in range(5):
                entry_sample(d.feedback, pose=replace(BASE, grip=-1.1), **initial)
                c.tick()
            if path == "powered_teach":
                self.assertEqual(d.stage, "end_teach")
                sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)
                entry_sample(d.feedback, pose=replace(BASE, grip=-1.1), **initial)
                c.tick()
            self.assertEqual(d.stage, "joint_mode")
            entry_sample(
                d.feedback, pose=replace(BASE, grip=-1.1), ctrl=1, mode=1, enabled=True, grip_on=True
            )
            c.tick()
            self.assertEqual(d.stage, "pose_mode")
            for _ in range(2):
                entry_sample(
                    d.feedback,
                    pose=replace(BASE, grip=-1.1),
                    ctrl=1,
                    mode=0,
                    enabled=True,
                    grip_on=True,
                )
                c.tick()
            self.assertEqual(d.stage, "ready")
            sdk.EnableArm.assert_not_called()
            sdk.GripperCtrl.assert_not_called()
            # Full-open gripper with -1.1 mm zero offset reaches 98.9 mm cleanly.
            c.command(operator, dict(type="grip", action="open", rev=c.rev))
            t0 = time.time()
            with patch("piper_control.hardware.time.time", return_value=t0 + 0.01):
                entry_sample(
                    d.feedback,
                    pose=replace(BASE, grip=98.9),
                    ctrl=1,
                    mode=0,
                    enabled=True,
                    grip_on=True,
                )
                c.tick()
            self.assertEqual(d.stage, "moving")
            with patch("piper_control.hardware.time.time", return_value=t0 + 0.16):
                entry_sample(
                    d.feedback,
                    pose=replace(BASE, grip=98.9),
                    ctrl=1,
                    mode=0,
                    enabled=True,
                    grip_on=True,
                )
                c.tick()
            self.assertEqual(d.stage, "ready")
            self.assertEqual(c.completed, 1)

    def test_manual_not_reported_for_partial_enable_motion_or_missing_feedback(self):
        d, sdk = self.driver(True)
        c = Controller(d, "live", LIMITS)
        sdk.reset_mock()
        for problem in ("partial", "moving", "missing"):
            stopped_feedback(d.feedback, moving_joint=problem == "moving")
            if problem == "partial":
                d.feedback.accept(frame(DRIVERS[0], bytes(8)))
            if problem == "missing":
                d.feedback.joints[JOINTS[2]].clear()
            c.tick()
            self.assertTrue(c.error)
            self.assertIsNone(c.manual_mode)
            self.assertIsNone(c.state(object())["entryPath"])
        self.assertFalse(sdk.mock_calls)

    def test_rejoin_requires_still_axes(self):
        d, sdk = self.driver(True)
        for moving in (True, False):
            stopped_feedback(d.feedback, moving_joint=moving)
            synth(d.feedback, ctrl=1, mode=0, enabled=True)
            if not moving:
                d.feedback.joints[0x2A5].clear()
            with self.assertRaisesRegex(Refused, "关节仍在移动|等待六轴"):
                d.arm(expected_path="verify")
        sdk.EndPoseCtrl.assert_not_called()

    def test_rejoin_holding_mode_checks_fresh_feedback_without_commands(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        stopped_feedback(d.feedback)
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True, grip_on=True, initial=True)
        d.arm(expected_path="verify")
        d.poll()
        self.assertEqual(d.stage, "verify")
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True, grip_on=True)
        d.poll()
        self.assertEqual(d.stage, "ready")
        sdk.EndPoseCtrl.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()
        sdk.MotionCtrl_1.assert_not_called()
        sdk.EnableArm.assert_not_called()
        sdk.GripperCtrl.assert_not_called()

    def test_uncommanded_gripper_movement_interrupts_takeover(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        stopped_feedback(d.feedback, grip=-1.1)
        synth(d.feedback, replace(BASE, grip=-1.1), ctrl=1, mode=0, enabled=True)
        d.arm(expected_path="verify")
        synth(d.feedback, replace(BASE, grip=99.6), ctrl=1, mode=0, enabled=True)
        with self.assertRaisesRegex(Refused, "接管期间夹爪状态变化"):
            d.poll()
        sdk.GripperCtrl.assert_not_called()
        sdk.EnableArm.assert_not_called()

    def test_status_four_is_not_auto_cleared(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        synth(d.feedback, ctrl=1, mode=0, status=4, enabled=True)
        with self.assertRaisesRegex(Refused, "目标角度超限"):
            d.check_unlock()
        with self.assertRaises(Refused):
            d.arm()
        sdk.EndPoseCtrl.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()
        sdk.MotionCtrl_1.assert_not_called()
        sdk.ResetPiper.assert_not_called()

    def test_observe_cannot_send(self):
        d, sdk = self.driver(False)
        self.assertEqual(d.poll(), BASE)
        with self.assertRaises(Refused):
            d.arm()
        with self.assertRaises(Refused):
            d._grip(15)
        self.assertFalse(d.stop())
        sdk.EndPoseCtrl.assert_not_called()
        sdk.GripperCtrl.assert_not_called()
        sdk.EnableArm.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()

    def test_pose_grip_and_completion(self):
        d, sdk = self.ready()
        goal = replace(BASE, x=255)
        d.move(goal, False, BASE)
        sdk.MotionCtrl_2.assert_called_with(1, 0, 5, 0)
        sdk.EndPoseCtrl.assert_called_with(255000, -20000, 200000, 0, 45000, 0)
        sdk.GripperCtrl.assert_not_called()
        synth(d.feedback, goal, True, 1, motion=1)
        d.poll()
        self.assertEqual(d.stage, "moving")
        synth(d.feedback, goal, True, 1)
        d.poll()
        time.sleep(0.09)
        synth(d.feedback, goal, True, 1)
        d.poll()
        self.assertEqual(d.stage, "ready")
        sdk.EndPoseCtrl.reset_mock()
        d.move(replace(goal, grip=35), True, goal)
        sdk.GripperCtrl.assert_called_once_with(35000, 500, 1, 0)
        sdk.EndPoseCtrl.assert_not_called()
        d.stop()
        sdk.GripperCtrl.assert_called_with(40000, 500, 1, 0)
        self.assertEqual(d.stage, "locked")

    def test_single_grip_target_and_interrupted_close(self):
        for action, raw in (("open", 100000), ("close", 0)):
            d, sdk = self.ready()
            ctrl = Controller(d, "live", LIMITS)
            owner = object()
            ctrl.owner = owner
            ctrl.last_seen = ctrl.last_action = time.monotonic()
            sdk.reset_mock()
            ctrl.command(owner, dict(type="grip", action=action, rev=0))
            sdk.GripperCtrl.assert_called_once_with(raw, 500, 1, 0)
            sdk.EndPoseCtrl.assert_not_called()
            # Contact or an unresponsive gripper is not arrival.
            synth(d.feedback, BASE, True, 1)
            d.deadline = 0
            with self.assertLogs(level="WARNING"):
                ctrl.tick()
            self.assertEqual(d.stage, "locked")
            self.assertEqual(ctrl.completed, 0)
            sdk.GripperCtrl.assert_called_with(40000, 500, 1, 0)

    def start_loaded_lift(self):
        d, sdk = self.ready()
        c, owner = Controller(d, "live", LIMITS), object()
        c.owner = owner
        c.last_seen = c.last_action = time.monotonic()
        sdk.reset_mock()
        c.command(owner, dict(type="grip", action="close", rev=c.rev))
        t0 = d.sent
        for dt in (0.025, 0.15, 0.30):
            with patch("time.time", return_value=t0 + dt):
                synth(d.feedback, replace(BASE, grip=10), True, 1, grip_effort=-520)
                c.tick()
        self.assertEqual(c.completed, 1)
        sdk.GripperCtrl.assert_called_once_with(0, 500, 1, 0)
        with patch("time.time", return_value=t0 + 0.31):
            c.command(owner, dict(type="move", action="up", step=20, rev=c.rev))
        self.assertEqual(d.stage, "moving")
        sdk.reset_mock()
        return c, sdk, d.sent

    def test_lift_allows_further_compression_after_contact(self):
        c, sdk, start = self.start_loaded_lift()
        for dt, height, width in ((0.025, 210, 6.7), (0.10, 220, 6.4), (0.20, 220, 6.4)):
            with patch("time.time", return_value=start + dt):
                pose = replace(BASE, z=height, grip=width)
                synth(c.driver.feedback, pose, True, 1, motion=int(height < 220), grip_effort=-528)
                c.tick()
                self.assertFalse(c.error)
        self.assertEqual(c.driver.stage, "ready")
        self.assertEqual(c.completed, 2)
        self.assertFalse(sdk.mock_calls)

    def test_unexpected_reopening_locks_but_does_not_block_arm_hold(self):
        c, sdk, start = self.start_loaded_lift()
        for dt, width in ((0.025, 6.4), (0.05, 8.0), (0.075, 9.8)):
            with patch("time.time", return_value=start + dt):
                pose = replace(BASE, z=210, grip=width)
                synth(c.driver.feedback, pose, True, 1, motion=1, grip_effort=-528)
                if width == 9.8:
                    with self.assertLogs(level="WARNING"):
                        c.tick()
                else:
                    c.tick()
                    self.assertEqual(c.driver.stage, "moving")
        self.assertEqual(c.driver.stage, "locked")
        self.assertIn("意外张开", c.error)
        self.assertIn("已请求原位保持", c.message)
        self.assertNotIn("无法确认保持", c.message)
        sdk.EndPoseCtrl.assert_called_once_with(250000, -20000, 210000, 0, 45000, 0)
        sdk.GripperCtrl.assert_not_called()

    def test_loss_of_enable_or_full_closure_during_lift_locks(self):
        for width, enabled in ((6.4, False), (0.1, True)):
            with self.subTest(width=width, grip_on=enabled):
                c, sdk, start = self.start_loaded_lift()
                with patch("time.time", return_value=start + 0.025):
                    pose = replace(BASE, z=210, grip=width)
                    synth(c.driver.feedback, pose, True, 1, motion=1, grip_on=enabled)
                    with self.assertLogs(level="WARNING"):
                        c.tick()
                self.assertEqual(c.driver.stage, "locked")
                self.assertIn("夹持中", c.error)
                sdk.EndPoseCtrl.assert_called_once()
                sdk.GripperCtrl.assert_not_called()

    def test_stop_during_lift_does_not_send_gripper_command(self):
        c, sdk, start = self.start_loaded_lift()
        with patch("time.time", return_value=start + 0.025):
            synth(c.driver.feedback, replace(BASE, z=215, grip=6.7), True, 1, motion=1)
            c.command(c.owner, dict(type="stop"))
        self.assertEqual(c.driver.stage, "locked")
        sdk.EndPoseCtrl.assert_called_once_with(250000, -20000, 215000, 0, 45000, 0)
        sdk.GripperCtrl.assert_not_called()

    def test_disabled_stopped_teaching_to_pose_control_with_fresh_samples(self):
        for mode in (0, 1):
            d, sdk = self.driver(True, tool_z_mm=145)
            initial = dict(ctrl=2, teach=2, mode=mode)
            entry_sample(d.feedback, initial=True, **initial)
            c = Controller(d, "live", LIMITS)
            operator = object()
            c.tick()
            self.assertEqual(c.state(operator)["entryPath"], "teach_hold")
            with self.assertRaisesRegex(Refused, "接管方式"):
                c.command(
                    operator, dict(type="unlock", confirm="ENABLE", rev=c.rev, entryPath="verify")
                )
            sdk.JointCtrl.assert_not_called()
            c.command(
                operator, dict(type="unlock", confirm="ENABLE", rev=c.rev, entryPath="teach_hold")
            )
            self.assertEqual(d.stage, "joint_hold")
            for _ in range(5):
                entry_sample(d.feedback, **initial)
                c.tick()
            self.assertEqual(d.stage, "end_teach")
            self.assertEqual(sdk.JointCtrl.call_count, 5)
            sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)
            sdk.MotionCtrl_2.assert_not_called()
            c.tick()
            sdk.MotionCtrl_2.assert_not_called()
            entry_sample(d.feedback, **initial)
            c.tick()
            self.assertEqual(d.stage, "joint_mode")
            self.assertEqual(sdk.JointCtrl.call_count, 6)
            self.assertTrue(all(call.args == JOINT_HOLD for call in sdk.JointCtrl.call_args_list))
            sdk.MotionCtrl_2.assert_called_once_with(1, 1, 1, 0)
            # The previous stopped-teaching frame is not a joint mode acknowledgement.
            entry_sample(d.feedback, **initial)
            c.tick()
            sdk.EndPoseCtrl.assert_not_called()
            latest = replace(BASE, x=250.05)
            entry_sample(d.feedback, ctrl=1, mode=1, pose=latest)
            c.tick()
            self.assertEqual(d.stage, "pose_mode")
            sdk.EndPoseCtrl.assert_called_with(250050, -20000, 200000, 0, 45000, 0)
            sdk.MotionCtrl_2.assert_called_with(1, 0, 1, 0)
            entry_sample(d.feedback, ctrl=1, mode=1)
            c.tick()
            sdk.EnableArm.assert_not_called()
            entry_sample(d.feedback, ctrl=1, mode=0)
            c.tick()
            self.assertEqual(d.stage, "prepared")
            entry_sample(d.feedback, ctrl=1, mode=0)
            c.tick()
            other = object()
            with self.assertRaises(Refused):
                c.command(other, dict(type="activate", confirm="POWER", rev=c.rev))
            with self.assertRaises(Refused):
                c.command(operator, dict(type="activate", confirm="ENABLE", rev=c.rev))
            with self.assertRaises(Refused):
                c.command(operator, dict(type="move", action="up", step=10, rev=c.rev))
            sdk.EnableArm.assert_not_called()
            c.command(operator, dict(type="activate", confirm="POWER", rev=c.rev))
            self.assertEqual(d.stage, "enabling")
            sdk.EnableArm.assert_called_once_with(7)
            entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
            c.tick()
            self.assertEqual(d.stage, "ready")
            sdk.MotionCtrl_1.assert_called_once_with(0, 0, 2)
            sdk.GripperCtrl.assert_not_called()
            sdk.ResetPiper.assert_not_called()
            sdk.reset_mock()
            c.command(operator, dict(type="move", rev=c.rev, action="forward", step=10))
            sdk.JointCtrl.assert_not_called()
            sdk.EndPoseCtrl.assert_called_once_with(240000, -20000, 200000, 0, 45000, 0)
            sdk.MotionCtrl_2.assert_called_once_with(1, 0, 5, 0)

    def test_powered_teaching_can_recover_after_external_release_at_500_hz(self):
        d, sdk = self.driver(True)
        c = Controller(d, "live", LIMITS)
        client = object()
        stopped_feedback(d.feedback)
        c.tick()
        self.assertEqual(c.state(client)["entryPath"], "powered_teach")
        with self.assertRaises(Refused):
            c.command(
                client, dict(type="unlock", confirm="ENABLE", entryPath="exit_teaching", rev=c.rev)
            )
        sdk.JointCtrl.assert_not_called()
        sdk.DisableArm.assert_not_called()
        sdk.ResetPiper.assert_not_called()
        # Only fresh external feedback can clear the live teaching interlock.
        now = time.time()
        synth(d.feedback, ctrl=2, teach=2, grip_on=False, stamp=now)
        for i in range(250, -1, -1):
            for key in JOINTS:
                d.feedback.accept(frame(key, bytes(8), now - i / 500))
        c.tick()
        self.assertIsNone(c.manual_mode)
        self.assertEqual(c.state(client)["entryPath"], "teach_hold")
        sdk.JointCtrl.assert_not_called()
        c.command(client, dict(type="unlock", confirm="ENABLE", entryPath="teach_hold", rev=c.rev))
        sdk.JointCtrl.assert_called_once_with(0, 0, 0, 0, 0, 0)
        sdk.EnableArm.assert_not_called()

    def test_disabled_teaching_requires_complete_stop_and_unpowered_gripper(self):
        for bad in (
            dict(teach=1),
            dict(teach=3),
            dict(teach=2, grip_on=True),
            dict(teach=2, enabled=True),
            dict(teach=2, motion=1),
        ):
            d, sdk = self.driver(True)
            entry_sample(d.feedback, initial=True, ctrl=2, **bad)
            with self.assertRaises(Refused):
                d.arm(expected_path="teach_hold")
            self.assertEqual(d.stage, "locked")
            sdk.JointCtrl.assert_not_called()
            sdk.MotionCtrl_2.assert_not_called()
            sdk.EnableArm.assert_not_called()

    def test_end_teach_requires_stable_unpowered_feedback_before_and_after(self):
        for before_end in (True, False):
            for change in (
                dict(enabled=True),
                dict(grip_on=True),
                dict(teach=1),
                dict(motion=1),
                dict(pose=replace(BASE, grip=44)),
            ):
                d, sdk = self.driver(True)
                initial = dict(ctrl=2, teach=2, mode=0)
                entry_sample(d.feedback, initial=True, **initial)
                d.arm(expected_path="teach_hold")
                for _ in range(4 if before_end else 5):
                    entry_sample(d.feedback, **initial)
                    d.poll()
                entry_sample(d.feedback, **(initial | change))
                with self.assertRaises(Refused):
                    d.poll()
                self.assertEqual(sdk.MotionCtrl_1.call_count, 0 if before_end else 1)
                sdk.MotionCtrl_2.assert_not_called()
                sdk.EnableArm.assert_not_called()
                sdk.EndPoseCtrl.assert_not_called()
                sdk.GripperCtrl.assert_not_called()

    def test_controller_fault_during_end_teach_starts_automatic_reset(self):
        d, sdk = self.driver(True)
        initial = dict(ctrl=2, teach=2, mode=0)
        entry_sample(d.feedback, initial=True, **initial)
        d.arm(expected_path="teach_hold")
        for _ in range(5):
            entry_sample(d.feedback, **initial)
            d.poll()
        sdk.reset_mock()
        entry_sample(d.feedback, **(initial | dict(status=4)))
        self.assertIsNone(d.poll())
        self.assertEqual(d.recovery, "joint")
        sdk.MotionCtrl_2.assert_called_once_with(1, 1, 1, 0)
        sdk.JointCtrl.assert_called_once()

    def test_rejoin_never_silently_becomes_fresh_takeover(self):
        d, sdk = self.driver(True)
        entry_sample(d.feedback, ctrl=1, mode=0, enabled=True)
        d.check_unlock()
        self.assertEqual(d.entry_path, "verify")
        entry_sample(d.feedback, ctrl=0, mode=0, enabled=False)
        with self.assertRaisesRegex(Refused, "解锁条件已变化"):
            d.arm(expected_path="verify")
        sdk.JointCtrl.assert_not_called()
        sdk.MotionCtrl_2.assert_not_called()

    def test_each_mode_ack_requires_updated_driver_and_joint_frames(self):
        d, sdk = self.driver(True)
        enter_joint_mode(d)
        held_driver = d.feedback.frames[DRIVERS[0]]
        entry_sample(d.feedback, ctrl=1, mode=1)
        d.feedback.frames[DRIVERS[0]] = held_driver
        d.poll()
        self.assertEqual(d.stage, "joint_mode")
        sdk.EndPoseCtrl.assert_not_called()
        entry_sample(d.feedback, ctrl=1, mode=1)
        d.poll()
        self.assertEqual(d.stage, "pose_mode")
        synth(d.feedback, ctrl=1, mode=0, grip_on=False)
        d.poll()
        self.assertEqual(d.stage, "pose_mode")
        sdk.EnableArm.assert_not_called()

    def test_initial_target_is_not_clamped_or_synthesized(self):
        for joints in [(0, -147, 433, 0, 0, 0), (0, 0, 1, 0, 0, 0), (151000, 0, 0, 0, 0, 0)]:
            d, sdk = self.driver(True)
            entry_sample(d.feedback, initial=True, joints=joints)
            with self.assertRaisesRegex(Refused, "实测关节角"):
                d.arm(expected_path="joint_hold")
            sdk.JointCtrl.assert_not_called()
            sdk.MotionCtrl_2.assert_not_called()
        d, sdk = self.driver(True)
        d.feedback.joints[JOINTS[1]].clear()
        with self.assertRaisesRegex(Refused, "等待六轴"):
            d.arm(expected_path="joint_hold")
        sdk.JointCtrl.assert_not_called()

    def test_no_advance_on_stale_frames_or_cancel(self):
        d, sdk = self.driver(True)
        d.arm(expected_path="joint_hold")
        for _ in range(8):
            d.poll()
        sdk.JointCtrl.assert_called_once_with(*JOINT_HOLD)
        sdk.MotionCtrl_2.assert_not_called()
        d.stop()
        entry_sample(d.feedback, ctrl=1, mode=1)
        d.poll()
        self.assertEqual(d.stage, "locked")
        sdk.EnableArm.assert_not_called()
        sdk.EndPoseCtrl.assert_not_called()

    def test_preflight_abort_and_no_joint_mode_fallback(self):
        for update in (
            dict(enabled=True),
            dict(grip_on=True),
            dict(motion=1),
            dict(pose=replace(BASE, x=256)),
            dict(joints=(1200, 22200, -35000, -2700, 16000, 5000)),
        ):
            d, sdk = self.driver(True)
            enter_joint_mode(d)
            c = Controller(d, "live", LIMITS)
            entry_sample(d.feedback, ctrl=1, mode=1, **update)
            with self.assertLogs(level="WARNING"):
                c.tick()
            self.assertEqual(d.stage, "locked")
            sdk.EndPoseCtrl.assert_not_called()
            sdk.EnableArm.assert_not_called()
            sdk.GripperCtrl.assert_not_called()
        d, sdk = self.driver(True)
        enter_joint_mode(d)
        entry_sample(d.feedback, ctrl=1, mode=1)
        d.poll()
        self.assertEqual(d.stage, "pose_mode")
        d.deadline = 0
        with self.assertRaisesRegex(Refused, "pose_mode"):
            d.poll()
        sdk.EnableArm.assert_not_called()

    def test_no_implicit_power_on_after_pose_mode(self):
        for event in ("expired", "stale", "moved", "lost", "stopped"):
            d, sdk = self.driver(True)
            enter_joint_mode(d)
            for m in (1, 0):
                entry_sample(d.feedback, ctrl=1, mode=m)
                d.poll()
            self.assertEqual(d.stage, "prepared")
            if event == "expired":
                d.deadline = 0
            elif event == "moved":
                entry_sample(d.feedback, ctrl=1, mode=0, pose=replace(BASE, grip=45))
            elif event == "lost":
                entry_sample(d.feedback, ctrl=1, mode=1)
            elif event == "stopped":
                d.stop()
            with self.assertRaises(Refused):
                d.activate()
            sdk.EnableArm.assert_not_called()
            sdk.GripperCtrl.assert_not_called()

    def test_mode_loss_and_timeout(self):
        d, sdk = self.ready()
        d.move(replace(BASE, z=205), False, BASE)
        d.deadline = 0
        with self.assertRaises(Refused):
            d.poll()
        synth(d.feedback, ctrl=1, mode=1, enabled=True)
        with self.assertRaises(Refused):
            d.stop()
        self.assertEqual(d.stage, "locked")
        sdk.DisableArm.assert_not_called()
        sdk.EmergencyStop.assert_not_called()


    def test_folded_home_stop_j3_431_nudges_into_move_p_and_return_home(self):
        d, sdk = self.driver(True, tool_z_mm=145)
        folded_pose = Pose(58.252, 0.684, 200.548, 167.322, 87.706, 167.985, -0.3)
        folded_joints = (672, 1084, 431, 0, 5721, 503)
        settled_joints = (672, 1084, 0, 0, 5721, 503)
        entry_sample(
            d.feedback,
            initial=True,
            pose=folded_pose,
            joints=folded_joints,
            ctrl=2,
            teach=2,
            mode=0,
            enabled=True,
            grip_on=True,
        )
        c = Controller(d, "live", LIMITS)
        user = object()
        c.tick()
        st = c.state(user)
        self.assertEqual(st["entryPath"], "powered_teach")
        self.assertEqual(st["error"], "")
        c.command(user, dict(type="unlock", confirm="ENABLE", entryPath="powered_teach", rev=c.rev))
        for _ in range(6):
            entry_sample(
                d.feedback,
                pose=folded_pose,
                joints=folded_joints,
                ctrl=2,
                teach=2,
                mode=0,
                enabled=True,
                grip_on=True,
            )
            c.tick()
        self.assertEqual(d.stage, "joint_mode")
        sdk.JointCtrl.assert_called_with(*settled_joints)
        entry_sample(
            d.feedback,
            initial=True,
            pose=folded_pose,
            joints=settled_joints,
            ctrl=1,
            mode=1,
            enabled=True,
            grip_on=True,
        )
        c.tick()
        self.assertEqual(d.stage, "pose_mode")
        for _ in range(2):
            entry_sample(
                d.feedback,
                pose=folded_pose,
                joints=settled_joints,
                ctrl=1,
                mode=0,
                enabled=True,
                grip_on=True,
            )
            c.tick()
        self.assertEqual(d.stage, "ready")
        self.assertTrue(c.state(user)["atHome"])
        # Move away in joint space, then test one-click Return-to-Home (type="home")
        away_joints = (5000, 15000, -25000, 0, 20000, 503)
        away_pose = Pose(90.0, 10.0, 210.0, 167.322, 75.0, 167.985, 0.0)
        entry_sample(
            d.feedback,
            initial=True,
            pose=away_pose,
            joints=away_joints,
            ctrl=1,
            mode=0,
            enabled=True,
            grip_on=True,
        )
        c.tick()
        self.assertFalse(c.state(user)["atHome"])
        c.command(user, dict(type="home", rev=c.rev))
        self.assertEqual(d.stage, "homing")
        t0 = time.time()
        for dt in (0.02, 0.14):
            with patch("piper_control.hardware.time.time", return_value=t0 + dt):
                entry_sample(
                    d.feedback,
                    initial=True,
                    pose=folded_pose,
                    joints=settled_joints,
                    ctrl=1,
                    mode=1,
                    enabled=True,
                    grip_on=True,
                )
                c.tick()
        self.assertEqual(d.stage, "pose_mode")
        for dt in (0.18, 0.22):
            with patch("piper_control.hardware.time.time", return_value=t0 + dt):
                entry_sample(
                    d.feedback,
                    initial=True,
                    pose=folded_pose,
                    joints=settled_joints,
                    ctrl=1,
                    mode=0,
                    enabled=True,
                    grip_on=True,
                )
                c.tick()
        self.assertEqual(d.stage, "ready")
        self.assertEqual(c.completed, 1)
        self.assertEqual(c.message, "已回原位")

    def test_live_requires_confirm_and_owner(self):
        d, sdk = self.driver(True)
        c = Controller(d, "live", LIMITS)
        with self.assertRaises(Refused):
            c.command(object(), dict(type="unlock", rev=0))
        sdk.EnableArm.assert_not_called()
        sdk.EndPoseCtrl.assert_not_called()
        with self.assertRaises(Refused):
            c.command(object(), dict(type="move", action="open", step=5, rev=0))


if __name__ == "__main__":
    unittest.main()
