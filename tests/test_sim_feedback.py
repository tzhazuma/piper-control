"""Exercise the live control flow entirely in memory."""

from contextlib import redirect_stdout, redirect_stderr
from dataclasses import replace
import io
import unittest
from unittest.mock import patch

from piper_control.controller import Controller
from piper_control.motion import Refused
from piper_control.server import main
from piper_control.sim_feedback import FeedbackSimulator
from test_control import LIMITS


class TestSimFeedback(unittest.TestCase):
    def test_cli_isolated_from_devices(self):
        args = ["piper_control", "--mode", "live", "--arm", "both", "--sim-feedback"]
        with (
            patch("piper_control.hardware.Hardware") as hw,
            patch("piper_control.can_setup.prepare_links") as links,
            patch("piper_control.server.devices") as cameras,
            patch("piper_control.server.app_for") as app,
            patch("piper_control.server.web.run_app"),
            redirect_stdout(io.StringIO()),
            redirect_stderr(io.StringIO()),
        ):
            with patch("sys.argv", args):
                main()
            controllers, _, feeds, key = app.call_args.args
            self.assertTrue(key)
            self.assertFalse(feeds)
            self.assertEqual(list(controllers), ["a", "b"])
            for c in controllers.values():
                self.assertIsInstance(c.driver, FeedbackSimulator)
                self.assertEqual(c.mode, "live")
                self.assertFalse(c.driver.powered)
            with patch("sys.argv", args + ["powered"]):
                main()
            controllers = app.call_args.args[0]
            self.assertTrue(all(c.driver.powered for c in controllers.values()))
            for flags in (
                ["--confirm", "can0,can1"],
                ["--cameras"],
                ["--list-cameras"],
                ["--setup-can"],
                ["--mode", "observe"],
                ["--mode", "sim"],
            ):
                for variant in ([], ["powered"]):
                    with patch("sys.argv", args + variant + flags), self.assertRaises(SystemExit):
                        main()
            hw.assert_not_called()
            links.assert_not_called()
            cameras.assert_not_called()

    def test_direct_virtual_transfer_preserves_power_and_requires_fresh_feedback(self):
        d = FeedbackSimulator(LIMITS, 145, powered=True)
        c = Controller(d, "live", LIMITS)
        user = object()
        now = 1000.0
        with (
            patch("time.time", side_effect=lambda: now),
            patch("time.monotonic", side_effect=lambda: now),
            patch.object(d.sdk, "EnableArm") as power,
            patch.object(d.sdk, "MotionCtrl_1") as teach,
            patch.object(d.sdk, "MotionCtrl_2") as mode,
            patch.object(d.sdk, "JointCtrl") as joint,
            patch.object(d.sdk, "EndPoseCtrl") as pose,
            patch.object(d.sdk, "GripperCtrl") as grip,
        ):
            for _ in range(15):
                now += 0.025
                c.tick()
            before = c.pose
            self.assertEqual(c.state(user)["entryPath"], "sim_powered")
            with self.assertRaises(Refused):
                c.command(
                    user,
                    dict(type="unlock", entryPath="exit_teaching", confirm="ENABLE", rev=c.rev),
                )
            self.assertEqual(d.sdk.control, 2)
            c.command(
                user, dict(type="unlock", entryPath="sim_powered", confirm="ENABLE", rev=c.rev)
            )
            c.tick()
            self.assertEqual(d.stage, "verify")
            self.assertTrue(d.sdk.enabled and d.sdk.grip_on)
            now += 0.025
            c.tick()
            self.assertEqual(d.stage, "ready")
            self.assertEqual(c.pose, before)
            self.assertTrue(d.sdk.enabled and d.sdk.grip_on)
            self.assertEqual((d.sdk.control, d.sdk.mode), (1, 0))
            for method in (power, teach, mode, joint, pose, grip):
                method.assert_not_called()

    def test_virtual_direct_transfer_aborts_on_gripper_drift(self):
        d = FeedbackSimulator(LIMITS, 145, powered=True)
        now = 1000.0
        with patch("time.time", side_effect=lambda: now):
            for _ in range(15):
                now += 0.025
                try:
                    d.poll()
                except Refused as problem:
                    self.assertIn("连续 300 ms", str(problem))
            d.arm(expected_path="sim_powered")
            d.sdk.model.pose = replace(d.sdk.model.pose, grip=99.6)
            now += 0.025
            with self.assertRaisesRegex(Refused, "夹爪"):
                d.poll()
            self.assertNotEqual(d.stage, "ready")

    def test_teaching_to_move_p_and_one_step(self):
        d = FeedbackSimulator(LIMITS, 145)
        c = Controller(d, "live", LIMITS)
        operator = object()
        now = 1000.0

        def tick(n=1):
            nonlocal now
            for _ in range(n):
                now += 0.025
                c.tick()

        def command(kind, **data):
            c.command(operator, dict(type=kind, rev=c.rev, **data))

        with (
            patch("time.time", side_effect=lambda: now),
            patch("time.monotonic", side_effect=lambda: now),
        ):
            tick(15)
            self.assertEqual(c.state(operator)["entryPath"], "exit_teaching")
            self.assertEqual(d.sdk.control, 2)
            before = c.pose
            with self.assertRaises(Refused):
                command("unlock", entryPath="joint_hold", confirm="ENABLE")
            self.assertTrue(d.sdk.enabled and d.sdk.grip_on)
            command("unlock", entryPath="exit_teaching", confirm="ENABLE")
            self.assertFalse(d.sdk.enabled or d.sdk.grip_on)
            for count, stage in (
                (5, "end_teach"),
                (1, "joint_mode"),
                (1, "pose_mode"),
                (1, "prepared"),
            ):
                tick(count)
                self.assertEqual(d.stage, stage)
                self.assertEqual(c.pose, before)
                self.assertFalse(d.sdk.enabled)
            self.assertEqual((d.sdk.control, d.sdk.mode), (1, 0))
            tick()
            with self.assertRaises(Refused):
                command("move", action="up", step=10)
            command("activate", confirm="POWER")
            tick()
            self.assertEqual(d.stage, "ready")
            command("move", action="up", step=10)
            tick(24)
            self.assertAlmostEqual(c.pose.z, before.z + 10)
            self.assertEqual(c.completed, 1)
            command("stop")
            self.assertIsNone(c.state(operator)["entryPath"])
            tick()
            self.assertEqual(c.state(operator)["entryPath"], "verify")
            command("unlock", entryPath="verify", confirm="ENABLE")
            tick()
            self.assertEqual(d.stage, "ready")
