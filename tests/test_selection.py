"""Dual-arm routing with in-memory devices only."""

from unittest import TestCase
from unittest.mock import patch
from piper_control.controller import Controller, Simulator
from piper_control.motion import Refused
from piper_control.selection import ControlSession, views_for
from piper_control.server import main
from test_control import LIMITS


class TestSelection(TestCase):
    def setUp(self):
        self.arms = {name: Controller(Simulator(LIMITS), "live", LIMITS) for name in "ab"}
        for ctrl in self.arms.values():
            ctrl.driver.stop()
            ctrl.tick()
        self.view = ControlSession(self.arms, object())

    def send(self, arm, kind, **fields):
        v = self.view
        v.dispatch(dict(type=kind, arm=arm, epoch=v.epoch, rev=self.arms[arm].rev, **fields), True)

    def test_both_arms_act_concurrently(self):
        self.send("a", "unlock", confirm="ENABLE")
        self.assertEqual(self.arms["b"].driver.stage, "locked")
        with self.assertRaises(Refused):
            self.send("b", "move", action="up", step=10)
        with self.assertRaises(Refused):
            self.send("b", "unlock")
        self.send("b", "unlock", confirm="ENABLE")
        self.assertTrue(all(c.owner is self.view.client for c in self.arms.values()))
        self.send("b", "move", action="up", step=10)
        self.send("a", "heartbeat")
        # An action in flight on one arm no longer blocks the other arm.
        self.send("a", "grip", action="open")
        self.assertIsNotNone(self.arms["a"].driver.goal)
        self.assertEqual(self.arms["b"].driver.goal.z, 230)
        other = ControlSession(self.arms, object())
        with self.assertRaises(Refused):
            other.dispatch(
                dict(
                    type="unlock",
                    arm="a",
                    epoch=other.epoch,
                    rev=self.arms["a"].rev,
                    confirm="ENABLE",
                ),
                True,
            )
        other.dispatch({"type": "stop"}, False)
        for c in self.arms.values():
            self.assertEqual(c.driver.stage, "locked")
            self.assertIsNone(c.owner)

    def test_loss_of_window_locks_both(self):
        for arm in self.arms:
            self.send(arm, "unlock", confirm="ENABLE")
        self.send("a", "grip", action="open")
        self.view.leave()
        self.assertTrue(
            all(c.driver.stage == "locked" and c.owner is None for c in self.arms.values())
        )

    def test_invalid_frame_for_target(self):
        for arm in self.arms:
            self.send(arm, "unlock", confirm="ENABLE")
        with self.assertRaises(Refused):
            self.view.dispatch(
                dict(
                    type="grip",
                    arm="b",
                    epoch=self.view.epoch,
                    rev=self.arms["b"].rev,
                    action="close",
                ),
                False,
            )
        self.assertEqual(self.arms["b"].driver.stage, "locked")
        self.assertIsNone(self.arms["b"].driver.goal)
        self.assertEqual(self.arms["a"].driver.stage, "ready")

    def test_arm_bound_cameras(self):
        cams = {"top": 1, "wrist_a": 2, "wrist_b": 3}
        self.assertEqual(views_for("b", cams), {"top": 1, "wrist_b": 3})
        self.assertEqual(views_for("a", cams), {"top": 1, "wrist_a": 2})
        self.assertFalse(views_for("b", {"wrist_a": 1}))

    def test_observe_only(self):
        for ctrl in self.arms.values():
            ctrl.mode = "observe"
        self.assertEqual(set(self.view.state()["arms"]), {"a", "b"})
        for arm in self.arms:
            with self.assertRaises(Refused):
                self.send(arm, "unlock", confirm="ENABLE")

    def test_single_arm_rejects_other_arm_and_unknown_targets(self):
        self.view = ControlSession({"b": self.arms["b"]}, object())
        self.assertEqual(list(self.view.state()["arms"]), ["b"])
        for arm in ["a", "both", None, ["b"]]:
            with self.assertRaises(Refused):
                self.view.dispatch(
                    dict(type="unlock", arm=arm, confirm="ENABLE", rev=0, epoch=0), True
                )

    def test_startup_defaults_and_both(self):
        for flags, expected in [
            ([], ["a", "b"]),
            (["--arm", "b"], ["b"]),
            (["--arm", "both"], ["a", "b"]),
        ]:
            with (
                patch("sys.argv", ["piper_control", *flags]),
                patch("piper_control.server.app_for") as app,
                patch("piper_control.server.web.run_app"),
                patch("builtins.print"),
            ):
                main()
                self.assertEqual(list(app.call_args.args[0]), expected)
                for c in app.call_args.args[0].values():
                    self.assertIsInstance(c.driver, Simulator)

    def test_all_three_preview_slots_even_for_one_arm_or_offline_camera(self):
        for arm in ("a", "b", "both"):
            with (
                patch("sys.argv", ["piper_control", "--mode", "sim", "--arm", arm, "--cameras"]),
                patch("builtins.print"),
                patch("piper_control.server.devices", return_value={"254522071383": "D435"}),
                patch("piper_control.server.app_for") as app,
                patch("piper_control.server.web.run_app"),
            ):
                main()
                cams = app.call_args.args[2]
                self.assertEqual(set(cams), {"top", "wrist_a", "wrist_b"})
                self.assertEqual(len({cam.serial for cam in cams.values()}), 3)

    def test_wrong_wrist_alone_cannot_start_live_mode(self):
        with (
            patch(
                "sys.argv",
                ["piper_control", "--mode", "live", "--arm", "b", "--cameras", "--confirm", "can1"],
            ),
            patch("builtins.print"),
            patch("sys.stderr"),
            patch("piper_control.server.devices", return_value={"254622071713": "D435"}),
            patch("piper_control.hardware.Hardware") as hw,
        ):
            with self.assertRaises(SystemExit):
                main()
            hw.assert_not_called()

    def test_dual_hardware_routing_with_mock_drivers(self):
        for mode in ("observe", "live"):
            flags = ["piper_control", "--mode", mode, "--arm", "both", "--cameras"]
            if mode == "live":
                flags.extend(["--confirm", "can0,can1"])
            with (
                patch("sys.argv", flags),
                patch("builtins.print"),
                patch("piper_control.server.devices", return_value={"254522071383": "D435"}),
                patch("piper_control.can_setup.prepare_links") as prepare,
                patch(
                    "piper_control.hardware.Hardware",
                    side_effect=lambda profile, limits, live: Simulator(limits),
                ) as hardware,
                patch("piper_control.server.app_for") as app,
                patch("piper_control.server.web.run_app"),
            ):
                main()
                prepare.assert_called_once_with(app.call_args.args[1], activate=mode == "live")
                controllers = app.call_args.args[0]
                self.assertIsNot(controllers["a"].driver, controllers["b"].driver)
                self.assertEqual(
                    [(args[0]["can"], args[2]) for args, kwargs in hardware.call_args_list],
                    [("can0", mode == "live"), ("can1", mode == "live")],
                )

    def test_live_both_needs_both_ports(self):
        with (
            patch(
                "sys.argv",
                [
                    "piper_control",
                    "--mode",
                    "live",
                    "--arm",
                    "both",
                    "--confirm",
                    "can0",
                    "--cameras",
                ],
            ),
            patch("sys.stderr"),
            patch("piper_control.hardware.Hardware") as hw,
        ):
            with self.assertRaises(SystemExit):
                main()
            hw.assert_not_called()
