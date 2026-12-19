"""Offline tests only: no real netlink, USB, CAN or privilege changes."""

import json
import subprocess
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from piper_control.can_setup import prepare_links, LinkError
from piper_control.motion import Refused
from piper_control.server import check_feedback, main

PROFILES = {
    "a": {"can": "can0", "serial": "A"},
    "b": {"can": "can1", "serial": "B"},
}


def link(port, up, bitrate=1000000, state=None):
    data = {"state": state or ("ERROR-ACTIVE" if up else "STOPPED")}
    if up:
        data["bittiming"] = {"bitrate": bitrate}
    return dict(
        ifname=port,
        flags=["UP"] if up else [],
        operstate="UP" if up else "DOWN",
        linkinfo=dict(info_kind="can", info_data=data),
    )


class TestSetup(unittest.TestCase):
    def setUp(self):
        self.links = {"can0": link("can0", False), "can1": link("can1", False)}
        self.writes = []
        self.match = self.enterContext(patch("piper_control.can_setup.verify_usb"))
        self.enterContext(patch("piper_control.can_setup.subprocess.run", side_effect=self.run_ip))
        self.tty = self.enterContext(
            patch("piper_control.can_setup.sys.stdin.isatty", return_value=True)
        )
        self.enterContext(patch("builtins.print"))

    def run_ip(self, args, **kwargs):
        if args[0] == "/usr/sbin/ip":
            self.assertEqual(args[1:6], ["-details", "-json", "link", "show", "dev"])
            return SimpleNamespace(stdout=json.dumps([self.links[args[-1]]]))
        self.assertEqual(args[:6], ["/usr/bin/sudo", "--", "/usr/sbin/ip", "link", "set", "dev"])
        self.assertTrue(kwargs["check"])
        port = args[6]
        self.writes.append(args[6:])
        if args[-1] == "up":
            self.links[port] = link(port, True)

    def test_two_down_then_idempotent(self):
        prepare_links(PROFILES, activate=True)
        prepare_links(PROFILES, activate=True)
        self.assertEqual(
            self.writes,
            [
                ["can0", "type", "can", "bitrate", "1000000"],
                ["can0", "up"],
                ["can1", "type", "can", "bitrate", "1000000"],
                ["can1", "up"],
            ],
        )

    def test_never_reset_working_link(self):
        self.links["can0"] = link("can0", True)
        prepare_links(PROFILES, activate=True)
        self.assertEqual([a[0] for a in self.writes], ["can1", "can1"])

    def test_no_sudo_in_read_only_or_without_tty(self):
        with self.assertRaisesRegex(LinkError, "can0, can1"):
            prepare_links(PROFILES)
        self.tty.return_value = False
        with self.assertRaisesRegex(LinkError, "ssh -t"):
            prepare_links(PROFILES, activate=True)
        self.assertFalse(self.writes)

    def test_both_serials_checked_before_changes(self):
        self.match.side_effect = [None, RuntimeError("serial mismatch")]
        with self.assertRaisesRegex(LinkError, "can1"):
            prepare_links(PROFILES, activate=True)
        self.assertFalse(self.writes)

    def test_bad_rate_fault_and_bus_off_never_restart(self):
        for state, rate in [
            ("ERROR-ACTIVE", 500000),
            ("BUS-OFF", 1000000),
            ("ERROR-PASSIVE", 1000000),
        ]:
            self.links["can1"] = link("can1", True, rate, state)
            with self.assertRaisesRegex(LinkError, "can1"):
                prepare_links(PROFILES, activate=True)
        self.assertFalse(self.writes)

    def test_sudo_failure_no_sdk_or_controller(self):
        with (
            patch(
                "sys.argv",
                ["piper_control", "--mode", "observe", "--arm", "both", "--setup-can", "--check"],
            ),
            patch("piper_control.hardware.Hardware") as hardware,
            patch("piper_control.can_setup.start_down_link", side_effect=LinkError("sudo")),
            patch("sys.stderr"),
            self.assertRaises(SystemExit),
        ):
            try:
                main()
            finally:
                hardware.assert_not_called()

    def test_failed_sudo_surfaces_terminal_hint(self):
        with patch(
            "piper_control.can_setup.subprocess.run",
            side_effect=[SimpleNamespace(stdout=json.dumps([self.links["can0"]]))] * 2
            + [subprocess.CalledProcessError(1, "sudo")],
        ):
            with self.assertRaisesRegex(LinkError, "sudo"):
                prepare_links({"a": PROFILES["a"]}, activate=True)

    def test_no_setup_on_missing_confirm_or_sim(self):
        for args in [
            ["--mode", "live", "--arm", "both", "--cameras"],
            ["--mode", "sim", "--setup-can"],
            ["--mode", "live", "--check"],
        ]:
            with (
                patch("sys.argv", ["piper_control", *args]),
                patch("sys.stderr"),
                self.assertRaises(SystemExit),
            ):
                main()
        self.assertFalse(self.writes)
        self.match.assert_not_called()

    def test_checked_observe_no_writes_closes_both(self):
        self.links = {p: link(p, True) for p in self.links}
        drivers = [Mock(), Mock()]
        with (
            patch("sys.argv", ["piper_control", "--mode", "observe", "--arm", "both", "--check"]),
            patch("piper_control.hardware.Hardware", side_effect=drivers) as hardware,
            patch("piper_control.server.check_feedback", return_value=True),
            patch("piper_control.server.web.run_app") as web,
        ):
            main()
        self.assertFalse(self.writes)
        self.assertEqual([c.args[2] for c in hardware.call_args_list], [False, False])
        web.assert_not_called()
        for d in drivers:
            d.close.assert_called_once()
            d.arm.assert_not_called()


class TestPassiveCheck(unittest.TestCase):
    def test_requires_new_data_from_both(self):
        def sample(ts):
            return (
                SimpleNamespace(
                    stamp=ts,
                    control=0,
                    mode=0,
                    enabled=(False,) * 6,
                    flange=SimpleNamespace(grip=10),
                ),
                SimpleNamespace(grip=10),
            )

        a, b = Mock(), Mock()
        a.driver.check_unlock.side_effect = [sample(i) for i in range(1, 6)]
        b.driver.check_unlock.side_effect = [sample(i) for i in range(1, 6)]
        with patch("builtins.print"), patch("piper_control.server.time.sleep"):
            self.assertTrue(check_feedback({"a": a, "b": b}))
        for problem in [Refused("missing"), sample(1)]:
            a.driver.check_unlock.side_effect = None
            a.driver.check_unlock.return_value = sample(1)
            b.driver.check_unlock.side_effect = None
            if isinstance(problem, Exception):
                b.driver.check_unlock.side_effect = problem
            else:
                b.driver.check_unlock.return_value = problem
            with patch("builtins.print"):
                self.assertFalse(check_feedback({"a": a, "b": b}, timeout=0.06))
        for c in (a, b):
            c.driver.arm.assert_not_called()
            c.driver.move.assert_not_called()
