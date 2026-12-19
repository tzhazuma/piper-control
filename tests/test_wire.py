"""Exercise the pinned SDK encoder with a memory sink in place of C_STD_CAN."""

import struct
import unittest
from dataclasses import replace
from unittest.mock import patch, MagicMock

from piper_control.hardware import Hardware
from piper_control.motion import Refused
from test_control import (
    CFG,
    LIMITS,
    synth,
    BASE,
    stopped_feedback,
    entry_sample,
    enter_joint_mode,
    JOINT_HOLD,
)


class TestWire(unittest.TestCase):
    def setUp(self):
        from piper_sdk.interface import piper_interface_v2 as sdk

        self.wire = []
        self.bus = MagicMock()

        def emit(can_id, payload):
            self.wire.append((can_id, bytes(payload)))
            return self.bus.CAN_STATUS.SEND_MESSAGE_SUCCESS

        self.transmit = self.bus.SendCanMessage
        self.transmit.side_effect = emit
        # No SocketCAN device or SDK receive thread is created in this test.
        with (
            patch.object(sdk, "C_STD_CAN", return_value=self.bus),
            patch.object(sdk.C_PiperInterface_V2, "_instances", {}),
            patch.object(sdk.C_PiperInterface_V2, "ConnectPort"),
            patch("piper_control.hardware.verify_usb"),
            patch("piper_control.hardware.os.open", return_value=100),
            patch("fcntl.flock"),
        ):
            self.d = Hardware(dict(CFG["arms"]["a"], tool_z_mm=None), LIMITS, True)
        entry_sample(self.d.feedback, initial=True)

    def test_encoding(self):
        self.assertFalse(self.wire)
        enter_joint_mode(self.d)
        joint_ids = [0x155, 0x156, 0x157]
        pose_ids = [0x152, 0x153, 0x154]
        self.assertEqual([n for n, _ in self.wire], joint_ids * 5 + [0x151] + joint_ids)
        self.assertEqual(self.wire[15][1][:4], bytes([1, 1, 1, 0]))
        self.assertEqual(
            struct.unpack(">6i", b"".join(frame for _, frame in self.wire[:3])), JOINT_HOLD
        )
        self.wire.clear()
        entry_sample(self.d.feedback, ctrl=1, mode=1)
        self.d.poll()
        self.assertEqual([n for n, _ in self.wire], pose_ids + [0x151] + pose_ids)
        data = b"".join(raw for _, raw in self.wire[:3])
        self.assertEqual(
            struct.unpack(">6i", data), tuple(round(v * 1000) for v in BASE.vector()[:6])
        )
        self.assertEqual(self.wire[3][1][:4], bytes([1, 0, 1, 0]))
        entry_sample(self.d.feedback, ctrl=1, mode=0)
        self.d.poll()
        self.assertEqual(self.d.stage, "prepared")
        self.assertNotIn(0x471, [n for n, _ in self.wire])
        entry_sample(self.d.feedback, ctrl=1, mode=0)
        self.d.activate()
        self.assertEqual([n for n, _ in self.wire[-4:]], pose_ids + [0x471])
        self.assertNotIn(0x159, [n for n, _ in self.wire])
        for width in (0, 100):
            self.d._grip(width)
            self.assertEqual(self.wire[-1], (0x159, struct.pack(">iHBB", width * 1000, 500, 1, 0)))

    def test_no_transmission_without_matching_entry_path_or_through_verify(self):
        stopped_feedback(self.d.feedback, grip=BASE.grip)
        with self.assertRaisesRegex(Refused, "解锁条件已变化"):
            self.d.arm()
        self.assertFalse(self.wire)
        synth(self.d.feedback, ctrl=1, mode=0, enabled=True)
        self.d.arm(expected_path="verify")
        self.assertEqual(self.d.stage, "verify")
        self.assertFalse(self.wire)

    def test_powered_change_before_first_can_sample_is_not_a_new_baseline(self):
        stopped_feedback(self.d.feedback, grip=-1.1, mode=0)
        with self.assertRaisesRegex(Refused, "解锁条件已变化"):
            self.d.arm(expected_path="sim_powered")
        for mode in (1, 0, 0):
            synth(self.d.feedback, replace(BASE, grip=99.6), ctrl=1, mode=mode, enabled=True)
            with self.assertRaisesRegex(Refused, "-1.10 → 99.60"):
                self.d.arm(expected_path="verify")
            self.assertEqual(self.d.stage, "locked")
            self.assertIsNone(self.d.entry_path)
        self.assertFalse(self.wire)

    def test_powered_handover_never_transmits_through_verify(self):
        stopped_feedback(self.d.feedback, grip=-1.1, mode=0)
        self.d.check_unlock()
        self.assertEqual(self.d.entry_path, "powered_teach")
        current = replace(BASE, grip=-1.1)
        for mode in (1, 0):
            entry_sample(
                self.d.feedback,
                pose=current,
                joints=(0,) * 6,
                ctrl=1,
                mode=mode,
                enabled=True,
                grip_on=True,
            )
            self.d.check_unlock()
            self.assertEqual(self.d.entry_path, "powered_joint" if mode == 1 else "verify")
        with self.assertRaisesRegex(Refused, "解锁条件已变化"):
            self.d.arm(expected_path="sim_powered")
        self.d.arm(expected_path="verify")
        self.d.poll()
        self.assertEqual(self.d.stage, "verify")
        entry_sample(
            self.d.feedback,
            pose=current,
            joints=(0,) * 6,
            ctrl=1,
            mode=0,
            enabled=True,
            grip_on=True,
        )
        self.d.poll()
        self.assertEqual(self.d.stage, "ready")
        self.assertFalse(self.wire)

    def test_teach_end_wire_order_and_standby(self):
        initial = dict(ctrl=2, teach=2, mode=1)
        entry_sample(self.d.feedback, initial=True, **initial)
        with self.assertRaisesRegex(Refused, "解锁条件已变化"):
            self.d.arm(expected_path="joint_hold")
        self.assertFalse(self.wire)
        self.d.arm(expected_path="teach_hold")
        for _ in range(5):
            entry_sample(self.d.feedback, **initial)
            self.d.poll()
        self.assertEqual([n for n, _ in self.wire], [0x155, 0x156, 0x157] * 5 + [0x150])
        self.assertEqual(self.wire[-1][1], bytes([0, 0, 2, 0, 0, 0, 0, 0]))
        entry_sample(self.d.feedback, ctrl=0, mode=1)
        self.d.poll()
        self.assertEqual([n for n, _ in self.wire[16:]], [0x151, 0x155, 0x156, 0x157])
        self.assertEqual(self.wire[16][1][:4], bytes([1, 1, 1, 0]))
        entry_sample(self.d.feedback, ctrl=1, mode=1)
        self.d.poll()
        entry_sample(self.d.feedback, ctrl=1, mode=0)
        self.d.poll()
        self.assertEqual(self.d.stage, "prepared")
        self.assertEqual(
            [n for n, _ in self.wire[20:]], [0x152, 0x153, 0x154, 0x151, 0x152, 0x153, 0x154]
        )

    def test_partial_send_is_fault(self):
        self.transmit.side_effect = None
        self.transmit.return_value = self.bus.CAN_STATUS.SEND_MESSAGE_FAILED
        with self.assertRaises(Refused):
            self.d.arm(expected_path="joint_hold")
        self.assertEqual(len(self.wire), 0)
