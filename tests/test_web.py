"""Loopback-only tests with a simulated device."""

import asyncio
import unittest
import time
from unittest.mock import Mock

from aiohttp import WSMsgType, WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer
from piper_control.controller import Controller, Simulator
from piper_control.motion import Limits
from piper_control.server import app_for


class TestWeb(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        limits = Limits(5, 100, 500, 50, 15, 10)
        self.ctrl = Controller(Simulator(limits), "sim", limits)
        self.other = Controller(Simulator(limits), "sim", limits)
        self.cameras = {key: Mock() for key in ("top", "wrist_a", "wrist_b")}
        for key, cam in self.cameras.items():
            cam.name = key
            cam.get.return_value = (time.monotonic(), key.encode())
            cam.has_frame.return_value = True
        app = app_for(
            {"a": self.ctrl, "b": self.other},
            {"a": {"can": "can0"}, "b": {"can": "can1"}},
            self.cameras,
            "browser-test",
        )
        self.http = TestClient(TestServer(app, host="127.0.0.1"))
        await self.http.start_server()
        self.origin = str(self.http.make_url("/")).rstrip("/")

    async def asyncTearDown(self):
        await self.http.close()

    async def connect(self):
        ws = await self.http.ws_connect("/ws", origin=self.origin)
        await ws.send_str("browser-test")
        init = await ws.receive_json()
        self.assertEqual(init["mode"], "sim")
        self.assertEqual(init["handoffVersion"], 2)
        self.assertEqual(init["stepOptions"], {"linear": [10, 20, 50], "angular": [1, 2, 5]})
        return ws, await ws.receive_json()

    async def wait(self, ws, typ="state", target="a", **kw):
        async with asyncio.timeout(2):
            while True:
                packet = await ws.receive_json()
                if packet["type"] != typ:
                    continue
                arm = packet.get("arms", {}).get(target, {})
                if all(packet.get(k, arm.get(k)) == v for k, v in kw.items()):
                    return packet

    async def test_origin_and_key(self):
        with self.assertRaises(WSServerHandshakeError):
            await self.http.ws_connect("/ws", origin="http://localhost:123")
        ws = await self.http.ws_connect("/ws", origin=self.origin)
        await ws.send_str("invalid")
        reply = await ws.receive()
        self.assertEqual((reply.type, reply.data), (WSMsgType.CLOSE, 4003))
        self.assertEqual((await self.http.get("/frame/top")).status, 403)
        self.assertEqual((await self.http.get("/config.json")).status, 404)
        self.assertEqual((await self.http.get("/", headers={"Host": "example.org"})).status, 403)

    async def test_exclusive_no_queue_and_disconnect(self):
        ws, s = await self.connect()
        other, _ = await self.connect()
        msg = dict(
            arm="a",
            epoch=0,
            id=1,
            type="move",
            rev=s["arms"]["a"]["rev"],
            stamp=s["stamp"],
            step=10,
            action="up",
        )
        await ws.send_json(msg)
        await self.wait(ws, stage="moving")
        await other.send_json(msg)
        await self.wait(other, "refused")
        await ws.send_json(msg)
        await self.wait(ws, "refused")
        await self.wait(ws, completed=1, stage="ready")
        await ws.close()
        s = await self.wait(other, stage="locked")
        self.assertEqual(s["arms"]["a"]["pose"][2], 230)
        self.assertEqual(s["arms"]["a"]["completed"], 1)
        self.assertFalse(s["arms"]["a"]["mine"])

    async def test_old_packets_invalid_payload_and_stop(self):
        ws, s = await self.connect()
        await ws.send_json(
            dict(
                arm="a",
                epoch=0,
                type="grip",
                action="open",
                id=1,
                rev=0,
                stamp=time.monotonic() - 1,
            )
        )
        await self.wait(ws, "refused")
        await ws.send_str("invalid")
        await self.wait(ws, "refused")
        await ws.send_json(
            dict(arm="a", epoch=0, type="grip", action="open", id=2, rev=0, stamp=s["stamp"])
        )
        await self.wait(ws, stage="moving")
        await ws.send_json(dict(type="stop"))
        await self.wait(ws, stage="locked", completed=0)

    async def test_out_of_range_steps_are_rejected_without_motion(self):
        ws, s = await self.connect()
        for i, (action, size, unit) in enumerate([("pitch_up", 100, "°"), ("down", 500, " mm")], 1):
            await ws.send_json(
                dict(
                    arm="b",
                    epoch=0,
                    id=i,
                    type="move",
                    action=action,
                    rev=0,
                    step=size,
                    stamp=s["stamp"],
                )
            )
            refusal = await self.wait(ws, "refused")
            self.assertIn(unit, refusal["message"])
            self.assertEqual(self.other.rev, 0)
            self.assertIsNone(self.other.driver.goal)

    async def test_stale_video_denied(self):
        ws, s = await self.connect()
        self.ctrl.mode = "live"
        self.ctrl.driver.stop()
        await ws.send_json(
            dict(
                arm="a",
                epoch=0,
                type="unlock",
                id=1,
                rev=0,
                stamp=s["stamp"],
                frame=s["stamp"],
                confirm="ENABLE",
            )
        )
        await self.wait(ws, "refused")
        self.assertEqual(self.ctrl.driver.stage, "locked")
        self.assertIsNone(self.ctrl.owner)

    async def test_client_cannot_select_simulated_feedback(self):
        ws, s = await self.connect()
        self.ctrl.mode = "live"
        self.ctrl.driver.stop()
        await ws.send_json(
            dict(
                arm="a",
                epoch=0,
                type="unlock",
                id=1,
                rev=0,
                stamp=s["stamp"],
                source="simulation",
                frame=s["stamp"],
                simFeedback=True,
                confirm="ENABLE",
            )
        )
        refusal = await self.wait(ws, "refused")
        self.assertIn("实时画面", refusal["message"])
        self.assertEqual(self.ctrl.driver.stage, "locked")
        self.assertIsNone(self.ctrl.owner)

    async def test_direct_buttons_both_arms_act_concurrently(self):
        ws, s = await self.connect()
        second, _ = await self.connect()
        await ws.send_json(
            dict(
                type="grip",
                arm="b",
                action="open",
                epoch=s["epoch"],
                rev=s["arms"]["b"]["rev"],
                id=1,
                stamp=s["stamp"],
            )
        )
        b = await self.wait(ws, target="b", stage="moving")
        # The other arm may start while b is still mid-action.
        await ws.send_json(
            dict(
                type="move",
                arm="a",
                action="left",
                step=10,
                epoch=b["epoch"],
                rev=b["arms"]["a"]["rev"],
                id=2,
                stamp=b["stamp"],
            )
        )
        a = await self.wait(ws, target="a", stage="moving")
        self.assertIn(a["arms"]["b"]["stage"], ("moving", "ready"))
        # A second window still cannot take over an owned arm.
        busy = await self.wait(second, busy=True)
        await second.send_json(
            dict(
                type="move",
                arm="a",
                action="forward",
                step=10,
                epoch=busy["epoch"],
                rev=busy["arms"]["a"]["rev"],
                id=1,
                stamp=busy["stamp"],
            )
        )
        await self.wait(second, "refused")
        # A stale revision for one arm is still refused.
        await ws.send_json(
            dict(
                type="move",
                arm="a",
                action="forward",
                step=10,
                epoch=a["epoch"],
                rev=0,
                id=3,
                stamp=a["stamp"],
            )
        )
        await self.wait(ws, "refused")
        done = await self.wait(ws, target="a", completed=1)
        self.assertEqual(done["arms"]["b"]["completed"], 1)
        self.assertEqual(done["arms"]["b"]["pose"][6], 100)
        self.assertAlmostEqual(done["arms"]["a"]["pose"][1], 10, places=1)
        await ws.close()
        done = await self.wait(second, stage="locked", busy=False)
        self.assertEqual(done["arms"]["b"]["stage"], "locked")

    async def test_legacy_and_ambiguous_clicks_denied(self):
        ws, s = await self.connect()
        for i, fields in enumerate(
            [
                dict(type="select", arm="a", target="b"),
                dict(type="grip", action="open"),
                dict(type="grip", arm="both", action="open"),
                dict(type="move", arm="a", action="close", step=5),
                dict(type="grip", arm="b", action="close", step=1),
            ],
            start=1,
        ):
            await ws.send_json(dict(fields, epoch=0, rev=0, id=i, stamp=s["stamp"]))
            await self.wait(ws, "refused")
        self.assertIsNone(self.ctrl.driver.goal)
        self.assertIsNone(self.other.driver.goal)

    async def test_three_authenticated_feeds_and_control_source(self):
        ws, s = await self.connect()
        for key in self.cameras:
            r = await self.http.get("/frame/" + key, headers={"X-Piper-Key": "browser-test"})
            self.assertEqual(await r.read(), key.encode())
            self.assertEqual(r.content_type, "image/jpeg")
            self.assertGreater(float(r.headers["X-Frame-Stamp"]), 0)
        self.ctrl.mode = "live"
        self.ctrl.driver.stop()
        cmd = dict(
            arm="a",
            epoch=0,
            type="unlock",
            rev=0,
            stamp=s["stamp"],
            frame=s["stamp"],
            confirm="ENABLE",
        )
        await ws.send_json(dict(cmd, id=1, source="wrist_b"))
        await self.wait(ws, "refused")
        self.assertFalse(self.cameras["wrist_b"].has_frame.called)
        self.assertEqual(self.ctrl.driver.stage, "locked")
        await ws.send_json(dict(cmd, id=2, source="wrist_a"))
        await self.wait(ws, stage="ready", mine=True)
        self.assertTrue(self.cameras["wrist_a"].has_frame.called)
