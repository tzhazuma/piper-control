import argparse
import asyncio
from contextlib import suppress
from dataclasses import replace
import hmac
import json
from pathlib import Path
import re
import secrets
import time

from aiohttp import WSMsgType, web

from .camera import Camera, devices
from .controller import Controller, Simulator
from .motion import (
    LINEAR_STEP_RANGE,
    LINEAR_STEPS_MM,
    PITCH_STEP_RANGE,
    PITCH_STEPS_DEG,
    Limits,
    ManualHold,
    Refused,
)
from .selection import ControlSession, views_for

BASE = Path(__file__).resolve().parent.parent


def valid_stamp(stamp, max_age=0.75):
    return (
        type(stamp) in (int, float)
        and 0 < stamp <= time.monotonic()
        and time.monotonic() - stamp < max_age
    )


def app_for(controllers, profiles, cameras, key):
    sim_feedback = False
    if any(c.mode == "live" for c in controllers.values()):
        from .sim_feedback import FeedbackSimulator

        # The transport is fixed at startup, never selected by the browser.
        sim_feedback = all(type(c.driver) is FeedbackSimulator for c in controllers.values())

    @web.middleware
    async def local_only(request, handler):
        host = request.headers.get("Host", "")
        if not re.fullmatch(r"(127\.0\.0\.1|localhost)(:[0-9]{1,5})?", host):
            raise web.HTTPForbidden()
        origin = request.headers.get("Origin")
        if origin and origin != "http://" + host:
            raise web.HTTPForbidden()
        if request.path == "/ws" and not origin:
            raise web.HTTPForbidden()
        if request.headers.get("Sec-Fetch-Site", "none") not in ("same-origin", "none"):
            raise web.HTTPForbidden()
        result = await handler(request)
        if not result.prepared:
            result.headers["Cache-Control"] = "no-store"
            result.headers["Referrer-Policy"] = "no-referrer"
            result.headers["X-Content-Type-Options"] = "nosniff"
            result.headers["Content-Security-Policy"] = (
                "default-src 'self'; img-src 'self' blob:; object-src 'none'; "
                "frame-ancestors 'none'; base-uri 'none'; connect-src 'self' ws://127.0.0.1:* ws://localhost:*"
            )
        return result

    app = web.Application(middlewares=[local_only], client_max_size=2048)
    sockets = set()

    async def page(request):
        return web.FileResponse(BASE / "static" / request.match_info.get("file", "index.html"))

    def valid_key(token):
        return not key or (
            isinstance(token, str) and token.isascii() and hmac.compare_digest(token, key)
        )

    async def frame(request):
        if not valid_key(request.headers.get("X-Piper-Key", "")):
            raise web.HTTPForbidden()
        cam = cameras.get(request.match_info["name"])
        if not cam:
            raise web.HTTPNotFound()
        current = cam.get()
        if not current:
            return web.json_response({"error": cam.error}, status=503 if cam.error else 202)
        stamp, data = current
        return web.Response(
            body=data, content_type="image/jpeg", headers={"X-Frame-Stamp": str(stamp)}
        )

    async def updates(ws, view):
        while not ws.closed:
            await asyncio.wait_for(ws.send_json(view.state()), timeout=1)
            await asyncio.sleep(0.10)

    async def socket(request):
        ws = web.WebSocketResponse(max_msg_size=2048, heartbeat=10, compress=False)
        await ws.prepare(request)
        sockets.add(ws)
        sender = None
        view = ControlSession(controllers, ws)
        try:
            token = await ws.receive_str(timeout=5)
            if not valid_key(token):
                await ws.close(code=4003, message=b"invalid key")
                return ws
            first = next(iter(controllers.values()))
            await ws.send_json(
                dict(
                    type="init",
                    protocol=3,
                    handoffVersion=2,
                    simFeedback=sim_feedback,
                    stepOptions=dict(linear=LINEAR_STEPS_MM, angular=PITCH_STEPS_DEG),
                    stepRanges=dict(linear=LINEAR_STEP_RANGE, angular=PITCH_STEP_RANGE),
                    mode=first.mode,
                    arms={
                        name: dict(can=profiles[name]["can"], tool=c.driver.tool)
                        for name, c in controllers.items()
                    },
                    gripMax=first.limits.grip_max_mm,
                    free=first.limits.free,
                    speedPercent=first.limits.speed_percent,
                    cameras={name: cam.name for name, cam in cameras.items()},
                )
            )
            sender = asyncio.create_task(updates(ws, view))
            last_id = 0
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    break
                kind = None
                arm = None
                try:
                    data = json.loads(msg.data)
                    if not isinstance(data, dict):
                        raise Refused("格式无效")
                    kind = data.get("type")
                    arm = data.get("arm")
                    if kind != "stop":
                        seq = data.get("id")
                        if (
                            type(seq) is not int
                            or seq <= last_id
                            or not valid_stamp(data.get("stamp"))
                        ):
                            raise Refused("请求重复或已过期")
                        last_id = seq
                    frame_ok = False
                    if (
                        kind != "stop"
                        and type(arm) is str
                        and arm in controllers
                        and controllers[arm].mode == "live"
                    ):
                        stamp = data.get("frame")
                        if sim_feedback:
                            # The schematic is drawn from the latest state packet.
                            frame_ok = data.get("source") == "simulation" and stamp == data["stamp"]
                        else:
                            cam = views_for(arm, cameras).get(data.get("source"))
                            frame_ok = (
                                cam is not None and valid_stamp(stamp, 1.0) and cam.has_frame(stamp)
                            )
                    view.dispatch(data, frame_ok)
                except (ValueError, TypeError, Refused) as exc:
                    if kind != "heartbeat":
                        await ws.send_json(
                            {
                                "type": "refused",
                                "arm": arm if arm in ("a", "b") else None,
                                "message": str(exc),
                            }
                        )
                await ws.send_json(view.state())
        except (asyncio.TimeoutError, ConnectionError, TypeError):
            pass
        finally:
            view.leave()
            sockets.discard(ws)
            if sender:
                sender.cancel()
                with suppress(
                    asyncio.CancelledError, ConnectionError, RuntimeError, asyncio.TimeoutError
                ):
                    await sender
            await ws.close()
        return ws

    async def monitor():
        while True:
            for ctrl in controllers.values():
                ctrl.tick()
            await asyncio.sleep(0.025)

    async def lifecycle(app):
        monitor_task = asyncio.create_task(monitor())
        yield
        monitor_task.cancel()
        with suppress(asyncio.CancelledError):
            await monitor_task
        for ctrl in controllers.values():
            ctrl.driver.close()
        await asyncio.gather(*(asyncio.to_thread(cam.close) for cam in cameras.values()))

    async def shutdown(app):
        for ctrl in controllers.values():
            ctrl.lock("服务关闭")
        for ws in tuple(sockets):
            await ws.close(code=1001)

    app.cleanup_ctx.append(lifecycle)
    app.on_shutdown.append(shutdown)
    app.router.add_get("/", page)
    app.router.add_get(r"/{file:app\.js|cameras\.js|style\.css|sim\.js|mark\.svg}", page)
    app.router.add_get("/ws", socket)
    app.router.add_get("/frame/{name}", frame)
    return app


def check_feedback(controllers, timeout=4):
    """Report readiness only after consecutive, fresh samples on every selected arm."""
    deadline = time.monotonic() + timeout
    counts = {name: 0 for name in controllers}
    stamps = {name: 0 for name in controllers}
    reports = {}
    manual = set()
    while time.monotonic() < deadline:
        for name, ctrl in controllers.items():
            manual.discard(name)
            try:
                raw, pose = ctrl.driver.check_unlock()
            except Refused as exc:
                if isinstance(exc, ManualHold):
                    manual.add(name)
                counts[name] = 0
                reports[name] = str(exc)
                continue
            if raw.stamp > stamps[name]:
                counts[name] += 1
                stamps[name] = raw.stamp
            if all(raw.enabled):
                if raw.control == 2:
                    route = "带电退出示教 → 原位 MOVE J → MOVE P"
                elif raw.mode == 1:
                    route = "带电原位 MOVE J → MOVE P"
                else:
                    route = "仅核验 MOVE P"
            else:
                route = "原位 MOVE J → MOVE P，等待二次确认"
                if raw.control == 2:
                    route = "先确认结束示教，再" + route
            reports[name] = (
                f"反馈 {counts[name]} 次 · ctrl={raw.control} mode={raw.mode} "
                f"已使能轴数={sum(raw.enabled)}/6 · 夹爪={pose.grip:.1f} mm"
                f" (原始 {raw.flange.grip:.1f} mm) · {route}"
            )
        if all(count >= 5 for count in counts.values()):
            break
        time.sleep(0.05)
    for name, count in counts.items():
        status = "解锁前检查通过" if count >= 5 else "未就绪"
        if name in manual:
            status = "现场已使能，网页只读"
        print(f"{name.upper()} 臂 · {status} · {reports.get(name, '等待反馈')}", flush=True)
    return all(count >= 5 for count in counts.values())


def main():
    parser = argparse.ArgumentParser(description="PiPER 点动工作台")
    parser.add_argument("--mode", choices=["sim", "observe", "live"], default="sim")
    parser.add_argument(
        "--sim-feedback",
        nargs="?",
        const="staged",
        choices=("staged", "powered"),
        help="仅内存仿真。staged 分步切换，powered 演练保持使能切换。不连接 CAN 或相机",
    )
    parser.add_argument("--arm", choices=["a", "b", "both"], help="模拟默认双臂，硬件需明确指定")
    parser.add_argument(
        "--confirm", help="仅真机控制使用，单臂为目标 CAN 端口，双臂按 A,B 顺序用逗号分隔"
    )
    parser.add_argument("--config", type=Path, default=BASE / "config.json")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--cameras", action="store_true", help="启用 RealSense 彩色预览")
    parser.add_argument("--list-cameras", action="store_true")
    parser.add_argument(
        "--setup-can", action="store_true", help="允许在交互终端启动已核实的 DOWN 接口"
    )
    parser.add_argument("--check", action="store_true", help="仅 observe 模式，检查两臂反馈后退出")
    parser.add_argument(
        "--free",
        action="store_true",
        help="自由模式：取消位置盒、最低高度与相对锚点的平移/俯仰范围限制",
    )
    args = parser.parse_args()
    if args.sim_feedback and (
        args.mode != "live"
        or args.confirm is not None
        or args.cameras
        or args.setup_can
        or args.list_cameras
        or args.check
    ):
        parser.error("--sim-feedback 仅用于 --mode live，不能同时指定硬件选项")
    if args.list_cameras:
        print(devices())
        return
    if args.mode != "sim" and not args.arm:
        parser.error("observe 和 live 需明确指定 --arm a、--arm b 或 --arm both")
    if args.setup_can and args.mode == "sim":
        parser.error("模拟模式不访问 CAN")
    if args.check and args.mode != "observe":
        parser.error("--check 仅用于 --mode observe")
    if not 1024 <= args.port <= 65535:
        parser.error("请选择 1024 到 65535 之间的端口")
    cfg = json.loads(args.config.read_text())
    names = ("a", "b") if args.arm in (None, "both") else (args.arm,)
    profiles = {name: cfg["arms"][name] for name in names}
    limits = replace(Limits(**cfg["limits"]), free=args.free)
    if args.free:
        print("自由模式：已取消位置盒、最低高度与相对锚点的范围限制", flush=True)
    for profile in profiles.values():
        tool = profile["tool_z_mm"]
        if tool is not None and (type(tool) not in (int, float) or not 0 <= tool <= 250):
            parser.error("tool_z_mm 必须是 null 或 0～250 mm")
        if not re.fullmatch(r"can[0-9]+", profile["can"]):
            parser.error("无效的 CAN 名称")
    ports = [profile["can"] for profile in profiles.values()]
    if len(set(ports)) != len(names) or len({p["serial"] for p in profiles.values()}) != len(names):
        parser.error("两条手臂必须使用不同的 CAN 接口和 USB 转接器")
    expected = ",".join(ports)
    if (
        args.mode == "live"
        and not args.sim_feedback
        and (args.confirm != expected or not args.cameras)
    ):
        parser.error(f"实机控制需 --cameras 和 --confirm {expected}")
    cameras = {}
    camera_config = cfg["cameras"] if args.cameras else {}
    if args.cameras:
        # Display both wrists independently of the selected arm. The command
        # path still checks views_for() against the target and the frame stamp.
        serials = [spec["serial"] for spec in camera_config.values()]
        if len(set(serials)) != len(serials):
            parser.error("各相机必须配置不同的 RealSense 序列号")
        present = devices()
        connected = {k: spec for k, spec in camera_config.items() if spec["serial"] in present}
        print("已识别相机", list(connected), flush=True)
        cameras = {k: Camera(**v) for k, v in camera_config.items()}
        for name in names:
            if args.mode == "live" and not views_for(name, connected):
                parser.error(f"未检测到顶视或 {name.upper()} 臂腕部相机，无法启动真机模式")
    if args.mode != "sim" and not args.sim_feedback:
        from .can_setup import LinkError, prepare_links

        try:
            prepare_links(profiles, activate=args.setup_can or args.mode == "live")
        except LinkError as exc:
            parser.exit(1, f"CAN 预检失败 · {exc}\n")
    controllers = {}
    try:
        for name, profile in profiles.items():
            if args.mode == "sim":
                driver = Simulator(limits)
            elif args.sim_feedback:
                from .sim_feedback import FeedbackSimulator

                driver = FeedbackSimulator(
                    limits, profile["tool_z_mm"], powered=args.sim_feedback == "powered"
                )
            else:
                from .hardware import Hardware

                driver = Hardware(profile, limits, args.mode == "live")
            controllers[name] = Controller(driver, args.mode, limits)
    except (OSError, RuntimeError) as exc:
        for ctrl in controllers.values():
            ctrl.driver.close()
        parser.exit(1, f"{name.upper()} 臂 · {profile['can']} 接口初始化失败 · {exc}\n")
    except Exception:
        for ctrl in controllers.values():
            ctrl.driver.close()
        raise
    if args.check:
        try:
            if not check_feedback(controllers):
                parser.exit(
                    1, "网页接管条件未满足，请按各臂提示核实。现场使能和网页控制权分开判断。\n"
                )
        finally:
            for ctrl in controllers.values():
                ctrl.driver.close()
        return
    key = secrets.token_urlsafe(24) if args.cameras or args.mode != "sim" else ""
    url = f"http://127.0.0.1:{args.port}/" + ("#" + key if key else "")
    label = "live 仿真反馈（无 CAN、无相机）" if args.sim_feedback else args.mode
    print(f"PiPER · {label} · {'/'.join(names).upper()}\n{url}", flush=True)
    web.run_app(
        app_for(controllers, profiles, cameras, key),
        host="127.0.0.1",
        port=args.port,
        access_log=None,
        print=None,
    )
