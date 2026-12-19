"""Check the selected SocketCAN links before opening either SDK interface."""

import json
import re
import subprocess
import sys
import time

from .hardware import verify_usb

IP = "/usr/sbin/ip"
BITRATE = 1_000_000


class LinkError(RuntimeError):
    """Actionable startup failure, before any arm command."""


def inspect_link(profile):
    port = profile["can"]
    if not re.fullmatch(r"can[0-9]+", port):
        raise LinkError(f"{port} 不是有效的 PiPER CAN 接口名")
    try:
        verify_usb(port, profile["serial"])
    except (OSError, RuntimeError) as exc:
        raise LinkError(f"{port} 设备不存在或 USB 身份不匹配，请检查适配器和接线 ({exc})") from exc
    try:
        result = subprocess.run(
            [IP, "-details", "-json", "link", "show", "dev", port],
            text=True,
            capture_output=True,
            timeout=3,
            check=True,
        )
        link = json.loads(result.stdout)[0]
        if link["ifname"] != port or link["linkinfo"]["info_kind"] != "can":
            raise LinkError(f"{port} 不是物理 CAN 接口")
        info = link["linkinfo"]["info_data"]
        up = "UP" in link["flags"]
        state = info["state"]
        rate = info.get("bittiming", {}).get("bitrate")
        operstate = link["operstate"]
    except (
        OSError,
        subprocess.SubprocessError,
        ValueError,
        KeyError,
        IndexError,
        TypeError,
    ) as exc:
        raise LinkError(f"{port} 无法读取 ip -details 链路状态 ({exc})") from exc
    if not up and operstate == "DOWN" and state == "STOPPED":
        return False
    if not up or operstate != "UP" or state != "ERROR-ACTIVE" or rate != BITRATE:
        raise LinkError(
            f"{port} 状态异常 ({operstate}, {state}, bitrate={rate})。"
            "未重置接口，请现场检查总线和 1 Mbit/s 配置"
        )
    return True


def start_down_link(profile):
    port = profile["can"]
    # Only ip gets privileges. sudo reads the password from the user's own TTY.
    for args in (["type", "can", "bitrate", str(BITRATE)], ["up"]):
        if inspect_link(profile):
            return
        try:
            subprocess.run(
                ["/usr/bin/sudo", "--", IP, "link", "set", "dev", port, *args], check=True
            )
        except (OSError, subprocess.CalledProcessError) as exc:
            raise LinkError(f"{port} 启动失败，请确认 SSH 已加 -t 且本机 sudo 验证成功") from exc


def prepare_links(profiles, *, activate=False):
    # Finish verifying both adapters before making any changes.
    down = [profile for profile in profiles.values() if not inspect_link(profile)]
    if down:
        names = ", ".join(p["can"] for p in down)
        if not activate or not sys.stdin.isatty():
            raise LinkError(
                f"{names} 为 DOWN，需在交互终端配置 1 Mbit/s 并启动。"
                "可通过 ssh -t 运行 ./run.sh --mode observe --arm "
                + ("both" if len(profiles) == 2 else next(iter(profiles)))
                + " --setup-can --check"
            )
        print(
            f"{names} 为 DOWN，准备通过 sudo 设置 1 Mbit/s 并启用 CAN 接口。此步骤不使能电机。",
            flush=True,
        )
        for profile in down:
            start_down_link(profile)
    for name, profile in profiles.items():
        # The driver may need a moment to report the new operational state.
        for attempt in range(10):
            if inspect_link(profile):
                break
            if attempt == 9:
                raise LinkError(f"{profile['can']} 仍为 DOWN，请检查 USB 和 CAN 接线")
            time.sleep(0.05)
        print(f"{name.upper()} 臂 · {profile['can']} · USB 匹配 · UP · {BITRATE} bit/s", flush=True)
