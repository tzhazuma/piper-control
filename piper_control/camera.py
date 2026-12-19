"""A single shared, demand-driven RGB stream. Always serve the latest frame."""

from collections import deque
import io
import logging
import threading
import time


def devices():
    import pyrealsense2 as rs

    return {
        d.get_info(rs.camera_info.serial_number): d.get_info(rs.camera_info.name)
        for d in rs.context().query_devices()
    }


# Serialize USB stream initialization only. Once open, each camera captures
# independently so that a lost wrist camera cannot stall the other previews.
_start_lock = threading.Lock()


class Camera:
    def __init__(self, name, serial):
        self.name, self.serial = name, serial
        self.frame = None
        self.history = deque(maxlen=24)
        self.error = ""
        self.requested = 0
        self.thread = None
        self.stop = threading.Event()
        self.retry = 0

    def get(self):
        now = time.monotonic()
        self.requested = now
        if now >= self.retry and (not self.thread or not self.thread.is_alive()):
            self.error = ""
            self.thread = threading.Thread(target=self._capture, daemon=True)
            self.thread.start()
        frame = self.frame
        if frame and now - frame[0] < 0.55:
            return frame
        return None

    def has_frame(self, stamp):
        return self.frame is not None and stamp in tuple(self.history)

    def _capture(self):
        pipe = None
        try:
            import pyrealsense2 as rs
            from PIL import Image

            cfg = rs.config()
            cfg.enable_device(self.serial)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
            stream = rs.pipeline()
            with _start_lock:
                if self.stop.is_set():
                    return
                if self.serial not in devices():
                    raise RuntimeError("未检测到设备")
                stream.start(cfg)
                pipe = stream
            last = 0
            last_number = None
            while not self.stop.is_set() and time.monotonic() - self.requested < 4:
                color = pipe.wait_for_frames(1800).get_color_frame()
                now = time.monotonic()
                if not color or now - last < 0.062 or color.get_frame_number() == last_number:
                    continue
                last, last_number = now, color.get_frame_number()
                out = io.BytesIO()
                Image.frombytes("RGB", (640, 480), bytes(color.get_data())).save(
                    out, format="JPEG", quality=80
                )
                self.history.append(now)
                self.frame = (now, out.getvalue())
        except Exception as exc:
            logging.warning("相机 %s / %s: %s", self.name, self.serial, exc)
            self.error = "相机不可用，请检查接线或占用"
            self.retry = time.monotonic() + 3
        finally:
            self.frame = None
            if pipe is not None:
                pipe.stop()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(3)
