"""Capture part of the screen as a LeRobot camera.

Made for training against a simulation, such as RobotStudio: the policy sees the virtual
robot the way it will later see the real one through a real camera.

A background thread grabs frames at the configured fps, so reading never waits for the
capture. The region must stay visible on screen: a window on top of it is recorded too.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Any

import numpy as np
from lerobot.cameras import Camera

from .config_screen import ScreenCameraConfig

log = logging.getLogger(__name__)


def _make_mss():
    try:
        import mss
    except ImportError as err:
        raise ImportError('The screen camera needs mss: pip install -e ".[sim]"') from err
    return mss.mss()


class ScreenCamera(Camera):
    def __init__(self, config: ScreenCameraConfig):
        super().__init__(config)
        self.config = config
        self._frame: np.ndarray | None = None
        self._frame_time = 0.0
        self._frame_id = 0
        self._read_id = 0
        self._cond = threading.Condition()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: Exception | None = None

    def __str__(self) -> str:
        return f"ScreenCamera(region={self.config.region})"

    @property
    def is_connected(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @staticmethod
    def find_cameras() -> list[dict[str, Any]]:
        with _make_mss() as sct:
            return [
                {"type": "screen", "id": i, "name": f"Monitor {i}", **mon}
                for i, mon in enumerate(sct.monitors) if i > 0
            ]

    # ---- capture ----

    def _area(self, sct) -> dict[str, int]:
        if self.config.region is None:
            mon = sct.monitors[self.config.monitor]
            return {k: mon[k] for k in ("left", "top", "width", "height")}
        left, top, width, height = self.config.region
        return {"left": left, "top": top, "width": width, "height": height}

    def _convert(self, bgra: np.ndarray) -> np.ndarray:
        """Screen pixels (BGRA) to the RGB image LeRobot expects, at width x height."""
        import cv2

        rgb = cv2.cvtColor(bgra, cv2.COLOR_BGRA2RGB)
        if rgb.shape[1] != self.width or rgb.shape[0] != self.height:
            rgb = cv2.resize(rgb, (self.width, self.height), interpolation=cv2.INTER_AREA)
        return rgb

    def _loop(self) -> None:
        period = 1.0 / self.fps
        try:
            # mss holds per-thread handles on Windows, so it is created in this thread.
            with _make_mss() as sct:
                area = self._area(sct)
                next_time = time.perf_counter()
                while not self._stop.is_set():
                    frame = self._convert(np.asarray(sct.grab(area)))
                    with self._cond:
                        self._frame = frame
                        self._frame_time = time.perf_counter()
                        self._frame_id += 1
                        self._cond.notify_all()
                    next_time += period
                    delay = next_time - time.perf_counter()
                    if delay > 0:
                        time.sleep(delay)
                    else:
                        next_time = time.perf_counter()  # fell behind: do not try to catch up
        except Exception as err:  # reported by the readers
            self._error = err
            log.error("Screen capture stopped: %s", err)

    # ---- Camera interface ----

    def connect(self, warmup: bool = True) -> None:
        self._stop.clear()
        self._error = None
        self._thread = threading.Thread(target=self._loop, name="screen-camera", daemon=True)
        self._thread.start()
        self.async_read(timeout_ms=2000)  # fails here if capture does not work
        log.info("%s connected", self)

    def read(self) -> np.ndarray:
        with _make_mss() as sct:
            return self._convert(np.asarray(sct.grab(self._area(sct))))

    def async_read(self, timeout_ms: float = 200) -> np.ndarray:
        """The next frame not returned before, waiting for it if needed."""
        with self._cond:
            if not self._cond.wait_for(
                lambda: self._frame_id > self._read_id or self._error is not None,
                timeout=timeout_ms / 1000,
            ):
                raise TimeoutError(f"{self}: no new frame within {timeout_ms} ms")
            if self._error is not None:
                raise RuntimeError(f"{self}: capture failed: {self._error}")
            self._read_id = self._frame_id
            return self._frame

    def read_latest(self, max_age_ms: int = 500) -> np.ndarray:
        with self._cond:
            if self._frame is None:
                raise RuntimeError(f"{self}: no frame captured yet")
            age_ms = (time.perf_counter() - self._frame_time) * 1000
            if age_ms > max_age_ms:
                raise TimeoutError(f"{self}: latest frame is {age_ms:.0f} ms old")
            return self._frame

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
