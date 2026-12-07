"""Screen camera without a screen: mss is replaced by a fake that returns known pixels."""

import numpy as np
import pytest

from lerobot_camera_screen import ScreenCamera, ScreenCameraConfig
from lerobot_camera_screen import screen as screen_mod
from lerobot_camera_screen.pick import lock_aspect, region_from_box


class FakeMss:
    monitors = [
        {"left": 0, "top": 0, "width": 1920, "height": 1080},  # all monitors
        {"left": 0, "top": 0, "width": 1920, "height": 1080},  # monitor 1
    ]

    def __init__(self):
        self.areas = []

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def grab(self, area):
        self.areas.append(area)
        img = np.zeros((area["height"], area["width"], 4), np.uint8)
        img[..., 2] = 255  # red, in BGRA order
        img[..., 3] = 255
        return img


@pytest.fixture
def fake(monkeypatch):
    sct = FakeMss()
    monkeypatch.setattr(screen_mod, "_make_mss", lambda: sct)
    return sct


def test_frames_are_rgb_and_scaled(fake):
    cam = ScreenCamera(ScreenCameraConfig(region=[100, 200, 800, 600]))
    cam.connect()
    try:
        frame = cam.async_read(timeout_ms=10000)
        assert frame.shape == (480, 640, 3)
        assert frame.dtype == np.uint8
        assert tuple(frame[0, 0]) == (255, 0, 0)  # red stays red
        assert fake.areas[0] == {"left": 100, "top": 200, "width": 800, "height": 600}
    finally:
        cam.disconnect()
    assert not cam.is_connected


def test_async_read_returns_new_frames(fake):
    cam = ScreenCamera(ScreenCameraConfig(region=[0, 0, 64, 48], fps=100))
    cam.connect()
    try:
        cam.async_read(timeout_ms=10000)
        before = len(fake.areas)
        cam.async_read(timeout_ms=10000)
        assert len(fake.areas) > before  # waited for a fresh grab
        assert cam.read_latest().shape == (480, 640, 3)
    finally:
        cam.disconnect()


def test_whole_monitor_without_region(fake):
    cam = ScreenCamera(ScreenCameraConfig())
    assert cam.read().shape == (480, 640, 3)
    assert fake.areas[0]["width"] == 1920


def test_capture_error_reaches_the_reader(monkeypatch):
    class Broken(FakeMss):
        def grab(self, area):
            raise OSError("screen locked")

    monkeypatch.setattr(screen_mod, "_make_mss", Broken)
    cam = ScreenCamera(ScreenCameraConfig(region=[0, 0, 64, 48]))
    with pytest.raises(RuntimeError, match="screen locked"):
        cam.connect()
    cam.disconnect()


def test_bad_region():
    with pytest.raises(ValueError):
        ScreenCameraConfig(region=[1, 2, 3])


def test_lock_aspect_and_region():
    assert lock_aspect(10, 10, 410, 100, 4 / 3) == (410, 310)  # 400 wide -> 300 high
    assert lock_aspect(500, 500, 400, 480, 4 / 3) == (400, 425)  # dragging up-left
    assert region_from_box(400, 425, 500, 500, left=1920, top=0) == [2320, 425, 100, 75]


def test_lerobot_builds_the_camera():
    """What lerobot-record does with --robot.cameras="{ front: {type: screen, ...} }"."""
    from lerobot.cameras import CameraConfig
    from lerobot.cameras.utils import make_cameras_from_configs

    cfg = CameraConfig.get_choice_class("screen")(region=[0, 0, 800, 600])
    cams = make_cameras_from_configs({"front": cfg})
    assert type(cams["front"]).__name__ == "ScreenCamera"


def test_gofa_features_with_screen_camera():
    from lerobot_robot_abb import GoFa, GoFaConfig

    robot = GoFa(GoFaConfig(cameras={"front": ScreenCameraConfig(region=[0, 0, 800, 600])}))
    assert robot.observation_features["front"] == (480, 640, 3)
