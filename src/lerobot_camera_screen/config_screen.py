from dataclasses import dataclass

from lerobot.cameras import CameraConfig


@CameraConfig.register_subclass("screen")
@dataclass
class ScreenCameraConfig(CameraConfig):
    """A part of the screen as a camera, for example RobotStudio's 3D view.

    region is [left, top, width, height] in screen pixels; find it with
        python -m lerobot_camera_screen.pick
    The captured part is scaled to width x height (the image size LeRobot stores).
    Keep the region the same shape (for example 4:3 for 640x480), or the image is stretched.
    """

    region: list[int] | None = None  # None: the whole monitor
    monitor: int = 1  # mss numbering: 1 is the main monitor

    def __post_init__(self) -> None:
        if self.fps is None:
            self.fps = 30
        if self.width is None or self.height is None:
            self.width, self.height = 640, 480
        if self.region is not None and len(self.region) != 4:
            raise ValueError(f"region must be [left, top, width, height], got {self.region}")
