"""A part of the screen as a LeRobot camera, for training against a simulation.

LeRobot auto-discovers installed packages whose name starts with ``lerobot_camera_``.
Importing this module registers the ``screen`` camera type.
"""

from .config_screen import ScreenCameraConfig
from .screen import ScreenCamera

__all__ = ["ScreenCamera", "ScreenCameraConfig"]
