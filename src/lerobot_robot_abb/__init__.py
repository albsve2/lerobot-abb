"""LeRobot plugin for ABB robots over EGM.

LeRobot imports every installed distribution whose name starts with ``lerobot_robot_``
(the distribution is called lerobot_robot_abb, with underscores, for that reason).
Importing this module registers the ``gofa`` robot type, and also the ``gofa_keyboard``
teleoperator and the ``screen`` camera, which live in the same distribution and would
not be found on their own.
"""

from .config_gofa import GoFaConfig
from .gofa import GoFa

import lerobot_camera_screen  # noqa: E402, F401  registers the screen camera
import lerobot_teleoperator_gofa_keyboard  # noqa: E402, F401  registers gofa_keyboard

__all__ = ["GoFa", "GoFaConfig"]
