"""LeRobot plugin for ABB robots over EGM.

LeRobot auto-discovers installed packages whose name starts with ``lerobot_robot_``.
Importing this module registers the ``gofa`` robot type.
"""

from .config_gofa import GoFaConfig
from .gofa import GoFa

__all__ = ["GoFa", "GoFaConfig"]
