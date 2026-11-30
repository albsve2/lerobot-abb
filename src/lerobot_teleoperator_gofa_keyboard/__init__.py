"""Keyboard teleoperator for ABB GoFa, one joint at a time.

LeRobot auto-discovers installed packages whose name starts with ``lerobot_teleoperator_``.
Importing this module registers the ``gofa_keyboard`` teleoperator type.
"""

from .config_gofa_keyboard import GoFaKeyboardConfig
from .gofa_keyboard import GoFaKeyboard

__all__ = ["GoFaKeyboard", "GoFaKeyboardConfig"]
