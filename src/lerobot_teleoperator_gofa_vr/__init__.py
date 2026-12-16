"""VR teleoperator for ABB GoFa: a Meta Quest controller steers the tool.

Registered as the ``gofa_vr`` teleoperator type. It is imported by lerobot_robot_abb,
which LeRobot discovers. The ``teleop`` package (pip install 'lerobot-robot-abb[vr]')
is only needed when the teleoperator connects, so importing this module never needs it.
"""

from .config_gofa_vr import GoFaVRConfig
from .gofa_vr import GoFaVR

__all__ = ["GoFaVR", "GoFaVRConfig"]
