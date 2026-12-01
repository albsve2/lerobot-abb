from dataclasses import dataclass

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("gofa_keyboard")
@dataclass
class GoFaKeyboardConfig(TeleoperatorConfig):
    # The teleoperator asks the controller over RWS where the joints are and what the
    # limits are, because LeRobot never shows a teleoperator the robot's observations.
    rws_url: str = "https://127.0.0.1:80"
    rws_user: str = "Default User"
    rws_password: str = "robotics"

    speed_deg_s: float = 15.0  # joint speed while a key is held
    slow_factor: float = 0.2  # speed multiplier while Shift is held
    joint_limit_margin_deg: float = 2.0  # same margin as the robot uses

    # H drives all joints back to this pose, for resetting between episodes.
    # None: the pose the robot had when teleoperation started.
    home_deg: list[float] | None = None
    home_speed_deg_s: float = 30.0  # speed of the joint that has the farthest to go

    # Name of the gripper's close output, the same as the robot's gripper_close_signal.
    # Set it to get gripper.pos in the actions, toggled with Space. None: no gripper.
    gripper_signal: str | None = None
