from dataclasses import dataclass, field

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("gofa_keyboard")
@dataclass
class GoFaKeyboardConfig(TeleoperatorConfig):
    # The teleoperator asks the controller over RWS where the joints are and what the
    # limits are, because LeRobot never shows a teleoperator the robot's observations.
    rws_url: str = "https://127.0.0.1:80"
    rws_user: str = "Default User"
    rws_password: str = "robotics"

    # "cartesian": W/S, A/D and Up/Down move the tool in a straight line, orientation kept.
    # "joint": 1 to 6 picks a joint, Up/Down moves it. C and 1 to 6 switch while running.
    mode: str = "cartesian"
    linear_speed_mm_s: float = 200.0  # tool speed while a key is held, Cartesian mode
    # Turns W/S and A/D about the base z axis, so that the keys follow how the operator
    # sees the table. 0: W is +x and A is +y. 180: W is -x and A is -y. 90: W is +y.
    view_yaw_deg: float = 0.0
    # The point that is steered, in tool0's frame (z out of the flange), millimetres.
    # [0, 0, 0] is the flange. A 120 mm pointer straight out is [0, 0, 120].
    tool_mm: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    # The same workspace box as the robot's (base frame, mm, for the tool point). Steps
    # that leave it are refused here too, so the target never runs off past a limit the
    # robot is holding at. None: no limit on that side.
    workspace_min_mm: list[float] | None = None
    workspace_max_mm: list[float] | None = None

    speed_deg_s: float = 15.0  # joint speed while a key is held
    slow_factor: float = 0.2  # speed multiplier while Shift is held
    joint_limit_margin_deg: float = 2.0  # same margin as the robot uses

    # H drives all joints back to this pose, for resetting between episodes.
    # None: the pose the robot had when teleoperation started.
    home_deg: list[float] | None = None
    home_speed_deg_s: float = 30.0  # speed of the joint that has the farthest to go
    # Drive to home_deg by itself as soon as teleoperation starts, as if H was pressed.
    # Any movement key stops it. Under lerobot-record the drive is part of episode 0:
    # wait for "Home", then press Left to record that episode again from home.
    home_on_start: bool = False

    # Name of the gripper's close output, the same as the robot's gripper_close_signal.
    # Set it to get gripper.pos in the actions, toggled with Space. None: no gripper.
    gripper_signal: str | None = None
