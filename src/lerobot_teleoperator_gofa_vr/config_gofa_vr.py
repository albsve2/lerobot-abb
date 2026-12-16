from dataclasses import dataclass, field

from lerobot.teleoperators import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("gofa_vr")
@dataclass
class GoFaVRConfig(TeleoperatorConfig):
    # The teleoperator asks the controller over RWS where the joints are and what the
    # limits are, because LeRobot never shows a teleoperator the robot's observations.
    rws_url: str = "https://127.0.0.1:80"
    rws_user: str = "Default User"
    rws_password: str = "robotics"

    # The web page the headset opens is served from this PC over HTTPS: open
    # https://<this PC's IP>:<port> in the Quest browser. 0.0.0.0 listens on every network.
    host: str = "0.0.0.0"
    port: int = 4443

    # Turns the controller's directions about the base z axis, so that "forward for the
    # operator" is the right direction for the robot. The same setting as gofa_keyboard:
    # 0: pushing the hand forward moves the tool along +x. 180: along -x.
    view_yaw_deg: float = 0.0
    # Follow the hand's rotation as well as its position. False keeps the tool's
    # orientation from when the grip was pressed, as in the keyboard's Cartesian mode.
    follow_rotation: bool = True

    # The tool never moves or turns faster than this, however fast the hand does.
    max_speed_mm_s: float = 150.0
    max_rot_deg_s: float = 45.0
    # Messages older than this count as lost: the tool holds, and the grip must be
    # released and pressed again before it follows.
    stale_timeout_s: float = 0.2
    # The controller button held to move: "trigger" (index finger) or "grip" (the
    # side button). The other one opens and closes the gripper.
    move_button: str = "trigger"
    # The left thumbstick turns the gripper about its own axis (joint 6) up to this
    # fast, also with follow_rotation off. 0 turns it off.
    stick_turn_deg_s: float = 45.0
    # Joint mode (X on the left controller switches): Y picks the joint, the left
    # thumbstick turns it up to this fast.
    joint_speed_deg_s: float = 20.0
    # Linear mode: the right thumbstick moves the tool forward/back and left/right as
    # the operator sees the table, the left thumbstick's up/down moves it up and
    # down, up to this fast. 0 turns it off.
    jog_speed_mm_s: float = 80.0
    # A controller that moves further than this between two messages (about 10 ms)
    # has lost and regained tracking: the tool holds until the grip is pressed again.
    jump_mm: float = 50.0
    jump_deg: float = 35.0

    # The point that is steered, in tool0's frame (z out of the flange), millimetres.
    tool_mm: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    # The same workspace box as the robot's (base frame, mm, for the tool point).
    workspace_min_mm: list[float] | None = None
    workspace_max_mm: list[float] | None = None
    joint_limit_margin_deg: float = 2.0  # same margin as the robot uses

    # A drives all joints back to this pose. None: the pose at the first action.
    home_deg: list[float] | None = None
    home_speed_deg_s: float = 30.0  # speed of the joint that has the farthest to go
    home_on_start: bool = False

    # Name of the gripper's close output, the same as the robot's gripper_close_signal.
    # Set it to get gripper.pos in the actions, toggled with the trigger. None: no gripper.
    gripper_signal: str | None = None
