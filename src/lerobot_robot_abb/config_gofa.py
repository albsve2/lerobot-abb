from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("gofa")
@dataclass
class GoFaConfig(RobotConfig):
    # Network: the controller sends EGM packets to this PC on egm_port.
    egm_port: int = 6510

    # RWS lets connect() restart RAPID if EGM is stuck. None turns this off.
    # Virtual controller in RobotStudio: "https://127.0.0.1:80". Real OmniCore: its IP.
    rws_url: str | None = None
    rws_user: str = "Default User"
    rws_password: str = "robotics"

    # Robot model, selects joint limits and URDF later on.
    model: str = "gofa12"  # "gofa5" or "gofa12"

    # Safety limits applied before anything reaches the EGM thread.
    max_joint_step_deg: float = 2.0  # largest allowed change per action
    # Speed may change at most this fast, so a joint never jumps from rest to full speed
    # (smooth start and stop even when a policy jumps). Set to 0 to turn it off.
    max_joint_accel_deg_s2: float = 200.0
    # Joint limits (lower, upper) in degrees. Read from the controller via RWS when
    # rws_url is set; give them here to use without RWS. Targets stay this far inside.
    joint_limits_deg: list[tuple[float, float]] | None = None
    joint_limit_margin_deg: float = 2.0
    # Workspace box for the tool point, in the robot's base frame, millimetres:
    # [x, y, z] corners. A step that would take the tool further outside is refused and
    # the arm stays, for example to keep a policy out of the table. Needs model gofa12.
    workspace_min_mm: list[float] | None = None
    workspace_max_mm: list[float] | None = None
    tool_mm: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])  # point in tool0
    watchdog_timeout_s: float = 0.2  # hold position if no new target arrives in time

    # Connection health.
    connect_timeout_s: float = 30.0  # how long connect() waits for EGM to start running
    restart_after_s: float = 3.0  # EGM stuck this long while packets arrive: restart via RWS
    feedback_timeout_s: float = 0.1  # older feedback than this counts as lost
    # If EGM stops during a run (needs rws_url), restart RAPID and carry on, at most this
    # many times per connection. The robot holds still meanwhile. 0 turns it off.
    max_recoveries: int = 3
    # Let connect() switch the motors on via RWS (stop RAPID, Motors On, start RAPID).
    # Only from "motors off", never from a safety or emergency stop, never during a run.
    motors_on: bool = False
    # Drive to this pose (joint degrees) at the end of connect(), with the gripper open,
    # so that recording or a policy always starts from the same place. All joints
    # arrive together; the joint with the farthest to go moves at start_speed_deg_s.
    # None: start wherever the robot stands.
    start_deg: list[float] | None = None
    start_speed_deg_s: float = 20.0
    # Log every action: what was asked for and what was sent. For finding problems.
    log_targets: bool = False

    # Gripper on controller I/O, written and read through RWS (needs rws_url).
    # None means no gripper: gripper.pos is then left out of actions and observations.
    gripper_close_signal: str | None = None  # output, 1 closes
    gripper_open_signal: str | None = None  # output kept opposite to close, if wired
    gripper_closed_signal: str | None = None  # input(s) 1 when closed, "a,b" = any, "!a" = 0
    # Outputs set once at connect, e.g. "ZG_DO3=1,ZG_DO5=0,ZG_DO6=1,ZG_DO7=0" (Zimmer)
    gripper_init_signals: str | None = None

    cameras: dict[str, CameraConfig] = field(default_factory=dict)

    # For experiments: hand the policy observations this much older than they are, to
    # see what latency costs. 0 is normal. See examples/rollout_latency.py.
    observation_delay_ms: float = 0.0
