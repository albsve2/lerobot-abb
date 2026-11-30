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
    # Joint limits (lower, upper) in degrees. Read from the controller via RWS when
    # rws_url is set; give them here to use without RWS. Targets stay this far inside.
    joint_limits_deg: list[tuple[float, float]] | None = None
    joint_limit_margin_deg: float = 2.0
    watchdog_timeout_s: float = 0.2  # hold position if no new target arrives in time

    # Connection health.
    connect_timeout_s: float = 30.0  # how long connect() waits for EGM to start running
    restart_after_s: float = 3.0  # EGM stuck this long while packets arrive: restart via RWS
    feedback_timeout_s: float = 0.1  # older feedback than this counts as lost

    cameras: dict[str, CameraConfig] = field(default_factory=dict)
