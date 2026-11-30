from dataclasses import dataclass, field

from lerobot.cameras import CameraConfig
from lerobot.robots import RobotConfig


@RobotConfig.register_subclass("gofa")
@dataclass
class GoFaConfig(RobotConfig):
    # Network: the controller sends EGM packets to this PC on egm_port.
    egm_port: int = 6510
    controller_ip: str = "192.168.125.1"  # used for RWS

    # Robot model, selects joint limits and URDF later on.
    model: str = "gofa12"  # "gofa5" or "gofa12"

    # Safety limits applied before anything reaches the EGM thread.
    max_joint_step_deg: float = 2.0  # largest allowed change per action
    watchdog_timeout_s: float = 0.2  # hold position if no new target arrives in time

    # Connection health.
    connect_timeout_s: float = 30.0  # how long connect() waits for EGM to start running
    feedback_timeout_s: float = 0.1  # older feedback than this counts as lost

    cameras: dict[str, CameraConfig] = field(default_factory=dict)
