"""GoFa as a LeRobot robot, joint mode.

Action and observation: six joint angles in degrees (j1.pos ... j6.pos), plus
gripper.pos (0.0 open, 1.0 closed) when a gripper is configured, plus cameras.
Cartesian mode comes in a later phase.
"""

from __future__ import annotations

import logging
from functools import cached_property
from typing import Any

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots import Robot

from .config_gofa import GoFaConfig
from .egm import EgmClient
from .gripper import RwsGripper
from .rws import RwsClient

log = logging.getLogger(__name__)

JOINT_NAMES = [f"j{i}" for i in range(1, 7)]


class EgmNotRunningError(RuntimeError):
    """EGM stopped using our targets, or the controller went quiet."""


class GoFa(Robot):
    config_class = GoFaConfig
    name = "gofa"
    # All actions are .pos targets and the EGM thread keeps answering with the last one,
    # so LeRobot's rollout may hold the robot in place when a policy falls behind.
    supports_position_hold = True

    def __init__(self, config: GoFaConfig):
        super().__init__(config)
        self.config = config
        self.egm = EgmClient(config.egm_port, config.watchdog_timeout_s)
        self.rws = (
            RwsClient(config.rws_url, config.rws_user, config.rws_password)
            if config.rws_url else None
        )
        self.gripper = None
        if config.gripper_close_signal is not None:
            if self.rws is None:
                raise ValueError("gripper_close_signal needs rws_url: the gripper runs via RWS")
            # Own RWS session, so the gripper's background reads never share one with connect().
            self.gripper = RwsGripper(
                RwsClient(config.rws_url, config.rws_user, config.rws_password),
                config.gripper_close_signal,
                config.gripper_open_signal,
                config.gripper_closed_signal,
            )
        self.cameras = make_cameras_from_configs(config.cameras)
        self._connected = False
        self._last_target: list[float] | None = None
        self.joint_limits_deg = config.joint_limits_deg

    # ---- features LeRobot uses to build datasets and policies ----

    @property
    def _joint_ft(self) -> dict[str, type]:
        return {f"{j}.pos": float for j in JOINT_NAMES}

    @property
    def _gripper_ft(self) -> dict[str, type]:
        return {"gripper.pos": float} if self.gripper is not None else {}

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {
            name: (cfg.height, cfg.width, 3) for name, cfg in self.config.cameras.items()
        }

    @cached_property
    def observation_features(self) -> dict:
        return {**self._joint_ft, **self._gripper_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict:
        return {**self._joint_ft, **self._gripper_ft}

    # ---- lifecycle ----

    @property
    def is_connected(self) -> bool:
        return self._connected and all(cam.is_connected for cam in self.cameras.values())

    def connect(self, calibrate: bool = True) -> None:
        self.egm.start()
        # Wait until EGM is really using our targets, not just streaming positions.
        # Until then the EGM thread answers with the robot's own position, so nothing moves.
        if self.rws is not None:
            try:
                self.egm.wait_until_running(self.config.restart_after_s)
            except TimeoutError:
                # Known controller behaviour: after the PC stops answering, EGM stays
                # MCI_STOPPED and RAPID cannot see it. A fresh RAPID start fixes it.
                self.rws.restart_rapid()
                self.egm.wait_until_running(self.config.connect_timeout_s)
        else:
            self.egm.wait_until_running(self.config.connect_timeout_s)
        self._last_target = self.egm.get_feedback()  # start from where the robot is
        if self.rws is not None:
            self.joint_limits_deg = self.rws.joint_limits_deg()
        if self.joint_limits_deg is None:
            log.warning("No joint limits: set rws_url or joint_limits_deg. "
                        "Only the controller's own limits protect the robot.")
        if self.gripper is not None:
            self.gripper.connect()
        for cam in self.cameras.values():
            cam.connect()
        self._connected = True
        self.configure()

    @property
    def is_calibrated(self) -> bool:
        return True  # ABB robots are calibrated on the controller

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass  # later: start RAPID and switch motors on via RWS

    def disconnect(self) -> None:
        self.egm.stop()
        if self.gripper is not None:
            self.gripper.disconnect()
        for cam in self.cameras.values():
            cam.disconnect()
        self._connected = False

    # ---- control ----

    def _check_egm(self) -> None:
        age = self.egm.feedback_age()
        if age > self.config.feedback_timeout_s:
            raise EgmNotRunningError(f"No EGM packets for {age:.2f} s. Has RAPID stopped?")
        if self.egm.mci_state != "MCI_RUNNING":
            raise EgmNotRunningError(
                f"EGM reports {self.egm.mci_state}: the robot is not following targets."
            )

    def get_observation(self) -> dict[str, Any]:
        self._check_egm()
        joints = self.egm.get_feedback()
        obs = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, joints)}
        if self.gripper is not None:
            obs["gripper.pos"] = self.gripper.state()
        for name, cam in self.cameras.items():
            obs[name] = cam.async_read()
        return obs

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        self._check_egm()
        goal = [float(action[f"{j}.pos"]) for j in JOINT_NAMES]
        current = self._last_target or self.egm.get_feedback()

        # Safety layer 1: keep every target inside the joint limits, with a margin.
        if self.joint_limits_deg is not None:
            m = self.config.joint_limit_margin_deg
            goal = [min(max(g, lo + m), hi - m)
                    for g, (lo, hi) in zip(goal, self.joint_limits_deg)]

        # Safety layer 2: limit how far one action may move each joint.
        step = self.config.max_joint_step_deg
        safe = [c + max(-step, min(step, g - c)) for g, c in zip(goal, current)]

        self.egm.set_target(safe)
        self._last_target = safe
        sent = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, safe)}

        # Binary gripper: 0.5 and above closes. A missing key keeps the last command.
        if self.gripper is not None:
            if "gripper.pos" in action:
                self.gripper.command(float(action["gripper.pos"]) >= 0.5)
            sent["gripper.pos"] = float(self.gripper.commanded)
        return sent
