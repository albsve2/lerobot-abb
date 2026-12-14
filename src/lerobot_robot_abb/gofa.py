"""GoFa as a LeRobot robot, joint mode.

Action and observation: six joint angles in degrees (j1.pos ... j6.pos), plus
gripper.pos (0.0 open, 1.0 closed) when a gripper is configured, plus cameras.
Cartesian mode comes in a later phase.
"""

from __future__ import annotations

import logging
import math
import time
from collections import deque
from functools import cached_property
from typing import Any

from lerobot.cameras.utils import make_cameras_from_configs
from lerobot.robots import Robot

from .config_gofa import GoFaConfig
from .egm import EgmClient
from .gripper import RwsGripper
from .kinematics import outside_box_mm
from .rws import RwsClient

log = logging.getLogger(__name__)

JOINT_NAMES = [f"j{i}" for i in range(1, 7)]


class EgmNotRunningError(RuntimeError):
    """EGM stopped using our targets, or the controller went quiet."""


class MotorsOffError(EgmNotRunningError):
    """The motors are off (or a stop is active), so EGM cannot run."""


_MOTORS_HINT = (
    " Switch the motors on (RobotStudio: Control Panel; real robot: FlexPendant), or set"
    " --robot.motors_on=true to let connect() do it. If they went off by themselves,"
    " check the event log first: a protective stop needs a person to look."
)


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
                config.gripper_init_signals,
            )
        self.cameras = make_cameras_from_configs(config.cameras)
        self._connected = False
        self._recoveries = 0  # EGM restarts during this connection
        self._last_target: list[float] | None = None
        self._velocity = [0.0] * 6  # deg/s per joint, as sent
        self._last_action_time: float | None = None
        # time.monotonic() of the oldest camera frame in the last observation, or of the
        # joint reading without cameras. Read by lerobot_robot_abb.latency.
        self.frame_time: float | None = None
        self._delayed: deque[tuple[float, dict[str, Any]]] = deque()
        self._last_nan_warning = float("-inf")
        self._last_workspace_warning = float("-inf")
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
        # Cameras first: starting a camera can take seconds and stall Python, and EGM
        # ends its session when the PC does not answer for 1 s (CommTimeout in
        # LeRobotEGM.mod). Once EGM runs, nothing slow happens before the control loop.
        for cam in self.cameras.values():
            cam.connect()
        try:
            self._connect_controller()
        except BaseException:
            for cam in self.cameras.values():
                if cam.is_connected:
                    cam.disconnect()
            raise
        self._connected = True
        self.configure()

    def _connect_controller(self) -> None:
        self.egm.start()
        self._recoveries = 0
        self._start_egm(may_switch_motors_on=self.config.motors_on)
        self._restart_motion()
        if self.rws is not None:
            self.joint_limits_deg = self.rws.joint_limits_deg()
        if self.joint_limits_deg is None:
            log.warning("No joint limits: set rws_url or joint_limits_deg. "
                        "Only the controller's own limits protect the robot.")
        if self.gripper is not None:
            self.gripper.connect()
        if self.config.start_deg is not None:
            if self.gripper is not None:
                self.gripper.command(False)
            self.move_to(self.config.start_deg, self.config.start_speed_deg_s)

    def move_to(self, joints_deg: list[float], speed_deg_s: float = 20.0,
                timeout_s: float = 120.0) -> None:
        """Drive to a joint pose and wait until the robot is there. All joints arrive
        together. The usual safety layers apply. Raises TimeoutError if not there in
        timeout_s; the robot then holds where it is."""
        goal = [float(v) for v in joints_deg]
        if len(goal) != 6:
            raise ValueError(f"move_to needs 6 joint angles, got {len(goal)}")
        fps = 30.0
        names = [f"{j}.pos" for j in JOINT_NAMES]
        target = list(self.egm.get_feedback())
        log.info("Driving to the start pose %s", [round(v, 1) for v in goal])
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            diffs = [g - t for g, t in zip(goal, target)]
            largest = max(abs(d) for d in diffs)
            step = speed_deg_s / fps
            target = goal if largest <= step else [
                t + d * step / largest for t, d in zip(target, diffs)]
            self.send_action(dict(zip(names, target)))
            actual = self.egm.get_feedback()
            if target == goal and max(abs(a - g) for a, g in zip(actual, goal)) < 0.1:
                log.info("At the start pose")
                return
            time.sleep(1 / fps)
        raise TimeoutError(f"Did not reach the start pose in {timeout_s:.0f} s")

    @property
    def is_calibrated(self) -> bool:
        return True  # ABB robots are calibrated on the controller

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def disconnect(self) -> None:
        self.egm.stop()
        if self.gripper is not None:
            self.gripper.disconnect()
        for cam in self.cameras.values():
            cam.disconnect()
        self._delayed.clear()
        self._connected = False

    # ---- control ----

    def _start_egm(self, may_switch_motors_on: bool) -> None:
        """Bring EGM to MCI_RUNNING. Never moves the robot: until EGM runs, the EGM thread
        answers with the robot's own position, and RAPID's main has no motion of its own."""
        if self.rws is None:
            self.egm.wait_until_running(self.config.connect_timeout_s)
            return
        state = self.rws.controller_state()
        if state != "motoron":
            if not (may_switch_motors_on and state == "motoroff"):
                raise MotorsOffError(f"Controller state is '{state}', EGM needs the motors "
                                     f"on.{_MOTORS_HINT}")
            log.info("Motors are off: switching them on via RWS (motors_on=true)")
            self.rws.stop_rapid()  # the controller refuses Motors On while RAPID runs
            self.rws.motors_on()
            self.rws.restart_rapid()
        try:
            self.egm.wait_until_running(self.config.restart_after_s)
        except TimeoutError:
            # Known controller behaviour: after the PC stops answering, EGM stays
            # MCI_STOPPED and RAPID cannot see it. A fresh RAPID start fixes it.
            self.rws.restart_rapid()
            self.egm.wait_until_running(self.config.connect_timeout_s)

    def _egm_problem(self) -> str | None:
        age = self.egm.feedback_age()
        if age > self.config.feedback_timeout_s:
            return f"No EGM packets for {age:.2f} s. Has RAPID stopped?"
        if self.egm.mci_state != "MCI_RUNNING":
            return f"EGM reports {self.egm.mci_state}: the robot is not following targets."
        return None

    def _check_egm(self) -> None:
        problem = self._egm_problem()
        if problem is None:
            return
        if self.rws is None or self._recoveries >= self.config.max_recoveries:
            raise EgmNotRunningError(problem)
        # Restart RAPID and carry on. The robot holds still meanwhile, and motors are
        # never switched on here: if they went off during a run, a person should look.
        self._recoveries += 1
        log.warning("%s Recovering (%d of %d): restarting RAPID, the robot holds still.",
                    problem, self._recoveries, self.config.max_recoveries)
        self._start_egm(may_switch_motors_on=False)
        self._restart_motion()
        log.info("EGM running again")

    def _restart_motion(self) -> None:
        """Continue from where the robot really is, at rest, so nothing can jump."""
        self._last_target = self.egm.get_feedback()
        self._velocity = [0.0] * 6
        self._last_action_time = None

    def get_observation(self) -> dict[str, Any]:
        self._check_egm()
        joints = self.egm.get_feedback()
        obs = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, joints)}
        if self.gripper is not None:
            obs["gripper.pos"] = self.gripper.state()
        frame_time = time.monotonic()
        for name, cam in self.cameras.items():
            obs[name] = cam.async_read()
            frame_time = min(frame_time, self._frame_monotonic(cam))
        if self.config.observation_delay_ms > 0:
            return self._delay(frame_time, obs)
        self.frame_time = frame_time
        return obs

    @staticmethod
    def _frame_monotonic(cam: Any) -> float:
        """When the camera delivered its latest frame, in time.monotonic().

        LeRobot's cameras stamp frames with time.perf_counter(), which has another zero
        on Windows. Cameras without a stamp count as read just now.
        """
        stamp = getattr(cam, "latest_timestamp", None)
        now = time.monotonic()
        if stamp is None:
            return now
        return now - max(0.0, time.perf_counter() - stamp)

    def _delay(self, frame_time: float, obs: dict[str, Any]) -> dict[str, Any]:
        """Return the newest observation at least observation_delay_ms old."""
        self._delayed.append((frame_time, obs))
        cutoff = time.monotonic() - self.config.observation_delay_ms / 1000.0
        while len(self._delayed) > 1 and self._delayed[1][0] <= cutoff:
            self._delayed.popleft()
        self.frame_time, old = self._delayed[0]
        return old

    def _outside_workspace_mm(self, joints_deg: list[float]) -> float:
        """How far the tool point is outside the workspace box, 0 when inside."""
        return outside_box_mm(joints_deg, [v / 1000.0 for v in self.config.tool_mm],
                              self.config.workspace_min_mm, self.config.workspace_max_mm)

    def send_action(self, action: dict[str, Any]) -> dict[str, Any]:
        self._check_egm()
        asked = [float(action[f"{j}.pos"]) for j in JOINT_NAMES]
        current = self._last_target or self.egm.get_feedback()
        now = time.perf_counter()
        if self._last_action_time is None or now - self._last_action_time > 0.2:
            self._velocity = [0.0] * 6  # first action, or after a pause: start from rest
            dt = 1 / 30
        else:
            dt = max(now - self._last_action_time, 1e-3)
        self._last_action_time = now

        # Safety layer 0: a NaN or infinite value means "stay where you are".
        goal = [g if math.isfinite(g) else c for g, c in zip(asked, current)]
        if goal != asked and now - self._last_nan_warning > 5.0:
            self._last_nan_warning = now  # once per 5 s, a broken policy repeats it
            log.warning("Non-finite action %s: holding those joints. Often a joint "
                        "that never moved in the dataset (std 0): see "
                        "examples/floor_stats.py", asked)

        # Safety layer 1: keep every target inside the joint limits, with a margin.
        if self.joint_limits_deg is not None:
            m = self.config.joint_limit_margin_deg
            goal = [min(max(g, lo + m), hi - m)
                    for g, (lo, hi) in zip(goal, self.joint_limits_deg)]

        # Safety layer 2: limit how far one action may move each joint.
        step = self.config.max_joint_step_deg
        delta = [max(-step, min(step, g - c)) for g, c in zip(goal, current)]

        # Safety layer 3: limit acceleration. Speed changes gradually, and each joint
        # brakes in time to stop at its goal instead of stopping dead.
        accel = self.config.max_joint_accel_deg_s2
        if accel > 0:
            dv = accel * dt
            for i, (d, g, c) in enumerate(zip(delta, goal, current)):
                v_want = d / dt
                # Fastest speed that can still stop at g: this step's distance plus the
                # braking distance v^2 / 2a must fit in what is left.
                rest = abs(g - c)
                v_brake = accel * (-dt + math.sqrt(dt * dt + 2 * rest / accel))
                v_want = math.copysign(min(abs(v_want), v_brake), v_want)
                v_prev = self._velocity[i]
                v = max(v_prev - dv, min(v_prev + dv, v_want))
                delta[i] = v * dt
        safe = [c + d for c, d in zip(current, delta)]
        self._velocity = [d / dt for d in delta]

        # Safety layer 4: keep the tool inside the workspace box. A step that takes it
        # further outside is refused; steps back towards the box are always allowed, so a
        # robot that starts outside can get in.
        if self.config.workspace_min_mm or self.config.workspace_max_mm:
            outside_now = self._outside_workspace_mm(current)
            outside_next = self._outside_workspace_mm(safe)
            if outside_next > 0.0 and outside_next >= outside_now - 1e-6:
                safe = list(current)
                self._velocity = [0.0] * 6
                if now - self._last_workspace_warning > 2.0:
                    self._last_workspace_warning = now
                    log.warning("Workspace limit: holding, the tool would be %.0f mm "
                                "outside the box", outside_next)

        if self.config.log_targets:
            log.info("asked %s sent %s", [round(v, 2) for v in asked],
                     [round(v, 2) for v in safe])
        self.egm.set_target(safe)
        self._last_target = safe
        sent = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, safe)}

        # Binary gripper: 0.5 and above closes. A missing key keeps the last command.
        if self.gripper is not None:
            if "gripper.pos" in action:
                self.gripper.command(float(action["gripper.pos"]) >= 0.5)
            sent["gripper.pos"] = float(self.gripper.commanded)
        return sent
