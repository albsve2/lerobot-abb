"""Jog GoFa from the keyboard and produce absolute joint targets.

Cartesian mode (the default) moves the tool in straight lines in the robot's base
frame and keeps its orientation:

    W / S       forward / back (x, away from / toward the robot)
    A / D       left / right (y, seen from behind the robot)
    Up / Down   up / down (z)

Joint mode moves one joint at a time:

    1 ... 6     select joint (and switch to joint mode)
    Up / Down   move the selected joint

In both modes:

    C           switch to Cartesian mode
    Shift       slow, for fine positioning
    Space       open / close the gripper (when gripper_signal is set)
    H           drive back to the home pose (any motion key stops it)

Both modes send joint angles, so the robot, its safety layers and the dataset are the
same either way. Cartesian targets are turned into joints with lerobot_robot_abb's
inverse kinematics, starting from the current joints, so the arm never jumps to
another configuration. A step it cannot make (out of reach, a joint limit, too close
to a singularity) is refused and the arm stays where it is.

The layout avoids the keys lerobot-record listens to itself: Left / Right / Esc and
n (next), r (re-record), q (quit). In lerobot-record, use H during the reset time and
Right to start the next episode once the robot is home.

The keys are read globally (pynput), so they also act when the terminal is not in
focus. Do not type in other windows while the robot is connected.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from typing import Any

import numpy as np
from lerobot.teleoperators import Teleoperator
from lerobot_robot_abb.kinematics import fk, ik, outside_box_mm
from lerobot_robot_abb.rws import RwsClient

from .config_gofa_keyboard import GoFaKeyboardConfig

JOINT_NAMES = [f"j{i}" for i in range(1, 7)]

log = logging.getLogger(__name__)

# Keys that move the tool in Cartesian mode: key -> (axis, sign).
CARTESIAN_KEYS = {"w": (0, +1), "s": (0, -1), "a": (1, +1), "d": (1, -1)}


def key_direction(held, up: bool, down: bool, view_yaw_deg: float = 0.0) -> list[float]:
    """Base-frame direction for the held W/A/S/D keys and Up/Down.

    With view_yaw_deg 0, W is +x and A is +y. The angle turns W/S and A/D together
    about z, so the keys can match how the operator sees the table: 180 turns W into
    -x and A into -y."""
    x = y = 0.0
    for k in held:
        axis, sign = CARTESIAN_KEYS[k]
        if axis == 0:
            x += sign
        else:
            y += sign
    c, s = math.cos(math.radians(view_yaw_deg)), math.sin(math.radians(view_yaw_deg))
    return [c * x - s * y, s * x + c * y, float(int(up) - int(down))]
MAX_JOINT_STEP_DEG = 3.0  # per call; more means the arm is near a singularity


class GoFaKeyboard(Teleoperator):
    config_class = GoFaKeyboardConfig
    name = "gofa_keyboard"

    def __init__(self, config: GoFaKeyboardConfig):
        super().__init__(config)
        self.config = config
        self.target: list[float] | None = None
        self.limits: list[tuple[float, float]] | None = None
        self.selected = 0  # index of the selected joint, 0 = joint 1
        self._up = False
        self._down = False
        self._shift = False
        self._lock = threading.Lock()
        self._listener = None
        self._last_time: float | None = None
        self._rws: RwsClient | None = None
        self.gripper_closed: bool | None = None
        self._space = False  # held keys repeat on_press, so toggle on the first press only
        self.home: list[float] | None = None
        self.homing = False
        if config.mode not in ("cartesian", "joint"):
            raise ValueError(f"mode must be 'cartesian' or 'joint', not {config.mode!r}")
        self.mode = config.mode
        self._held: set[str] = set()  # Cartesian keys held down
        self._orientation: np.ndarray | None = None  # kept while jogging in Cartesian mode
        self._last_refusal = 0.0

    @property
    def action_features(self) -> dict:
        ft = {f"{j}.pos": float for j in JOINT_NAMES}
        if self.config.gripper_signal is not None:
            ft["gripper.pos"] = float
        return ft

    @property
    def feedback_features(self) -> dict:
        return {}

    @property
    def is_connected(self) -> bool:
        return self._rws is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def connect(self, calibrate: bool = True) -> None:
        self._rws = RwsClient(self.config.rws_url, self.config.rws_user, self.config.rws_password)
        self.limits = self._rws.joint_limits_deg()  # also checks that RWS answers
        # The start position is read at the first get_action(), not here: lerobot-record
        # connects the teleoperator before the robot, and connecting the robot can
        # restart RAPID. Only once the loop runs is the robot where it will stay.
        self.target = None
        self.gripper_closed = None
        self.homing = False
        self.mode = self.config.mode
        self._held.clear()
        self._orientation = None
        self._start_listener()

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def _start_listener(self) -> None:
        from pynput import keyboard  # imported here: needs a desktop session

        shift_keys = {keyboard.Key.shift, keyboard.Key.shift_l, keyboard.Key.shift_r}

        def on_press(key):
            with self._lock:
                if key in shift_keys:
                    self._shift = True
                elif key == keyboard.Key.up:
                    self._up = True
                    self.homing = False
                elif key == keyboard.Key.down:
                    self._down = True
                    self.homing = False
                elif _char(key) in CARTESIAN_KEYS:
                    self._held.add(_char(key))
                    self.homing = False
                elif _char(key) == "c":
                    if self.mode != "cartesian":
                        log.info("Cartesian mode")
                    self.mode = "cartesian"
                    self._orientation = None
                elif key == keyboard.Key.space:
                    if not self._space and self.gripper_closed is not None:
                        self.toggle_gripper()
                    self._space = True
                elif getattr(key, "char", None) in ("h", "H"):
                    if not self.homing:
                        log.info("Driving home")
                    self.homing = True
                elif _char(key) in tuple("123456"):
                    self.selected = int(key.char) - 1
                    self.mode = "joint"
                    log.info("Joint mode, joint %d", self.selected + 1)

        def on_release(key):
            with self._lock:
                if key in shift_keys:
                    self._shift = False
                elif key == keyboard.Key.up:
                    self._up = False
                elif key == keyboard.Key.down:
                    self._down = False
                elif key == keyboard.Key.space:
                    self._space = False
                elif _char(key) in CARTESIAN_KEYS:
                    self._held.discard(_char(key))

        self._listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        self._listener.start()

    def get_action(self) -> dict[str, Any]:
        if self.target is None:
            # First call: start exactly where the robot stands now.
            self.target = self._rws.joint_positions_deg()
            log.info("Teleop starts at %s", [round(v, 2) for v in self.target])
            self.home = list(self.config.home_deg or self.target)
            if self.config.home_on_start and self.config.home_deg is not None:
                log.info("Driving home")
                with self._lock:
                    self.homing = True
            if self.config.gripper_signal is not None:
                self.gripper_closed = self._rws.get_signal(self.config.gripper_signal) == 1
        now = time.perf_counter()
        # Time since the last call, capped so a pause never turns into a big jump.
        dt = 0.0 if self._last_time is None else min(now - self._last_time, 0.1)
        self._last_time = now
        with self._lock:
            direction = int(self._up) - int(self._down)
            joint, shift, homing, mode = self.selected, self._shift, self.homing, self.mode
            xyz = key_direction(self._held, self._up, self._down, self.config.view_yaw_deg)
        if homing:
            self._orientation = None  # the home pose has its own orientation
            if self.step_home(dt):
                with self._lock:
                    self.homing = False
                log.info("Home")
        elif mode == "cartesian":
            self.step_cartesian(xyz, shift, dt)
        else:
            self._orientation = None
            self.step(joint, direction, shift, dt)
        action = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, self.target)}
        if self.config.gripper_signal is not None:
            action["gripper.pos"] = float(self.gripper_closed)
        return action

    def toggle_gripper(self) -> None:
        """Called from the key thread. Only flips the wish; the robot does the writing."""
        self.gripper_closed = not self.gripper_closed
        log.info("Gripper %s", "close" if self.gripper_closed else "open")

    def step(self, joint: int, direction: int, shift: bool, dt: float) -> None:
        """Move one joint's target for dt seconds. Separate for testing."""
        speed = self.config.speed_deg_s * (self.config.slow_factor if shift else 1.0)
        m = self.config.joint_limit_margin_deg
        lo, hi = self.limits[joint]
        value = self.target[joint] + direction * speed * dt
        new = list(self.target)
        new[joint] = min(max(value, lo + m), hi - m)
        if self._leaves_workspace(new):
            self._refuse("the workspace limit")
            return
        self.target = new

    def _leaves_workspace(self, new: list[float]) -> bool:
        """True if new puts the tool outside the workspace box and further out than now.
        Moving back towards the box is always allowed."""
        lo, hi = self.config.workspace_min_mm, self.config.workspace_max_mm
        if not lo and not hi:
            return False
        after = outside_box_mm(new, self._tool_m, lo, hi)
        return after > 0.0 and after >= outside_box_mm(self.target, self._tool_m, lo, hi) - 1e-6

    def _refuse(self, why: str) -> None:
        now = time.monotonic()
        if now - self._last_refusal > 2.0:
            log.warning("Cannot move further that way: %s. Try another direction, "
                        "or H to go home.", why)
            self._last_refusal = now

    @property
    def _tool_m(self) -> np.ndarray:
        return np.asarray(self.config.tool_mm, dtype=float) / 1000.0

    def tool_position_mm(self) -> list[float] | None:
        """Where the steered point is now, in the base frame. None before the first action."""
        if self.target is None:
            return None
        return list(fk(self.target, self._tool_m)[0] * 1000.0)

    def step_cartesian(self, xyz: list[float], shift: bool, dt: float) -> bool:
        """Move the tool along the direction xyz (base frame) for dt seconds, keeping its
        orientation. Separate for testing. False if the step was refused."""
        tool = self._tool_m
        p, R = fk(self.target, tool)
        if self._orientation is None:
            self._orientation = R
        d = np.asarray(xyz, dtype=float)
        if not d.any() or dt <= 0.0:
            return True
        speed = self.config.linear_speed_mm_s / 1000.0
        speed *= self.config.slow_factor if shift else 1.0
        goal = p + d / np.linalg.norm(d) * speed * dt
        q, pos_err, rot_err = ik(self.target, goal, self._orientation, tool)
        m = self.config.joint_limit_margin_deg
        why = None
        if pos_err > 1e-3 or rot_err > 0.01:
            why = "out of reach"
        elif max(abs(a - b) for a, b in zip(q, self.target)) > MAX_JOINT_STEP_DEG:
            why = "too close to a singularity"
        elif any(not lo + m <= v <= hi - m for v, (lo, hi) in zip(q, self.limits)):
            why = "a joint limit"
        elif self._leaves_workspace(list(q)):
            why = "the workspace limit"
        if why is not None:
            self._refuse(why)
            return False
        self.target = [float(v) for v in q]
        return True

    def step_home(self, dt: float) -> bool:
        """Move all joints toward home so that they arrive together. True when there."""
        diffs = [h - t for h, t in zip(self.home, self.target)]
        largest = max(abs(d) for d in diffs)
        max_step = self.config.home_speed_deg_s * dt
        if largest <= max_step:
            self.target = list(self.home)
            return True
        scale = max_step / largest
        self.target = [t + d * scale for t, d in zip(self.target, diffs)]
        return False

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        pass

    def disconnect(self) -> None:
        if self._listener is not None:
            self._listener.stop()
            self._listener = None
        self._rws = None
        self.target = None
        self.gripper_closed = None


def _char(key) -> str | None:
    """The key's character in lower case (Shift gives upper case), or None."""
    c = getattr(key, "char", None)
    return c.lower() if c else None
