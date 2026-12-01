"""Jog GoFa joint by joint from the keyboard and produce absolute joint targets.

    1 ... 6     select joint
    Up / Down   move the selected joint
    Shift       slow, for fine positioning
    Space       open / close the gripper (when gripper_signal is set)
    H           drive back to the home pose (Up or Down stops it)

The layout avoids the keys lerobot-record listens to itself: Left / Right / Esc and
n (next), r (re-record), q (quit). In lerobot-record, use H during the reset time and
Right to start the next episode once the robot is home.

The keys are read globally (pynput), so they also act when the terminal is not in
focus. Do not type in other windows while the robot is connected.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Any

from lerobot.teleoperators import Teleoperator
from lerobot_robot_abb.rws import RwsClient

from .config_gofa_keyboard import GoFaKeyboardConfig

JOINT_NAMES = [f"j{i}" for i in range(1, 7)]

log = logging.getLogger(__name__)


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
                elif key == keyboard.Key.space:
                    if not self._space and self.gripper_closed is not None:
                        self.toggle_gripper()
                    self._space = True
                elif getattr(key, "char", None) in ("h", "H"):
                    if not self.homing:
                        log.info("Driving home")
                    self.homing = True
                elif getattr(key, "char", None) in tuple("123456"):
                    self.selected = int(key.char) - 1
                    log.info("Selected joint %d", self.selected + 1)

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

        self._listener = keyboard.Listener(on_press=on_press, on_release=on_release)
        self._listener.start()

    def get_action(self) -> dict[str, Any]:
        if self.target is None:
            # First call: start exactly where the robot stands now.
            self.target = self._rws.joint_positions_deg()
            log.info("Teleop starts at %s", [round(v, 2) for v in self.target])
            self.home = list(self.config.home_deg or self.target)
            if self.config.gripper_signal is not None:
                self.gripper_closed = self._rws.get_signal(self.config.gripper_signal) == 1
        now = time.perf_counter()
        # Time since the last call, capped so a pause never turns into a big jump.
        dt = 0.0 if self._last_time is None else min(now - self._last_time, 0.1)
        self._last_time = now
        with self._lock:
            direction = int(self._up) - int(self._down)
            joint, shift, homing = self.selected, self._shift, self.homing
        if homing:
            if self.step_home(dt):
                with self._lock:
                    self.homing = False
                log.info("Home")
        else:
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
        self.target[joint] = min(max(value, lo + m), hi - m)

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
