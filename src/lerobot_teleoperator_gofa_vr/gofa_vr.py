"""Steer GoFa's tool with a Meta Quest controller and produce absolute joint targets.

The headset opens a web page served from this PC (WebXR in the Quest browser, through
the ``teleop`` package), which streams the right controller's pose and buttons over a
websocket, about 100 times a second. Nothing is installed on the headset.

Right controller:

    Grip (middle finger)     hold to move: the tool follows the hand, in position and
                             rotation. Release to stop; press again to carry on from
                             where the hand is then, like lifting a mouse.
    Trigger (index finger)   open / close the gripper (when gripper_signal is set)
    A                        drive back to the home pose (grip stops it)
    B                        the episode succeeded (an event for HIL-SERL, see below)
    Thumbstick left / right  scale 0.2 to 1.0, for fine motion

The tool never moves faster than max_speed_mm_s or turns faster than max_rot_deg_s,
however fast the hand does. Goals are turned into joints with lerobot_robot_abb's
inverse kinematics, starting from the current joints, and a step that cannot be made
(out of reach, a joint limit, too close to a singularity, out of the workspace box) is
refused, exactly as in the keyboard teleoperator.

For LeRobot's human-in-the-loop training (HIL-SERL), get_teleop_events() reports the
grip as an intervention (the human has taken over) and B as a successful end of the
episode, the same events the gamepad and keyboard teleoperators give.

The tool holds when the grip is released, when no message has arrived for
stale_timeout_s (headset off, Wi-Fi lost, page closed), and when tracking jumps. After
a dropout or a jump, the grip must be released and pressed again before the tool moves.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np
from lerobot.teleoperators import Teleoperator
from lerobot.teleoperators.utils import TeleopEvents
from lerobot_robot_abb.cartesian import leaves_workspace, solve_step
from lerobot_robot_abb.kinematics import fk
from lerobot_robot_abb.rws import RwsClient

from .config_gofa_vr import GoFaVRConfig
from .mapping import Clutch, is_jump, limit_step, rot_z, webxr_to_base

JOINT_NAMES = [f"j{i}" for i in range(1, 7)]

log = logging.getLogger(__name__)


class GoFaVR(Teleoperator):
    config_class = GoFaVRConfig
    name = "gofa_vr"

    def __init__(self, config: GoFaVRConfig):
        super().__init__(config)
        self.config = config
        self.target: list[float] | None = None
        self.limits: list[tuple[float, float]] | None = None
        self._rws: RwsClient | None = None
        self._lock = threading.Lock()
        # Written by the server thread in feed(), read by get_action().
        self._message: dict | None = None
        self._message_time: float | None = None
        self._hand: tuple[np.ndarray, np.ndarray] | None = None
        self._jumped = False
        self.clutch = Clutch()
        self.gripper_closed: bool | None = None
        self._last_gripper_word: str | None = None
        self._a_was = False
        self._b_was = False
        self.home: list[float] | None = None
        self.homing = False
        self._last_time: float | None = None
        self._last_refusal = 0.0
        self.refused: str | None = None  # last refusal, for the status line
        self._server = None
        self._thread: threading.Thread | None = None
        # "linear": the tool follows the hand. "joint": the left stick turns one joint.
        self.mode = "linear"
        self.joint = 5  # index of the joint the stick turns in joint mode (j6)
        self._x_was = False
        self._y_was = False
        self.moving = False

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
        # As in gofa_keyboard, the start position is read at the first get_action():
        # lerobot-record connects the teleoperator before the robot.
        self.target = None
        self.gripper_closed = None
        self.homing = False
        self.clutch.reset()
        if self._thread is None:
            self._start_server()

    def calibrate(self) -> None:
        pass

    def configure(self) -> None:
        pass

    def _start_server(self) -> None:
        try:
            from teleop import Teleop
        except ImportError as e:
            raise ImportError("gofa_vr needs the teleop package: "
                              "pip install 'lerobot-robot-abb[vr]'") from e
        import teleop

        from lerobot_teleoperator_gofa_vr.frontend import make_frontend

        page = make_frontend(Path(teleop.__file__).parent, self.config.move_button)
        self._server = Teleop(host=self.config.host, port=self.config.port,
                              frontend_dir=str(page) if page else None)
        logging.getLogger("teleop").propagate = False  # it prints its own lines once
        app = getattr(self._server, "_Teleop__app", None)  # the package's FastAPI app
        if app is not None:
            app.add_api_route("/status", lambda: {"lines": self.status_lines(),
                                                  "help": self.help_lines()},
                              methods=["GET"])
        self._server.subscribe(lambda _pose, message: self.feed(message))
        self._thread = threading.Thread(target=self._server.run, daemon=True,
                                        name="gofa_vr-server")
        self._thread.start()
        log.info("VR server on port %d: open https://<this PC's IP>:%d in the Quest "
                 "browser and accept the certificate warning", self.config.port,
                 self.config.port)

    def feed(self, message: dict, now: float | None = None) -> None:
        """One message from the headset. Called by the server thread, and by tests."""
        now = time.perf_counter() if now is None else now
        try:
            hand = webxr_to_base(message["position"], message["orientation"],
                                 self.config.view_yaw_deg)
        except (KeyError, TypeError, ValueError):
            return  # not a pose message
        with self._lock:
            if self._hand is not None and is_jump(
                    *self._hand, *hand, self.config.jump_mm / 1000.0, self.config.jump_deg):
                self._jumped = True
            self._hand = hand
            self._message = message
            self._message_time = now

    def _snapshot(self, now: float):
        """Latest message, the hand's pose (None if too old) and whether tracking jumped
        since the last call."""
        with self._lock:
            message, hand, jumped = self._message, self._hand, self._jumped
            self._jumped = False
            age = math.inf if self._message_time is None else now - self._message_time
        if age > self.config.stale_timeout_s:
            hand = None
        return message or {}, hand, jumped, age

    def message_age(self) -> float:
        with self._lock:
            if self._message_time is None:
                return math.inf
            return time.perf_counter() - self._message_time

    def get_action(self, now: float | None = None) -> dict[str, Any]:
        now = time.perf_counter() if now is None else now
        if self.target is None:
            # First call: start exactly where the robot stands now.
            self.target = self._rws.joint_positions_deg()
            log.info("VR teleop starts at %s", [round(v, 2) for v in self.target])
            self.home = list(self.config.home_deg or self.target)
            self.homing = self.config.home_on_start and self.config.home_deg is not None
            if self.config.gripper_signal is not None:
                self.gripper_closed = self._rws.get_signal(self.config.gripper_signal) == 1
        # Time since the last call, capped so a pause never turns into a big jump.
        dt = 0.0 if self._last_time is None else min(now - self._last_time, 0.1)
        self._last_time = now

        message, hand, jumped, _ = self._snapshot(now)
        grip = bool(message.get("move", False)) and hand is not None
        self._buttons(message, grip)
        self._mode_buttons(message, hand is not None)
        self.moving = False

        if self.homing:
            self.clutch.reset()
            if self.step_home(dt):
                self.homing = False
                log.info("Home")
        elif self.mode == "joint":
            self.clutch.reset()
            rate = self._stick(message, hand) * self.config.joint_speed_deg_s
            if rate:
                self.moving = self.step_joint(self.joint, rate * dt)
        else:
            p, R = fk(self.target, self._tool_m)
            turn = self._stick_turn_deg(message, hand) * dt
            scale = min(max(float(message.get("scale", 1.0)), 0.2), 1.0)
            jog = self._jog_m_s(message, hand) * dt * scale
            if self.clutch.anchor is not None:
                # keep sticks' moves while the hand also moves: shift what the hand
                # is relative to
                if turn:
                    self.clutch.anchor.tool_R = self.clutch.anchor.tool_R @ rot_z(turn)
                if jog.any():
                    self.clutch.anchor.tool_p = self.clutch.anchor.tool_p + jog
            goal = self.clutch.update(hand, grip, (p, R), scale,
                                      self.config.follow_rotation, jumped)
            sticks = bool(turn) or bool(jog.any())
            if goal is None and sticks:
                goal = (p + jog, R @ rot_z(turn))
            if goal is not None:
                self.moving = self.step_toward(goal, dt) and (grip or sticks)

        action = {f"{j}.pos": v for j, v in zip(JOINT_NAMES, self.target)}
        if self.config.gripper_signal is not None:
            action["gripper.pos"] = float(self.gripper_closed)
        return action

    def _jog_m_s(self, message: dict, hand) -> np.ndarray:
        """Tool velocity from the thumbsticks in the base frame, m/s.

        Right stick: forward/back and left/right as the operator faces, like the
        hand. B held: up, A held: down. The view turn (view_yaw_deg) applies.
        """
        speed = self.config.jog_speed_mm_s / 1000.0
        if not speed:
            return np.zeros(3)
        rx = self._stick(message, hand, "rightStickX")
        ry = self._stick(message, hand, "rightStickY")
        up = 0.0
        if hand is not None:
            up = float(bool(message.get("reservedButtonB", False))) \
                - float(bool(message.get("reservedButtonA", False)))
        if not (rx or ry or up):
            return np.zeros(3)
        # A stick pushed forward reads negative; WebXR has x right, y up, -z forward.
        v, _ = webxr_to_base({"x": rx, "y": up, "z": ry}, {"x": 0, "y": 0, "z": 0, "w": 1},
                             self.config.view_yaw_deg)
        return v * speed

    @staticmethod
    def _stick(message: dict, hand, key: str = "leftStickX") -> float:
        """A thumbstick axis, -1..1, 0 inside the dead zone or without a live headset."""
        if hand is None:
            return 0.0
        try:
            x = float(message.get(key, 0.0))
        except (TypeError, ValueError):
            return 0.0
        if not math.isfinite(x) or abs(x) < 0.2:  # dead zone: a resting stick drifts
            return 0.0
        return max(-1.0, min(1.0, x))

    def _stick_turn_deg(self, message: dict, hand) -> float:
        """Turn speed of the gripper about its axis from the left thumbstick, deg/s."""
        return self._stick(message, hand) * self.config.stick_turn_deg_s

    def _mode_buttons(self, message: dict, live: bool) -> None:
        """X switches between linear and joint mode, Y picks the next joint."""
        x = live and bool(message.get("leftX", False))
        y = live and bool(message.get("leftY", False))
        if x and not self._x_was:
            self.mode = "joint" if self.mode == "linear" else "linear"
            self.clutch.reset()
            log.info("Mode: %s", self.mode_text())
        if y and not self._y_was and self.mode == "joint":
            self.joint = (self.joint + 1) % 6
            log.info("Mode: %s", self.mode_text())
        self._x_was, self._y_was = x, y

    def mode_text(self) -> str:
        return "linear" if self.mode == "linear" else f"joint j{self.joint + 1}"

    def step_joint(self, index: int, delta_deg: float) -> bool:
        """Turn one joint by delta_deg, within its limits and the workspace box.
        False if refused."""
        new = list(self.target)
        new[index] += delta_deg
        why = None
        if self.limits is not None:
            lo, hi = self.limits[index]
            m = self.config.joint_limit_margin_deg
            if not lo + m <= new[index] <= hi - m:
                why = "a joint limit"
        if why is None and leaves_workspace(new, self.target, self._tool_m,
                                            self.config.workspace_min_mm,
                                            self.config.workspace_max_mm):
            why = "the workspace limit"
        self.refused = why
        if why is not None:
            return False
        self.target = new
        return True

    def status_lines(self) -> list[str]:
        """What the headset shows: mode, motion, gripper, why it holds, the buttons."""
        age = self.message_age()
        if self.homing:
            state = "HOME"
        elif self.moving:
            state = "MOVE"
        else:
            state = "hold"
        lines = [f"{self.mode_text().upper()}   {state}"]
        if self.gripper_closed is not None:
            lines.append("gripper " + ("CLOSED" if self.gripper_closed else "open"))
        why = self.clutch.reason or self.refused
        lines.append(f"stop: {why}" if why else ("no data" if math.isinf(age) else
                                                  f"{age * 1000:.0f} ms"))
        lines.append("Left trigger: help    L-stick click: home")
        return lines

    def help_lines(self) -> list[str]:
        """Every control, for the help page in the headset."""
        move, grip = ("Trigger", "Grip") if self.config.move_button == "trigger" \
            else ("Grip", "Trigger")
        return [
            "Controls",
            "Right hand, linear mode:",
            f"  {move} (hold)  tool follows your hand",
            "  Thumbstick  forward/back, left/right",
            "  B / A (hold)  up / down",
            "  Stick click  scale 1 / 0.5 / 0.25",
            f"  {grip}  open / close gripper",
            "Left hand:",
            "  Thumbstick  turn gripper (joint 6)",
            "  X  linear / joint mode",
            "  Y  joint mode: next joint",
            "  Stick click  drive home",
            "  Grip  episode done (recording)",
            "  Trigger  open / close this help",
            "Joint mode: left stick turns the joint.",
            "After a tracking jump: release, press again.",
        ]

    def _buttons(self, message: dict, grip: bool) -> None:
        """A click on the left stick starts homing, moving stops it. The web page toggles its
        gripper word on each trigger press; every change toggles the gripper here."""
        a = bool(message.get("leftStickClick", False))
        if a and not self._a_was and not grip:
            if not self.homing:
                log.info("Driving home")
            self.homing = True
        self._a_was = a
        if grip and self.homing:
            self.homing = False
        word = message.get("gripper")
        if word in ("open", "close"):
            if (self._last_gripper_word is not None and word != self._last_gripper_word
                    and self.gripper_closed is not None):
                self.gripper_closed = not self.gripper_closed
                log.info("Gripper %s", "close" if self.gripper_closed else "open")
            self._last_gripper_word = word

    def get_teleop_events(self, now: float | None = None) -> dict[TeleopEvents, bool]:
        """Events for LeRobot's human-in-the-loop training (HIL-SERL): the grip held on a
        live headset is an intervention, and a press of the left grip ends the episode as a
        success."""
        now = time.perf_counter() if now is None else now
        with self._lock:
            message = self._message or {}
            age = math.inf if self._message_time is None else now - self._message_time
        live = age <= self.config.stale_timeout_s
        b = live and bool(message.get("leftGrip", False))
        success = b and not self._b_was
        self._b_was = b
        return {
            TeleopEvents.IS_INTERVENTION: live and bool(message.get("move", False)),
            TeleopEvents.TERMINATE_EPISODE: success,
            TeleopEvents.SUCCESS: success,
            TeleopEvents.RERECORD_EPISODE: False,
        }

    @property
    def _tool_m(self) -> np.ndarray:
        return np.asarray(self.config.tool_mm, dtype=float) / 1000.0

    def tool_position_mm(self) -> list[float] | None:
        """Where the steered point is now, in the base frame. None before the first action."""
        if self.target is None:
            return None
        return list(fk(self.target, self._tool_m)[0] * 1000.0)

    def step_toward(self, goal: tuple[np.ndarray, np.ndarray], dt: float) -> bool:
        """Move the tool toward the goal for dt seconds, within the speed limits.
        Separate for testing. False if the step was refused."""
        if dt <= 0.0:
            return True
        tool = self._tool_m
        p, R = fk(self.target, tool)
        p_next, R_next = limit_step(p, R, goal[0], goal[1],
                                    self.config.max_speed_mm_s / 1000.0 * dt,
                                    math.radians(self.config.max_rot_deg_s) * dt)
        q, why = solve_step(self.target, p_next, R_next, tool, self.limits,
                            self.config.joint_limit_margin_deg,
                            self.config.workspace_min_mm, self.config.workspace_max_mm)
        self.refused = why
        if why is not None:
            now = time.monotonic()
            if now - self._last_refusal > 2.0:
                log.warning("Cannot move further that way: %s. Move the hand back, or "
                            "press A to go home.", why)
                self._last_refusal = now
            return False
        self.target = q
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
        # The server thread is a daemon and stops with the program; the teleop package
        # has no way to stop it earlier. A new connect() reuses it.
        self._rws = None
        self.target = None
        self.gripper_closed = None
        self.clutch.reset()
