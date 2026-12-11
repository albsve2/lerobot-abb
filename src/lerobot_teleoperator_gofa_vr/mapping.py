"""From a VR controller's pose to a goal for GoFa's tool, as pure functions.

No network, no robot: everything here is tested on its own.

Frames
------
WebXR gives the controller's pose in metres in a frame where x points right, y up and
z back toward the operator (RUB, "local-floor": fixed to the room when the session
starts). The robot's base frame has z up. ``webxr_to_base`` turns WebXR into a frame
where x is forward for the operator, y left and z up (FLU), then turns that about z by
``view_yaw_deg``, so that "forward for the operator" is the right direction for the
robot. It is the same setting as the keyboard teleoperator's: with 0, pushing the hand
forward moves the tool along +x.

Clutch
------
The tool only follows while the grip button is held. At the press, the controller's
pose and the tool's pose are stored (the anchor). While held, the goal is the tool's
anchor pose plus the hand's motion since the press, both in position and in rotation:

    p_goal = p_tool0 + s * (p_hand - p_hand0)
    R_goal = (R_hand R_hand0^T)^s R_tool0

with s the scale from the thumbstick (0.2 to 1.0). The rotation is applied in the base
frame, so turning the hand about the vertical turns the tool about z. Releasing the
grip freezes the goal; the next press anchors again, so the hand can be repositioned
without the robot moving, like lifting a mouse.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# WebXR (x right, y up, z back) to x forward, y left, z up.
RUB_TO_FLU = np.array([[0.0, 0.0, -1.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, 1.0, 0.0]])


def rot_z(deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quat_xyzw_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Rotation matrix for a WebXR quaternion (scalar part last)."""
    q = np.array([w, x, y, z], dtype=float)
    n = np.linalg.norm(q)
    if n < 1e-9:
        raise ValueError("zero quaternion")
    w, x, y, z = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def webxr_to_base(position: dict, orientation: dict,
                  view_yaw_deg: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """Controller pose from a WebXR message, as (position m, rotation 3x3) in the
    operator-turned base frame described in the module docstring."""
    B = rot_z(view_yaw_deg) @ RUB_TO_FLU
    p = np.array([position["x"], position["y"], position["z"]], dtype=float)
    R = quat_xyzw_to_matrix(orientation["x"], orientation["y"], orientation["z"],
                            orientation["w"])
    return B @ p, B @ R @ B.T


def rotation_angle(R: np.ndarray) -> float:
    """Angle of a rotation matrix, in radians (0 to pi)."""
    return float(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))))


def rotation_vector(R: np.ndarray) -> np.ndarray:
    """Axis times angle (rad) of a rotation matrix."""
    angle = rotation_angle(R)
    if angle < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = np.linalg.norm(v)
    if s < 1e-9:
        # Angle close to pi: the axis is the column of R + I with the largest norm.
        M = R + np.eye(3)
        axis = M[:, int(np.argmax(np.linalg.norm(M, axis=0)))]
        return axis / np.linalg.norm(axis) * angle
    return v / s * angle


def rotation_from_vector(v: np.ndarray) -> np.ndarray:
    """Rotation matrix for an axis-times-angle vector (Rodrigues)."""
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3)
    x, y, z = np.asarray(v, dtype=float) / angle
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + math.sin(angle) * k + (1.0 - math.cos(angle)) * (k @ k)


def scale_rotation(R: np.ndarray, s: float) -> np.ndarray:
    """The same turn as R, about the same axis, s times as far."""
    return rotation_from_vector(rotation_vector(R) * s)


def is_jump(p_a: np.ndarray, R_a: np.ndarray, p_b: np.ndarray, R_b: np.ndarray,
            max_m: float, max_deg: float) -> bool:
    """True if the controller moved further between two messages than a hand can,
    which happens when tracking is lost and found again."""
    if np.linalg.norm(p_b - p_a) > max_m:
        return True
    return math.degrees(rotation_angle(R_b @ R_a.T)) > max_deg


def limit_step(p_now: np.ndarray, R_now: np.ndarray, p_goal: np.ndarray, R_goal: np.ndarray,
               max_m: float, max_rad: float) -> tuple[np.ndarray, np.ndarray]:
    """Move from (p_now, R_now) toward the goal, at most max_m in position and max_rad
    in rotation. Each part takes the straight way: a line, and a turn about one axis."""
    d = p_goal - p_now
    dist = float(np.linalg.norm(d))
    p = p_goal.copy() if dist <= max_m else p_now + d / dist * max_m
    turn = rotation_vector(R_goal @ R_now.T)
    angle = float(np.linalg.norm(turn))
    if angle <= max_rad:
        R = R_goal.copy()
    else:
        R = rotation_from_vector(turn / angle * max_rad) @ R_now
    return p, R


@dataclass
class Anchor:
    hand_p: np.ndarray
    hand_R: np.ndarray
    tool_p: np.ndarray
    tool_R: np.ndarray


def goal_from_anchor(anchor: Anchor, hand_p: np.ndarray, hand_R: np.ndarray, scale: float,
                     follow_rotation: bool = True) -> tuple[np.ndarray, np.ndarray]:
    """Tool goal for the hand's pose now. See the module docstring for the formula."""
    p = anchor.tool_p + scale * (hand_p - anchor.hand_p)
    if not follow_rotation:
        return p, anchor.tool_R.copy()
    turn = scale_rotation(hand_R @ anchor.hand_R.T, scale)
    return p, turn @ anchor.tool_R


class Clutch:
    """Grip-button state: when to anchor, when to follow, when to hold.

    ``update`` is called once per control step with the latest controller pose (or
    None if the messages are too old), the grip state, whether tracking jumped since
    the last step, and the tool's pose now. It returns the tool goal to move toward, or
    None to hold where the target is.

    After a dropout or a tracking jump, the grip must be released and pressed again
    before the tool follows: a hand that kept holding the grip while the headset was
    off may be anywhere by the time it comes back.
    """

    def __init__(self):
        self.anchor: Anchor | None = None
        self.blocked = False  # wait for a release before anchoring again
        self.reason: str | None = None  # why it holds, for the status line

    def reset(self) -> None:
        self.anchor = None
        self.blocked = False
        self.reason = None

    def update(self, hand: tuple[np.ndarray, np.ndarray] | None, grip: bool,
               tool: tuple[np.ndarray, np.ndarray], scale: float = 1.0,
               follow_rotation: bool = True,
               jumped: bool = False) -> tuple[np.ndarray, np.ndarray] | None:
        if hand is None:
            if self.anchor is not None or grip:
                self.blocked = True
            self.anchor = None
            self.reason = "no data from the headset"
            return None
        if jumped:
            self.anchor = None
            self.blocked = grip
            self.reason = "tracking jumped, release the grip"
            return None
        if not grip:
            self.anchor = None
            self.blocked = False
            self.reason = None
            return None
        if self.blocked:
            self.reason = "release the grip and press again"
            return None
        hand_p, hand_R = hand
        if self.anchor is None:
            self.anchor = Anchor(hand_p.copy(), hand_R.copy(), tool[0].copy(), tool[1].copy())
        self.reason = None
        return goal_from_anchor(self.anchor, hand_p, hand_R, scale, follow_rotation)
