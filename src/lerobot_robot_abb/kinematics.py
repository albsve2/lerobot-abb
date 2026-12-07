"""Forward and inverse kinematics for GoFa 12 (CRB 15000-12/1.27), in plain numpy.

The geometry comes from ABB's description in ROS-Industrial (abb_crb15000_support,
crb15000_12_127_macro.xacro, Apache-2.0). Joint angles are in degrees with the same
zero and sign as the controller, lengths in metres, all in the robot's base frame.

tool0 is ABB's tool0: on the flange, z pointing out of it. A tool such as a pointer is
an offset in tool0's frame, so the "tip" can be steered instead of the flange.

Inverse kinematics is numerical (damped least squares). It starts from the current
joints and moves in small steps, so it stays in the same arm configuration and never
jumps to another solution. That is exactly what jogging needs.
"""

from __future__ import annotations

import numpy as np

# (origin of the joint in the previous link's frame, rotation axis), joints 1 to 6.
GOFA12_CHAIN = (
    ((0.0, 0.0, 0.338), (0.0, 0.0, 1.0)),
    ((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ((0.0, 0.0, 0.707), (0.0, 1.0, 0.0)),
    ((0.0, 0.0, 0.110), (1.0, 0.0, 0.0)),
    ((0.534, 0.0, 0.0), (0.0, 1.0, 0.0)),
    ((0.101, 0.0, 0.080), (1.0, 0.0, 0.0)),
)

# Flange to tool0: 90 degrees about y, so tool0's z points along the flange's x.
_FLANGE_TO_TOOL0 = np.array([[0.0, 0.0, 1.0],
                             [0.0, 1.0, 0.0],
                             [-1.0, 0.0, 0.0]])


def _rot(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rotation matrix about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


def _frames(q_deg, tool_m):
    """Positions and axes of every joint, and the tool pose. All in the base frame."""
    q = np.radians(np.asarray(q_deg, dtype=float))
    R = np.eye(3)
    p = np.zeros(3)
    origins, axes = [], []
    for (offset, axis), angle in zip(GOFA12_CHAIN, q):
        p = p + R @ np.asarray(offset)
        a = R @ np.asarray(axis)
        origins.append(p)
        axes.append(a)
        R = R @ _rot(np.asarray(axis), angle)
    R_tool = R @ _FLANGE_TO_TOOL0
    p_tool = p + R_tool @ np.asarray(tool_m, dtype=float)
    return origins, axes, p_tool, R_tool


def fk(q_deg, tool_m=(0.0, 0.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """Tool position (m) and orientation (3x3) for joint angles in degrees."""
    _, _, p, R = _frames(q_deg, tool_m)
    return p, R


def jacobian(q_deg, tool_m=(0.0, 0.0, 0.0)) -> np.ndarray:
    """6x6 geometric Jacobian: rows are linear (m/rad) then angular (rad/rad)."""
    origins, axes, p, _ = _frames(q_deg, tool_m)
    J = np.zeros((6, 6))
    for i, (o, a) in enumerate(zip(origins, axes)):
        J[:3, i] = np.cross(a, p - o)
        J[3:, i] = a
    return J


def _rotation_error(R_goal: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Small rotation (axis * angle, rad) that turns R into R_goal, in the base frame."""
    E = R_goal @ R.T
    v = np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]]) / 2.0
    s = np.linalg.norm(v)
    c = (np.trace(E) - 1.0) / 2.0
    angle = np.arctan2(s, c)
    if s < 1e-12:
        return np.zeros(3)
    return v / s * angle


def ik(q_start_deg, p_goal, R_goal, tool_m=(0.0, 0.0, 0.0), iterations: int = 20,
       damping: float = 0.01, tol_m: float = 1e-5, tol_rad: float = 1e-4,
       orientation_weight_m: float = 0.2) -> tuple[np.ndarray, float, float]:
    """Joint angles (deg) that put the tool at p_goal with orientation R_goal.

    Starts at q_start and stays close to it. Returns (q, position error m, orientation
    error rad); the caller decides whether the errors are small enough.
    orientation_weight_m makes one radian count like that many metres, so position
    and orientation pull about equally.
    """
    q = np.radians(np.asarray(q_start_deg, dtype=float))
    W = np.diag([1.0, 1.0, 1.0] + [orientation_weight_m] * 3)
    for _ in range(iterations):
        p, R = fk(np.degrees(q), tool_m)
        e = np.concatenate([np.asarray(p_goal) - p, _rotation_error(R_goal, R)])
        if np.linalg.norm(e[:3]) < tol_m and np.linalg.norm(e[3:]) < tol_rad:
            break
        J = W @ jacobian(np.degrees(q), tool_m)
        ew = W @ e
        # Damped least squares: (J^T J + d^2 I) dq = J^T e. Stays finite near singularities.
        dq = np.linalg.solve(J.T @ J + damping**2 * np.eye(6), J.T @ ew)
        q = q + dq
    p, R = fk(np.degrees(q), tool_m)
    pos_err = float(np.linalg.norm(np.asarray(p_goal) - p))
    rot_err = float(np.linalg.norm(_rotation_error(R_goal, R)))
    return np.degrees(q), pos_err, rot_err


def quaternion_to_matrix(q) -> np.ndarray:
    """ABB order: q1 is the scalar part."""
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def outside_box_mm(q_deg, tool_m, box_min_mm=None, box_max_mm=None) -> float:
    """How far the tool point is outside an axis-aligned box in the base frame, in mm.
    0 when inside. A missing corner, or None in one, means no limit on that side."""
    p, _ = fk(q_deg, tool_m)
    lo = box_min_mm or [None] * 3
    hi = box_max_mm or [None] * 3
    excess = 0.0
    for v, a, b in zip(p * 1000.0, lo, hi):
        e = max((a - v) if a is not None else 0.0, (v - b) if b is not None else 0.0, 0.0)
        excess += e * e
    return float(np.sqrt(excess))
