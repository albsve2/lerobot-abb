"""One Cartesian step for a teleoperator: tool goal in, joint targets out.

Shared by the keyboard and the VR teleoperator, so both refuse the same steps for the
same reasons. A step is solved with the numerical inverse kinematics from the current
joint targets, so the arm stays in its configuration, and then checked:

- out of reach: the solver did not get close enough to the goal
- too close to a singularity: some joint would have to jump more than MAX_JOINT_STEP_DEG
- a joint limit: a joint would end up inside the safety margin of its limit
- the workspace limit: the tool point would leave the box, further than it is now

A refused step returns the reason and no joints, and the caller keeps its old target.
"""

from __future__ import annotations

import numpy as np

from .kinematics import ik, outside_box_mm

MAX_JOINT_STEP_DEG = 3.0  # per step; more means the arm is near a singularity


def leaves_workspace(new_deg, current_deg, tool_m, box_min_mm=None, box_max_mm=None) -> bool:
    """True if new puts the tool outside the box and further out than current is.
    Moving back toward the box is always allowed, so a target that ended up outside
    (after a change of the box, say) can be brought back in."""
    if not box_min_mm and not box_max_mm:
        return False
    after = outside_box_mm(new_deg, tool_m, box_min_mm, box_max_mm)
    if after <= 0.0:
        return False
    return after >= outside_box_mm(current_deg, tool_m, box_min_mm, box_max_mm) - 1e-6


def solve_step(current_deg, p_goal_m, R_goal, tool_m, limits_deg, margin_deg: float = 2.0,
               box_min_mm=None, box_max_mm=None, pos_tol_m: float = 1e-3,
               rot_tol_rad: float = 0.01) -> tuple[list[float] | None, str | None]:
    """Joint targets that put the tool at p_goal_m with orientation R_goal, starting
    from current_deg. Returns (joints, None), or (None, reason) if the step is refused.

    limits_deg: (low, high) per joint, or None to skip the limit check."""
    q, pos_err, rot_err = ik(current_deg, np.asarray(p_goal_m, dtype=float), R_goal, tool_m)
    if pos_err > pos_tol_m or rot_err > rot_tol_rad:
        return None, "out of reach"
    if max(abs(a - b) for a, b in zip(q, current_deg)) > MAX_JOINT_STEP_DEG:
        return None, "too close to a singularity"
    if limits_deg is not None and any(
            not lo + margin_deg <= v <= hi - margin_deg for v, (lo, hi) in zip(q, limits_deg)):
        return None, "a joint limit"
    joints = [float(v) for v in q]
    if leaves_workspace(joints, current_deg, tool_m, box_min_mm, box_max_mm):
        return None, "the workspace limit"
    return joints, None
