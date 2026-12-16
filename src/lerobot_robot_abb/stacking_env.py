"""One attempt at stacking a block, step by step, for residual RL on a GoFa.

    env = StackingEnv(robot, base_policy, measure_mm, tool_m=(0, 0, 0.2))
    obs = env.reset()
    while True:
        residual = sac.act(obs)                    # -1..1 per axis
        obs, reward, done, info = env.step(residual)
        if done: break

Each step: the base policy (ACT) proposes joint targets from the robot's
observation, the residual moves the tool by up to limit_mm, and the result goes to
the robot through its usual safety layer. If a person holds the grip on the VR
controller, their targets are sent instead, and info["executed"] holds the
residual that matches what they did, so that it can be learned from.

The parts are passed in as plain callables, so the loop can be tested without a
robot, and other robots can use it:

- robot: get_observation() and send_action(dict), like any LeRobot robot.
- base_policy(observation) -> action dict with j1.pos..j6.pos and gripper.pos.
- measure_mm() -> tower height in mm (see lerobot_robot_abb.tower).
- teleop (optional): get_action() and get_teleop_events(), like gofa_vr.
- reset_scene (optional): puts the blocks back, by script or by a person.
"""

from __future__ import annotations

import time
from collections.abc import Callable

import numpy as np

from lerobot_robot_abb.kinematics import fk
from lerobot_robot_abb.residual import apply_residual, features, residual_from_joints
from lerobot_robot_abb.stacking import StackingConfig, StackingJudge, reward

JOINTS = [f"j{i}.pos" for i in range(1, 7)]


class StackingEnv:
    def __init__(self, robot, base_policy: Callable, measure_mm: Callable[[], float],
                 tool_m=(0.0, 0.0, 0.0), limit_mm: float = 10.0, teleop=None,
                 reset_scene: Callable[[], None] | None = None,
                 config: StackingConfig | None = None, limits_deg=None,
                 box_min_mm=None, box_max_mm=None, table_z_mm: float | None = None,
                 clock=time.monotonic):
        self.robot, self.base_policy, self.measure_mm = robot, base_policy, measure_mm
        self.tool_m, self.limit_mm, self.teleop = tool_m, limit_mm, teleop
        self.reset_scene = reset_scene
        self.config = config or StackingConfig()
        self.judge = StackingJudge(self.config)
        self.limits_deg, self.box_min_mm, self.box_max_mm = limits_deg, box_min_mm, box_max_mm
        self.table_z_mm = table_z_mm  # the table in the robot's base frame, for clear_mm
        self.clock = clock
        self._obs = None
        self._features = None

    def _observe(self):
        self._obs = self.robot.get_observation()
        self._height = self.measure_mm()
        self._base = self.base_policy(self._obs)
        joints = [self._obs[k] for k in JOINTS]
        base = [self._base[k] for k in JOINTS]
        self._features = features(joints, self._obs.get("gripper.pos", 0.0), base,
                                  self.tool_m, self._height,
                                  self.judge.steps / self.config.max_steps)
        return self._features

    def reset(self) -> np.ndarray:
        if self.reset_scene is not None:
            self.reset_scene()
        if hasattr(self.base_policy, "reset"):
            self.base_policy.reset()
        self.judge.start(self.measure_mm())
        return self._observe()

    def _intervention(self):
        if self.teleop is None:
            return None
        from lerobot.teleoperators.utils import TeleopEvents

        events = self.teleop.get_teleop_events()
        if not events.get(TeleopEvents.IS_INTERVENTION, False):
            return None
        return self.teleop.get_action()

    def step(self, residual):
        """residual: -1..1 per axis (x, y, z of the base frame), times limit_mm."""
        residual_mm = np.clip(np.asarray(residual, dtype=float), -1, 1) * self.limit_mm
        base_deg = [self._base[k] for k in JOINTS]
        human = self._intervention()
        if human is not None:
            action = dict(human)
            executed_deg = [action[k] for k in JOINTS]
            executed = residual_from_joints(base_deg, executed_deg, self.tool_m,
                                            self.limit_mm) / self.limit_mm
            refused = None
        else:
            joints, refused = apply_residual(base_deg, residual_mm, self.tool_m,
                                             self.limits_deg, self.box_min_mm, self.box_max_mm)
            action = dict(zip(JOINTS, joints))
            if "gripper.pos" in self._base:
                action["gripper.pos"] = self._base["gripper.pos"]
            executed = np.zeros(3) if refused else residual_mm / self.limit_mm
        self.robot.send_action(action)

        obs = self._observe()
        gripper_open = self._obs.get("gripper.pos", 0.0) < 0.5
        tool_z = None
        if self.table_z_mm is not None:
            tool_z = fk([self._obs[k] for k in JOINTS], self.tool_m)[0][2] * 1000 \
                - self.table_z_mm
        verdict = self.judge.check(self._height, gripper_open, self.clock(), tool_z)
        frac = float(np.max(np.abs(executed))) if len(executed) else 0.0
        r = reward(verdict, frac, human is not None, self.config)
        info = {"executed": executed.astype(np.float32), "intervened": human is not None,
                "refused": refused, "height_mm": self._height, "reason": verdict.reason,
                "success": verdict.success,
                # store this as "done" in the replay buffer: a timeout is not an end
                "terminal": verdict.done and verdict.reason != "timeout"}
        return obs, r, verdict.done, info
