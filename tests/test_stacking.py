"""Stacking reward, residual actions, the attempt loop and the SAC learner."""

import numpy as np
import pytest

from lerobot_robot_abb.kinematics import fk
from lerobot_robot_abb.residual import (FEATURES, ReplayBuffer, Sac, SacConfig, apply_residual,
                                        residual_from_joints)
from lerobot_robot_abb.stacking import StackingConfig, StackingJudge, Verdict, reward
from lerobot_robot_abb.stacking_env import JOINTS, StackingEnv

HOME = [119.6, 1.2, 68.0, 0.0, 20.8, 123.1]
TOOL = (0.0, 0.0, 0.2)


def test_success_needs_one_block_higher_open_gripper_and_time():
    judge = StackingJudge(StackingConfig(block_mm=30, settle_s=1.0))
    judge.start(30.0)
    assert not judge.check(60.0, gripper_open=False, now=0.0).done  # still held
    assert not judge.check(61.0, gripper_open=True, now=1.0).done  # just released
    assert not judge.check(59.0, gripper_open=True, now=1.5).done
    v = judge.check(60.0, gripper_open=True, now=2.0)
    assert v == Verdict(True, True, "success")


def test_no_success_while_the_gripper_hovers_over_the_tower():
    judge = StackingJudge(StackingConfig(settle_s=0.0, clear_mm=60))
    judge.start(28.0)  # target 58 mm
    assert not judge.check(58.0, True, 0.0, tool_z_mm=80.0).done  # only 22 mm above
    assert judge.check(58.0, True, 0.1, tool_z_mm=130.0).success


def test_a_wobble_restarts_the_settle_time():
    judge = StackingJudge(StackingConfig(settle_s=1.0))
    judge.start(30.0)
    judge.check(60.0, True, 0.0)
    judge.check(45.0, True, 0.5)  # not one block higher: start over
    assert not judge.check(60.0, True, 1.2).done
    assert judge.check(60.0, True, 2.2).success


def test_collapse_and_timeout():
    judge = StackingJudge(StackingConfig(max_steps=3))
    judge.start(30.0)
    assert judge.check(5.0, True, 0.0) == Verdict(True, False, "collapse")
    judge.start(30.0)
    judge.check(30.0, False, 0.0)
    judge.check(30.0, False, 0.1)
    assert judge.check(30.0, False, 0.2) == Verdict(True, False, "timeout")


def test_reward_is_sparse_with_small_penalties():
    cfg = StackingConfig()
    nothing = Verdict(False, False, "")
    assert reward(nothing, 0.0, False, cfg) == 0.0
    assert reward(Verdict(True, True, "success"), 0.0, False, cfg) == 1.0
    assert reward(nothing, 1.0, True, cfg) == pytest.approx(-0.03)


def test_residual_moves_the_tool_and_keeps_the_orientation():
    p0, R0 = fk(HOME, TOOL)
    joints, reason = apply_residual(HOME, [5.0, -3.0, 2.0], TOOL)
    assert reason is None
    p, R = fk(joints, TOOL)
    assert (p - p0) * 1000 == pytest.approx([5, -3, 2], abs=0.2)
    assert np.allclose(R, R0, atol=1e-3)
    assert apply_residual(HOME, [0, 0, 0], TOOL) == (HOME, None)


def test_refused_residual_keeps_the_base_targets():
    p0, _ = fk(HOME, TOOL)
    box_max = (p0 * 1000 + 1).tolist()  # the tool already touches the box
    joints, reason = apply_residual(HOME, [5, 5, 5], TOOL, box_max_mm=box_max)
    assert joints == HOME and reason == "the workspace limit"


def test_residual_from_a_persons_correction():
    moved, reason = apply_residual(HOME, [4.0, 0.0, -12.0], TOOL)
    assert reason is None
    r = residual_from_joints(HOME, moved, TOOL, limit_mm=10)
    assert r == pytest.approx([4, 0, -10], abs=0.2)  # clipped to the limit


class FakeRobot:
    def __init__(self):
        self.joints = list(HOME)
        self.gripper = 1.0
        self.sent = []

    def get_observation(self):
        return {**dict(zip(JOINTS, self.joints)), "gripper.pos": self.gripper}

    def send_action(self, action):
        self.sent.append(action)
        self.joints = [action[k] for k in JOINTS]
        self.gripper = action.get("gripper.pos", self.gripper)


def make_env(heights, gripper_after=2):
    robot = FakeRobot()
    steps = {"n": 0}

    def policy(obs):
        return {**dict(zip(JOINTS, HOME)),
                "gripper.pos": 0.0 if steps["n"] >= gripper_after else 1.0}

    def measure():
        return heights[min(steps["n"], len(heights) - 1)]

    clock = {"t": 0.0}
    env = StackingEnv(robot, policy, measure, tool_m=TOOL,
                      config=StackingConfig(settle_s=0.1, max_steps=50),
                      clock=lambda: clock["t"])
    return env, robot, steps, clock


def test_env_runs_an_attempt_to_success():
    env, robot, steps, clock = make_env([30, 30, 60, 60, 60, 60])
    obs = env.reset()
    assert obs.shape == (FEATURES,)
    total, done = 0.0, False
    while not done:
        steps["n"] += 1
        clock["t"] += 1 / 30
        obs, r, done, info = env.step([0.5, 0.0, 0.0])
        total += r
    assert info["success"] and info["terminal"]
    assert info["executed"] == pytest.approx([0.5, 0, 0])
    assert total > 0.9
    p, _ = fk(robot.joints, TOOL)
    assert (p - fk(HOME, TOOL)[0])[0] * 1000 == pytest.approx(5, abs=0.3)


def test_a_timeout_is_not_terminal():
    env, *_ = make_env([30])
    env.config.max_steps = 2
    env.reset()
    env.step([0, 0, 0])
    _, _, done, info = env.step([0, 0, 0])
    assert done and info["reason"] == "timeout" and not info["terminal"]


def test_intervention_records_what_the_person_did():
    from lerobot.teleoperators.utils import TeleopEvents

    moved, _ = apply_residual(HOME, [0.0, 6.0, 0.0], TOOL)

    class Teleop:
        def get_teleop_events(self):
            return {TeleopEvents.IS_INTERVENTION: True}

        def get_action(self):
            return {**dict(zip(JOINTS, moved)), "gripper.pos": 1.0}

    env, robot, *_ = make_env([30])
    env.teleop = Teleop()
    env.reset()
    _, r, _, info = env.step([-1, -1, -1])  # ignored: the person steers
    assert info["intervened"]
    assert info["executed"] == pytest.approx([0, 0.6, 0], abs=0.02)
    assert robot.joints == pytest.approx(moved)
    assert r < 0


def test_sac_learns_a_constant_correction():
    """One-step task: reward is highest at the correction (0.4, -0.2, 0)."""
    rng = np.random.default_rng(0)
    target = np.array([0.4, -0.2, 0.0], np.float32)
    sac = Sac(4, 3, SacConfig(hidden=64, batch=128, lr=1e-3, gamma=0.0), seed=0)
    buf = ReplayBuffer(4, 3, size=5000)
    assert sac.act(np.zeros(4, np.float32), deterministic=True) == pytest.approx([0, 0, 0])
    for _ in range(1500):
        obs = rng.normal(size=4).astype(np.float32)
        a = sac.act(obs)
        buf.add(obs, a, -float(np.sum((a - target) ** 2)), obs, 1.0)
        if buf.n >= 128:
            sac.update(buf)
    learned = sac.act(rng.normal(size=4).astype(np.float32), deterministic=True)
    assert learned == pytest.approx(target, abs=0.1)
