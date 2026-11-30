"""Checks the GoFa class without a robot or EGM."""

import pytest

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_robot_abb.gofa import EgmNotRunningError


class FakeEgm:
    def __init__(self, mci_state="MCI_RUNNING", age=0.0):
        self.target = None
        self.mci_state = mci_state
        self.age = age

    def get_feedback(self):
        return [0.0] * 6

    def feedback_age(self):
        return self.age

    def set_target(self, joints):
        self.target = joints


def make_robot(**egm_kwargs):
    robot = GoFa(GoFaConfig(max_joint_step_deg=2.0))
    robot.egm = FakeEgm(**egm_kwargs)
    robot._last_target = [0.0] * 6
    return robot


def test_step_is_clamped():
    robot = make_robot()
    sent = robot.send_action({f"j{i}.pos": 90.0 for i in range(1, 7)})
    assert all(v == 2.0 for v in sent.values())
    assert robot.egm.target == [2.0] * 6


def test_refuses_when_egm_stopped():
    robot = make_robot(mci_state="MCI_STOPPED")
    with pytest.raises(EgmNotRunningError):
        robot.send_action({f"j{i}.pos": 0.0 for i in range(1, 7)})
    with pytest.raises(EgmNotRunningError):
        robot.get_observation()
    assert robot.egm.target is None  # nothing was sent


def test_refuses_stale_feedback():
    robot = make_robot(age=0.5)
    with pytest.raises(EgmNotRunningError):
        robot.get_observation()


def test_supports_position_hold():
    assert GoFa.supports_position_hold
    assert all(k.endswith(".pos") for k in GoFa(GoFaConfig()).action_features)


def test_targets_stay_inside_joint_limits():
    robot = make_robot()
    robot.config.max_joint_step_deg = 1000.0  # isolate the limit check
    robot.joint_limits_deg = [(-10.0, 10.0)] * 6  # margin 2 -> usable range -8..8
    sent = robot.send_action({f"j{i}.pos": 50.0 if i % 2 else -50.0 for i in range(1, 7)})
    assert [sent[f"j{i}.pos"] for i in range(1, 7)] == [8.0, -8.0, 8.0, -8.0, 8.0, -8.0]
