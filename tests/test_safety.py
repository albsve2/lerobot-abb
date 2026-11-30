"""Checks the safety layer without a robot or EGM."""

from lerobot_robot_abb import GoFa, GoFaConfig


class FakeEgm:
    def __init__(self):
        self.target = None

    def get_feedback(self):
        return [0.0] * 6

    def set_target(self, joints):
        self.target = joints


def test_step_is_clamped():
    robot = GoFa(GoFaConfig(max_joint_step_deg=2.0))
    robot.egm = FakeEgm()
    robot._last_target = [0.0] * 6

    sent = robot.send_action({f"j{i}.pos": 90.0 for i in range(1, 7)})

    assert all(v == 2.0 for v in sent.values())
    assert robot.egm.target == [2.0] * 6
