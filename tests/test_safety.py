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


def make_robot(accel=0.0, **egm_kwargs):
    # accel=0 turns the acceleration limit off, so each test checks one layer.
    robot = GoFa(GoFaConfig(max_joint_step_deg=2.0, max_joint_accel_deg_s2=accel))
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


def test_nan_and_inf_hold_the_joint():
    robot = make_robot()
    action = {f"j{i}.pos": 0.0 for i in range(1, 7)}
    for bad in (float("nan"), float("inf"), float("-inf")):
        action["j3.pos"] = bad
        sent = robot.send_action(action)
        assert sent["j3.pos"] == 0.0  # held, not moved


def test_acceleration_starts_gently():
    robot = make_robot(accel=200.0)
    far = {f"j{i}.pos": 90.0 for i in range(1, 7)}
    first = robot.send_action(far)["j1.pos"]
    # From rest, one 1/30 s action may reach 200 * (1/30) deg/s, so move 200/900 deg.
    assert 0 < first <= 200 / 900 + 1e-9
    last = first
    for _ in range(10):
        robot._last_action_time -= 1 / 30  # as if 1/30 s had passed
        now = robot.send_action(far)["j1.pos"]
        assert now - last > (last - 0) / 10  # keeps speeding up
        assert now - last <= 2.0  # never more than the step limit
        last = now


def test_acceleration_brakes_before_the_goal():
    robot = make_robot(accel=200.0)
    goal = {f"j{i}.pos": 5.0 for i in range(1, 7)}
    positions = []
    for _ in range(120):
        positions.append(robot.send_action(goal)["j1.pos"])
        robot._last_action_time -= 1 / 30
    assert max(positions) <= 5.0 + 0.05  # no real overshoot
    assert abs(positions[-1] - 5.0) < 0.01  # and it gets there


def test_workspace_floor_stops_the_tool_and_lets_it_back_up():
    from lerobot_robot_abb.kinematics import fk

    home = [10.0, 15.0, 40.0, 0.0, 35.0, 35.0]  # tool pointing straight down
    z_home = fk(home)[0][2] * 1000
    robot = make_robot()
    robot.config.workspace_min_mm = [-2000.0, -2000.0, z_home - 30.0]  # floor 30 mm below
    robot._last_target = list(home)
    down = {f"j{i + 1}.pos": v for i, v in enumerate([10.0, 15.0, 60.0, 0.0, 15.0, 35.0])}
    for _ in range(60):
        robot.send_action(down)
    z = fk(robot._last_target)[0][2] * 1000
    assert z >= z_home - 30.0 - 1e-6  # never below the floor
    assert z < z_home - 20.0  # but it did get close
    stuck = list(robot._last_target)
    robot.send_action({f"j{i + 1}.pos": v for i, v in enumerate(home)})  # back up
    assert robot._last_target != stuck


def test_robot_outside_the_box_may_move_back_in():
    robot = make_robot()
    robot._last_target = [10.0, 15.0, 40.0, 0.0, 35.0, 35.0]
    from lerobot_robot_abb.kinematics import fk
    x = fk(robot._last_target)[0][0] * 1000
    robot.config.workspace_max_mm = [x - 50.0, 2000.0, 2000.0]  # starts 50 mm outside
    before = robot._outside_workspace_mm(robot._last_target)
    back = [10.0, 5.0, 40.0, 0.0, 35.0, 35.0]
    robot.send_action({f"j{i + 1}.pos": v for i, v in enumerate(back)})
    assert robot._outside_workspace_mm(robot._last_target) < before


class FollowingEgm(FakeEgm):
    """The robot is instantly where it was last told to be."""

    def __init__(self):
        super().__init__()
        self.pose = [0.0] * 6

    def get_feedback(self):
        return list(self.pose)

    def set_target(self, joints):
        self.target = joints
        self.pose = list(joints)


def test_move_to_arrives_together(monkeypatch):
    monkeypatch.setattr("lerobot_robot_abb.gofa.time.sleep", lambda s: None)
    robot = GoFa(GoFaConfig(max_joint_accel_deg_s2=0.0))
    robot.egm = FollowingEgm()
    goal = [10.0, -4.0, 2.0, 0.0, 6.0, 8.0]
    seen = []
    send = robot.send_action
    monkeypatch.setattr(robot, "send_action",
                        lambda a: seen.append([a[f"j{i}.pos"] for i in range(1, 7)]) or send(a))
    robot.move_to(goal, speed_deg_s=30.0)
    assert robot.egm.pose == goal
    halfway = seen[len(seen) // 2]
    # All joints at the same fraction of their way: they arrive together.
    fractions = [h / g for h, g in zip(halfway, goal) if g]
    assert max(fractions) - min(fractions) < 1e-9
    assert len(seen) == 10  # 10 deg at 30 deg/s and 30 Hz: 10 steps


def test_move_to_times_out(monkeypatch):
    monkeypatch.setattr("lerobot_robot_abb.gofa.time.sleep", lambda s: None)
    robot = make_robot()  # FakeEgm never moves
    with pytest.raises(TimeoutError):
        robot.move_to([5.0] * 6, timeout_s=0.05)
