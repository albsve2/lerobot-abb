"""Kinematics of GoFa 12, and Cartesian jogging, without a robot."""

import numpy as np
import pytest

from lerobot_robot_abb.kinematics import fk, ik, jacobian, quaternion_to_matrix
from lerobot_robot_abb.rws import RwsClient
from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig

HOME = [10.0, 15.0, 40.0, 0.0, 45.0, 35.0]
GOFA12_LIMITS = [(-270, 270), (-180, 180), (-225, 85), (-180, 180), (-180, 180), (-270, 270)]


def test_zero_pose_matches_the_drawing():
    """All joints at zero: arm straight up, forearm forward, tool0's z along base x."""
    p, R = fk([0.0] * 6)
    assert np.allclose(p, [0.635, 0.0, 1.235])
    assert np.allclose(R[:, 2], [1.0, 0.0, 0.0])


def test_joint1_turns_the_arm_about_z():
    p0, _ = fk([0, 30, 20, 0, 40, 0])
    p1, _ = fk([90, 30, 20, 0, 40, 0])
    assert np.allclose([p1[0], p1[1], p1[2]], [-p0[1], p0[0], p0[2]], atol=1e-9)


def test_tool_offset_is_along_tool_z():
    p0, R = fk(HOME)
    p1, _ = fk(HOME, (0.0, 0.0, 0.12))
    assert np.allclose(p1 - p0, 0.12 * R[:, 2])


@pytest.mark.parametrize("tool", [(0, 0, 0), (0.01, -0.02, 0.12)])
def test_jacobian_matches_finite_differences(tool):
    q = np.array([5.0, 30.0, 20.0, 10.0, 40.0, -20.0])
    J = jacobian(q, tool)
    eps = 1e-6
    for i in range(6):
        d = np.zeros(6)
        d[i] = np.degrees(eps)
        dp = (fk(q + d, tool)[0] - fk(q - d, tool)[0]) / (2 * eps)
        assert np.allclose(J[:3, i], dp, atol=1e-7)


def test_ik_finds_a_nearby_pose_and_keeps_orientation():
    tool = (0.0, 0.0, 0.12)
    p, R = fk(HOME, tool)
    goal = p + [0.05, -0.03, 0.02]
    q, pos_err, rot_err = ik(HOME, goal, R, tool)
    assert pos_err < 1e-5 and rot_err < 1e-4
    assert max(abs(a - b) for a, b in zip(q, HOME)) < 10  # same configuration


def test_ik_reports_unreachable_goals():
    p, R = fk(HOME)
    _, pos_err, _ = ik(HOME, [3.0, 0.0, 0.5], R)  # three metres away
    assert pos_err > 0.5


def test_abb_quaternion():
    # 90 degrees about y, the orientation of tool0 at the zero pose.
    s = np.sqrt(0.5)
    assert np.allclose(quaternion_to_matrix([s, 0, s, 0]), fk([0.0] * 6)[1])


def test_robtarget_from_rws(monkeypatch):
    answer = ('{"state": [{"_type": "ms-robtargets", "x": "610.4", "y": "107.6", "z": "415.0",'
              ' "q1": "0.1", "q2": "0.2", "q3": "0.3", "q4": "0.9"}]}')

    class R:
        status_code = 200
        text = answer

        def json(self):
            import json
            return json.loads(answer)

    seen = {}

    def request(method, url, **kw):
        seen.update(kw.get("params", {}))
        return R()

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", request)
    assert rws.robtarget() == ([610.4, 107.6, 415.0], [0.1, 0.2, 0.3, 0.9])
    assert seen["coordinate"] == "Base"


# ---- Cartesian jogging in the keyboard teleoperator ----

def make_teleop(**kw):
    t = GoFaKeyboard(GoFaKeyboardConfig(linear_speed_mm_s=100.0, slow_factor=0.1, **kw))
    t.target = list(HOME)
    t.limits = [(float(lo), float(hi)) for lo, hi in GOFA12_LIMITS]
    return t


AXES = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]


@pytest.mark.parametrize("xyz", AXES)
def test_each_key_moves_the_tool_straight(xyz):
    t = make_teleop(tool_mm=[0.0, 0.0, 120.0])
    start = np.array(t.tool_position_mm())
    _, R0 = fk(t.target, (0, 0, 0.12))
    path = []
    for _ in range(30):  # one second at 30 Hz
        assert t.step_cartesian(xyz, shift=False, dt=1 / 30)
        path.append(np.array(t.tool_position_mm()) - start)
    path = np.array(path)
    direction = np.array(xyz, dtype=float)
    assert np.allclose(path[-1], 100.0 * direction, atol=0.5)  # 100 mm/s for 1 s
    sideways = path - np.outer(path @ direction, direction)
    assert np.abs(sideways).max() < 0.5  # a straight line, not an arc
    _, R1 = fk(t.target, (0, 0, 0.12))
    assert np.allclose(R0, R1, atol=1e-3)  # orientation kept


def test_diagonal_is_not_faster():
    t = make_teleop()
    start = np.array(t.tool_position_mm())
    t.step_cartesian([1, 1, 0], shift=False, dt=0.1)
    assert abs(np.linalg.norm(np.array(t.tool_position_mm()) - start) - 10.0) < 0.1


def test_shift_is_slow_in_cartesian_mode():
    t = make_teleop()
    start = np.array(t.tool_position_mm())
    t.step_cartesian([0, 0, 1], shift=True, dt=0.1)
    assert abs(t.tool_position_mm()[2] - start[2] - 1.0) < 0.01


def test_no_key_no_motion_in_cartesian_mode():
    t = make_teleop()
    t.step_cartesian([0, 0, 0], shift=False, dt=0.1)
    assert t.target == HOME


def test_out_of_reach_is_refused_and_the_arm_stays():
    t = make_teleop()
    for _ in range(600):  # 20 s forward at 100 mm/s: far beyond the 1.27 m reach
        last = list(t.target)
        if not t.step_cartesian([1, 0, 0], shift=False, dt=1 / 30):
            break
    else:
        pytest.fail("never refused")
    assert t.target == last
    p, _ = fk(t.target)
    assert np.linalg.norm(p - [0, 0, 0.338]) < 1.4


def test_joint_limit_is_refused():
    t = make_teleop()
    t.limits[0] = (5.0, 15.0)  # joint 1 at 10, margin 2: only 7 to 13 allowed
    refused = False
    for _ in range(300):
        if not t.step_cartesian([0, 1, 0], shift=False, dt=1 / 30):
            refused = True
            break
    assert refused
    assert 7.0 <= t.target[0] <= 13.0


def test_cartesian_keys_avoid_lerobot_record_keys():
    from lerobot_teleoperator_gofa_keyboard.gofa_keyboard import CARTESIAN_KEYS

    assert not set(CARTESIAN_KEYS) & {"n", "r", "q", "h", "c"}


def test_mode_is_checked():
    with pytest.raises(ValueError):
        GoFaKeyboard(GoFaKeyboardConfig(mode="linear"))


def test_teleop_stops_at_the_workspace_floor_and_comes_back():
    z_home = fk(HOME, (0.0, 0.0, 0.12))[0][2] * 1000
    t = make_teleop(tool_mm=[0.0, 0.0, 120.0],
                    workspace_min_mm=[-2000.0, -2000.0, z_home - 50.0])
    for _ in range(90):  # 3 s down at 100 mm/s: would go 300 mm
        t.step_cartesian([0, 0, -1], shift=False, dt=1 / 30)
    z = t.tool_position_mm()[2]
    assert z >= z_home - 50.0 - 1e-6  # never below the floor
    assert z > z_home - 55.0  # stopped at the floor, did not run off
    assert t.step_cartesian([0, 0, 1], shift=False, dt=1 / 30)  # up again at once
    assert t.tool_position_mm()[2] > z


def test_joint_jog_respects_the_workspace_too():
    x = fk(HOME)[0][0] * 1000
    t = make_teleop(workspace_max_mm=[x + 20.0, 2000.0, 2000.0])
    for _ in range(300):
        t.step(1, +1, shift=False, dt=1 / 30)  # joint 2 forward pushes the tool out in x
    assert fk(t.target)[0][0] * 1000 <= x + 20.0 + 1e-6


def test_view_yaw_turns_the_keys():
    from lerobot_teleoperator_gofa_keyboard.gofa_keyboard import key_direction

    assert key_direction({"w"}, False, False) == [1.0, 0.0, 0.0]
    assert key_direction({"a"}, True, False) == [0.0, 1.0, 1.0]
    x, y, z = key_direction({"w"}, False, False, view_yaw_deg=180)
    assert (round(x, 9), round(y, 9), z) == (-1.0, 0.0, 0.0)  # W towards -x
    x, y, z = key_direction({"d"}, False, True, view_yaw_deg=180)
    assert (round(x, 9), round(y, 9), z) == (0.0, 1.0, -1.0)  # D towards +y
    x, y, _ = key_direction({"w"}, False, False, view_yaw_deg=90)
    assert (round(x, 9), round(y, 9)) == (0.0, 1.0)


def test_home_on_start_starts_homing(monkeypatch):
    from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig

    start = [10.0, 20.0, 30.0, 0.0, 40.0, 50.0]
    home = [12.0, 20.0, 30.0, 0.0, 40.0, 50.0]
    for on, expect in ((True, True), (False, False)):
        t = GoFaKeyboard(GoFaKeyboardConfig(home_deg=home, home_on_start=on))
        t._rws = type("R", (), {"joint_positions_deg": lambda self: list(start)})()
        t.limits = [(-180.0, 180.0)] * 6
        t.target, t.homing, t._last_time = None, False, None
        t.get_action()
        assert t.homing is expect
