"""Keyboard teleoperator logic, without a keyboard or a controller."""

from lerobot_robot_abb.rws import RwsClient
from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig


def make_teleop():
    teleop = GoFaKeyboard(GoFaKeyboardConfig(speed_deg_s=10.0, slow_factor=0.1))
    teleop.target = [0.0] * 6
    teleop.limits = [(-10.0, 10.0)] * 6  # margin 2 -> usable range -8..8
    return teleop


def test_up_and_down_move_the_selected_joint():
    t = make_teleop()
    t.step(joint=0, direction=+1, shift=False, dt=0.1)
    t.step(joint=1, direction=-1, shift=False, dt=0.1)
    assert t.target == [1.0, -1.0, 0.0, 0.0, 0.0, 0.0]


def test_shift_is_slow():
    t = make_teleop()
    t.step(joint=5, direction=+1, shift=True, dt=0.1)
    assert abs(t.target[5] - 0.1) < 1e-9


def test_no_key_no_motion():
    t = make_teleop()
    t.step(joint=2, direction=0, shift=False, dt=0.1)
    assert t.target == [0.0] * 6


def test_target_stops_inside_limits():
    t = make_teleop()
    for _ in range(100):
        t.step(joint=3, direction=+1, shift=False, dt=0.1)
    assert t.target[3] == 8.0


def test_layout_avoids_lerobot_record_keys():
    import inspect

    from lerobot_teleoperator_gofa_keyboard import gofa_keyboard

    src = inspect.getsource(gofa_keyboard.GoFaKeyboard._start_listener)
    for used_by_record in ("Key.left", "Key.right", "Key.esc", '"n"', '"r"', '"q"'):
        assert used_by_record not in src


def test_features_match_the_robot():
    from lerobot_robot_abb import GoFa, GoFaConfig

    assert GoFaKeyboard(GoFaKeyboardConfig()).action_features == GoFa(GoFaConfig()).action_features


def test_joint_positions_from_rws(monkeypatch):
    answer = ('{"state": [{"_type": "ms-jointtarget", "rax_1": "-3.63", "rax_2": "16.33", '
              '"rax_3": "45.59", "rax_4": "0.49", "rax_5": "28.76", "rax_6": "90.41", '
              '"eax_a": "0"}]}')

    class R:
        status_code = 200
        text = answer

        def json(self):
            import json
            return json.loads(answer)

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", lambda *a, **k: R())
    assert rws.joint_positions_deg() == [-3.63, 16.33, 45.59, 0.49, 28.76, 90.41]


def test_lerobot_discovers_both_plugins():
    """What lerobot-record does: find installed plugins by name, then build from config."""
    from lerobot.robots import RobotConfig
    from lerobot.robots.utils import make_robot_from_config
    from lerobot.teleoperators import TeleoperatorConfig
    from lerobot.teleoperators.utils import make_teleoperator_from_config
    from lerobot.utils.import_utils import register_third_party_plugins

    register_third_party_plugins()
    robot = make_robot_from_config(RobotConfig.get_choice_class("gofa")())
    teleop = make_teleoperator_from_config(TeleoperatorConfig.get_choice_class("gofa_keyboard")())
    assert type(robot).__name__ == "GoFa"
    assert type(teleop).__name__ == "GoFaKeyboard"


def test_start_position_is_read_at_first_action_not_at_connect():
    """lerobot-record connects the teleop before the robot; the robot may move in between."""
    class FakeRws:
        def __init__(self):
            self.position = [0.0, 0.0, 0.0, 0.0, 0.0, 112.0]  # where the robot was

        def joint_limits_deg(self):
            return [(-170.0, 170.0)] * 6

        def joint_positions_deg(self):
            return list(self.position)

    t = GoFaKeyboard(GoFaKeyboardConfig())
    rws = FakeRws()
    t._rws = rws
    t.limits = rws.joint_limits_deg()
    rws.position[5] = 90.0  # robot.connect() restarted RAPID and the robot moved
    action = t.get_action()
    assert action["j6.pos"] == 90.0


def test_home_brings_all_joints_back_together():
    t = make_teleop()
    t.config.home_speed_deg_s = 10.0
    t.home = [0.0] * 6
    t.target = [4.0, -2.0, 0.0, 0.0, 0.0, 1.0]
    assert not t.step_home(dt=0.2)  # largest joint moves 2 degrees, the others in step
    assert t.target == [2.0, -1.0, 0.0, 0.0, 0.0, 0.5]
    assert t.step_home(dt=0.2)
    assert t.target == [0.0] * 6


def test_home_defaults_to_start_pose_and_runs_in_get_action():
    class FakeRws:
        def joint_positions_deg(self):
            return [10.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    t = GoFaKeyboard(GoFaKeyboardConfig())
    t._rws = FakeRws()
    t.limits = [(-170.0, 170.0)] * 6
    t.get_action()
    assert t.home == [10.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    t.target[0] = 10.5
    t.homing = True
    t._last_time -= 0.05  # 50 ms since the last call, 1.5 degrees at 30 deg/s
    assert t.get_action()["j1.pos"] == 10.0
    assert not t.homing
