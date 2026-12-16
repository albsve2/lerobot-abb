"""VR teleoperator: the controller-to-tool mapping and the teleoperator's logic, with a
fake stream of WebXR messages instead of a headset, and no controller."""

import math

import numpy as np
import pytest
from lerobot_robot_abb.kinematics import fk
from lerobot_teleoperator_gofa_vr import GoFaVR, GoFaVRConfig
from lerobot_teleoperator_gofa_vr.mapping import (
    Anchor,
    Clutch,
    goal_from_anchor,
    is_jump,
    limit_step,
    rot_z,
    rotation_angle,
    scale_rotation,
    webxr_to_base,
)

START = [119.6, 1.2, 68.0, 0.0, 20.8, 123.1]  # the lab's start pose
TOOL_MM = [0.0, 0.0, 200.0]
STILL = {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}


def webxr_quat_about_y(deg):
    """A WebXR rotation about its y axis (the vertical), as a message quaternion."""
    h = math.radians(deg) / 2
    return {"x": 0.0, "y": math.sin(h), "z": 0.0, "w": math.cos(h)}


def msg(x=0.0, y=1.0, z=0.0, orientation=STILL, move=True, gripper="open", a=False,
        scale=1.0):
    return {"position": {"x": x, "y": y, "z": z}, "orientation": orientation,
            "move": move, "gripper": gripper, "leftStickClick": a,
            "leftGrip": False, "scale": scale}


# ---------------------------------------------------------------- frames


@pytest.mark.parametrize("webxr, base", [
    ((0.0, 0.0, -1.0), (1.0, 0.0, 0.0)),   # forward (WebXR -z) is +x
    ((-1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),   # left (WebXR -x) is +y
    ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),    # up (WebXR +y) is +z
])
def test_webxr_directions_in_the_base_frame(webxr, base):
    p, _ = webxr_to_base(dict(zip("xyz", webxr)), STILL)
    assert np.allclose(p, base)


def test_view_yaw_turns_the_hand_directions():
    p, _ = webxr_to_base({"x": 0.0, "y": 0.0, "z": -1.0}, STILL, view_yaw_deg=90.0)
    assert np.allclose(p, [0.0, 1.0, 0.0])  # forward is now +y
    p, _ = webxr_to_base({"x": 0.0, "y": 0.0, "z": -1.0}, STILL, view_yaw_deg=180.0)
    assert np.allclose(p, [-1.0, 0.0, 0.0])


def test_turning_the_hand_about_the_vertical_is_a_turn_about_z():
    _, R = webxr_to_base({"x": 0, "y": 0, "z": 0}, webxr_quat_about_y(30.0))
    assert np.allclose(R, rot_z(30.0))  # counter-clockwise seen from above, both frames


# ---------------------------------------------------------------- pure helpers


def test_scale_rotation_halves_the_angle():
    half = scale_rotation(rot_z(40.0), 0.5)
    assert np.allclose(half, rot_z(20.0))


def test_limit_step_caps_position_and_rotation():
    p, R = limit_step(np.zeros(3), np.eye(3), np.array([0.1, 0.0, 0.0]), rot_z(90.0),
                      max_m=0.005, max_rad=math.radians(1.5))
    assert np.allclose(p, [0.005, 0.0, 0.0])
    assert np.allclose(R, rot_z(1.5))


def test_limit_step_reaches_a_close_goal():
    p, R = limit_step(np.zeros(3), np.eye(3), np.array([0.001, 0.0, 0.0]), rot_z(0.5),
                      max_m=0.005, max_rad=math.radians(1.5))
    assert np.allclose(p, [0.001, 0.0, 0.0]) and np.allclose(R, rot_z(0.5))


def test_jumps_are_seen_in_position_and_rotation():
    I3 = np.eye(3)
    assert not is_jump(np.zeros(3), I3, np.array([0.01, 0, 0]), I3, 0.05, 35.0)
    assert is_jump(np.zeros(3), I3, np.array([0.06, 0, 0]), I3, 0.05, 35.0)
    assert is_jump(np.zeros(3), I3, np.zeros(3), rot_z(40.0), 0.05, 35.0)


def test_goal_follows_the_hand_scaled():
    anchor = Anchor(np.zeros(3), np.eye(3), np.array([0.5, 0.2, 0.3]), np.eye(3))
    p, R = goal_from_anchor(anchor, np.array([0.1, 0.0, 0.0]), rot_z(30.0), scale=0.5)
    assert np.allclose(p, [0.55, 0.2, 0.3])
    assert np.allclose(R, rot_z(15.0))
    p, R = goal_from_anchor(anchor, np.array([0.1, 0.0, 0.0]), rot_z(30.0), scale=1.0,
                            follow_rotation=False)
    assert np.allclose(R, np.eye(3))


def test_rotation_is_applied_in_the_base_frame():
    """A tool pointing down still turns about the base's z when the hand does."""
    tool_R = np.diag([1.0, -1.0, -1.0])  # tool z pointing down
    anchor = Anchor(np.zeros(3), np.eye(3), np.zeros(3), tool_R)
    _, R = goal_from_anchor(anchor, np.zeros(3), rot_z(30.0), scale=1.0)
    assert np.allclose(R, rot_z(30.0) @ tool_R)


# ---------------------------------------------------------------- clutch


def tool_pose():
    return np.array([0.5, 0.2, 0.3]), np.eye(3)


def hand(x=0.0):
    return np.array([x, 0.0, 0.0]), np.eye(3)


def test_pressing_the_grip_does_not_move_the_tool():
    c = Clutch()
    goal = c.update(hand(0.4), True, tool_pose())
    assert np.allclose(goal[0], tool_pose()[0])


def test_released_grip_holds_and_the_next_press_anchors_again():
    c = Clutch()
    c.update(hand(0.0), True, tool_pose())
    assert c.update(hand(0.3), False, tool_pose()) is None
    goal = c.update(hand(0.3), True, tool_pose())  # the hand moved while released
    assert np.allclose(goal[0], tool_pose()[0])


def test_dropout_needs_a_new_press():
    c = Clutch()
    c.update(hand(0.0), True, tool_pose())
    assert c.update(None, True, tool_pose()) is None  # headset off, grip still held
    assert c.update(hand(0.1), True, tool_pose()) is None  # back, but still held
    assert c.update(hand(0.1), False, tool_pose()) is None  # released
    assert c.update(hand(0.1), True, tool_pose()) is not None  # pressed again


def test_tracking_jump_needs_a_new_press():
    c = Clutch()
    c.update(hand(0.0), True, tool_pose())
    assert c.update(hand(0.0), True, tool_pose(), jumped=True) is None
    assert c.update(hand(0.0), True, tool_pose()) is None
    c.update(hand(0.0), False, tool_pose())
    assert c.update(hand(0.0), True, tool_pose()) is not None


# ---------------------------------------------------------------- teleoperator


class FakeRws:
    def __init__(self, gripper=0):
        self.gripper = gripper

    def joint_limits_deg(self):
        return [(-180.0, 180.0), (-180.0, 180.0), (-225.0, 85.0),
                (-180.0, 180.0), (-180.0, 180.0), (-270.0, 270.0)]

    def joint_positions_deg(self):
        return list(START)

    def get_signal(self, name):
        return self.gripper


def make_vr(**kw):
    kw.setdefault("tool_mm", TOOL_MM)
    t = GoFaVR(GoFaVRConfig(**kw))
    t._rws = FakeRws()
    t.limits = t._rws.joint_limits_deg()
    return t


def run(t, messages, t0=100.0, hz=30.0):
    """Feed one message just before each control step, as the headset would."""
    now = t0
    action = None
    for m in messages:
        t.feed(m, now=now - 0.005)
        action = t.get_action(now=now)
        now += 1.0 / hz
    return action, now


def tool_mm(t):
    return np.array(t.tool_position_mm())


def test_tool_follows_the_hand_at_the_speed_limit():
    t = make_vr(max_speed_mm_s=150.0)
    run(t, [msg(z=0.0)])  # first action: start pose, grip pressed, anchored
    start = tool_mm(t)
    now = 100.0 + 1 / 30
    for i in range(1, 6):  # the hand moves 10 cm forward in 2 cm steps, about 10 ms apart
        t.feed(msg(z=-0.02 * i), now=now - 0.05 + 0.01 * i)
    t.get_action(now=now)
    moved = tool_mm(t) - start
    assert moved[0] == pytest.approx(5.0, abs=0.05)  # 150 mm/s for 1/30 s
    assert abs(moved[1]) < 0.05 and abs(moved[2]) < 0.05


def test_tool_reaches_the_hand_and_keeps_its_orientation():
    t = make_vr()
    R0 = fk(START, np.array(TOOL_MM) / 1000)[1]
    run(t, [msg(z=0.0)] + [msg(z=-0.03)] * 30)  # 3 cm forward, 1 s to get there
    p, R = fk(t.target, np.array(TOOL_MM) / 1000)
    assert p * 1000 - fk(START, np.array(TOOL_MM) / 1000)[0] * 1000 == pytest.approx(
        [30.0, 0.0, 0.0], abs=0.1)
    assert rotation_angle(R @ R0.T) < 1e-3


def test_tool_turns_with_the_hand_within_the_rotation_limit():
    t = make_vr(max_rot_deg_s=45.0)
    R0 = fk(START, np.array(TOOL_MM) / 1000)[1]
    run(t, [msg()] + [msg(orientation=webxr_quat_about_y(10.0))] * 30)
    R = fk(t.target, np.array(TOOL_MM) / 1000)[1]
    assert np.allclose(R, rot_z(10.0) @ R0, atol=1e-3)


def test_no_grip_no_motion():
    t = make_vr()
    run(t, [msg(z=0.0, move=False), msg(z=-0.10, move=False)])
    assert t.target == START


def test_a_tracking_jump_holds_the_tool():
    t = make_vr()
    run(t, [msg(z=0.0)])
    run(t, [msg(z=-0.10)], t0=100.0 + 1 / 30)  # 10 cm between two messages
    assert np.allclose(t.target, START)
    assert t.clutch.blocked


def test_old_messages_hold_the_tool():
    t = make_vr()
    run(t, [msg(z=0.0)])
    t.feed(msg(z=-0.10), now=100.0)
    t.get_action(now=100.5)  # the last message is 0.5 s old
    assert np.allclose(t.target, START)


def test_trigger_toggles_the_gripper():
    t = make_vr(gripper_signal="ZG_DO1")
    a, now = run(t, [msg(gripper="open", move=False)])
    assert a["gripper.pos"] == 0.0
    a, now = run(t, [msg(gripper="close", move=False)], t0=now)
    assert a["gripper.pos"] == 1.0
    a, now = run(t, [msg(gripper="close", move=False)], t0=now)
    assert a["gripper.pos"] == 1.0
    a, _ = run(t, [msg(gripper="open", move=False)], t0=now)
    assert a["gripper.pos"] == 0.0


def test_a_drives_home_and_the_grip_stops_it():
    t = make_vr(home_deg=[119.6, 1.2, 68.0, 0.0, 20.8, 120.1], home_speed_deg_s=30.0)
    _, now = run(t, [msg(move=False)])
    _, now = run(t, [msg(move=False, a=True)], t0=now)
    assert t.homing
    assert t.target[5] == pytest.approx(123.1 - 1.0)  # 30 deg/s for 1/30 s
    run(t, [msg(move=True)], t0=now)
    assert not t.homing


def test_features_match_the_robot():
    from lerobot_robot_abb import GoFa, GoFaConfig

    assert GoFaVR(GoFaVRConfig()).action_features == GoFa(GoFaConfig()).action_features
    with_gripper = GoFaVR(GoFaVRConfig(gripper_signal="ZG_DO1")).action_features
    assert "gripper.pos" in with_gripper


def test_lerobot_discovers_gofa_vr():
    from lerobot.teleoperators import TeleoperatorConfig
    from lerobot.teleoperators.utils import make_teleoperator_from_config
    from lerobot.utils.import_utils import register_third_party_plugins

    register_third_party_plugins()
    teleop = make_teleoperator_from_config(TeleoperatorConfig.get_choice_class("gofa_vr")())
    assert type(teleop).__name__ == "GoFaVR"


def test_teleop_events_for_hil_serl():
    from lerobot.teleoperators.utils import TeleopEvents

    t = make_vr()
    t.feed(msg(move=True), now=100.0)
    ev = t.get_teleop_events(now=100.01)
    assert ev[TeleopEvents.IS_INTERVENTION] and not ev[TeleopEvents.SUCCESS]
    b = msg(move=False)
    b["leftGrip"] = True
    t.feed(b, now=100.02)
    ev = t.get_teleop_events(now=100.03)
    assert ev[TeleopEvents.SUCCESS] and ev[TeleopEvents.TERMINATE_EPISODE]
    assert not ev[TeleopEvents.IS_INTERVENTION]
    assert not t.get_teleop_events(now=100.04)[TeleopEvents.SUCCESS]  # once per press
    assert not t.get_teleop_events(now=101.0)[TeleopEvents.IS_INTERVENTION]  # stale


def stick(x, move=False):
    m = msg(move=move)
    m["leftStickX"] = x
    return m


def test_left_stick_turns_joint_6_only():
    t = make_vr(stick_turn_deg_s=45.0, follow_rotation=False)
    run(t, [stick(0.0)])
    before = list(t.target)
    run(t, [stick(1.0)] * 30, t0=101.0)  # one second at full turn
    turned = [a - b for a, b in zip(t.target, before)]
    assert turned[5] == pytest.approx(45.0, abs=2.0)
    assert max(abs(v) for v in turned[:5]) < 0.5
    assert tool_mm(t) == pytest.approx(np.array(fk(before, np.array(TOOL_MM) / 1000)[0]) * 1000,
                                       abs=0.5)


def test_resting_stick_does_nothing_and_turn_survives_moving():
    t = make_vr(stick_turn_deg_s=45.0, follow_rotation=False)
    run(t, [stick(0.0)])
    before = list(t.target)
    run(t, [stick(0.1)] * 15, t0=101.0)  # inside the dead zone
    assert t.target == pytest.approx(before)
    # hold the trigger and turn: the turn is kept although rotation is not followed
    run(t, [stick(1.0, move=True)] * 15, t0=102.0)
    assert t.target[5] - before[5] == pytest.approx(22.5, abs=2.0)


def test_page_sends_the_left_stick():
    teleop = pytest.importorskip("teleop")
    from pathlib import Path

    from lerobot_teleoperator_gofa_vr.frontend import patch_page

    html = patch_page((Path(teleop.__file__).parent / "index.html").read_text("utf-8"))
    assert "inputSource.handedness === 'left'" in html
    assert "leftStickX: teleopJoystick.leftStickX || 0," in html
    assert "gamepad.axes.length > 2 ? gamepad.axes[2]" in html


def buttons(x=False, y=False, stick_x=0.0):
    m = msg(move=False)
    m.update(leftX=x, leftY=y, leftStickX=stick_x)
    return m


def test_x_switches_to_joint_mode_and_y_picks_the_joint():
    t = make_vr()
    run(t, [buttons()])
    assert t.mode_text() == "linear"
    run(t, [buttons(x=True), buttons()], t0=101.0)
    assert t.mode_text() == "joint j6"
    run(t, [buttons(y=True), buttons(), buttons(y=True), buttons()], t0=102.0)
    assert t.mode_text() == "joint j2"
    run(t, [buttons(x=True)] * 5, t0=103.0)  # held: one switch only
    assert t.mode == "linear"


def test_joint_mode_turns_only_the_chosen_joint():
    t = make_vr(joint_speed_deg_s=20.0)
    run(t, [buttons()])
    run(t, [buttons(x=True), buttons(), buttons(y=True), buttons(), buttons(y=True),
            buttons()], t0=101.0)  # joint mode, j2
    before = list(t.target)
    run(t, [buttons(stick_x=1.0)] * 30, t0=102.0)  # one second
    turned = [a - b for a, b in zip(t.target, before)]
    assert turned[1] == pytest.approx(20.0, abs=1.5)
    assert all(abs(v) < 1e-9 for i, v in enumerate(turned) if i != 1)
    assert "JOINT J2" in t.status_lines()[0] and "MOVE" in t.status_lines()[0]


def test_joint_mode_stops_at_the_joint_limit():
    t = make_vr(joint_speed_deg_s=20.0)
    run(t, [buttons()])
    run(t, [buttons(x=True), buttons()], t0=101.0)  # j6, limits ±270 with 2° margin
    t.target[5] = 267.5
    run(t, [buttons(stick_x=1.0)] * 10, t0=102.0)
    assert t.target[5] <= 268.0
    assert t.refused == "a joint limit"
    assert "stop: a joint limit" in t.status_lines()


def test_status_lines_show_mode_gripper_and_buttons():
    t = make_vr(gripper_signal="ZG_DO1")
    run(t, [msg()])
    lines = t.status_lines()
    assert lines[0].startswith("LINEAR")
    assert lines[1] == "gripper open"
    assert lines[-1].startswith("Left trigger: help")
    help_text = "\n".join(t.help_lines())
    for word in ("B / A", "Thumbstick", "joint mode", "help", "drive home"):
        assert word in help_text


def sticks(rx=0.0, ry=0.0, up=False, down=False, move=False):
    m = msg(move=move)
    m.update(rightStickX=rx, rightStickY=ry, reservedButtonB=up, reservedButtonA=down)
    return m


@pytest.mark.parametrize("kw, axis, sign", [
    ({"ry": -1.0}, 0, 1),   # right stick forward: +x, like the hand forward
    ({"rx": 1.0}, 1, -1),   # right stick right: -y
    ({"up": True}, 2, 1),   # B held: up
    ({"down": True}, 2, -1),  # A held: down
])
def test_sticks_jog_the_tool(kw, axis, sign):
    t = make_vr(jog_speed_mm_s=60.0)
    run(t, [sticks()])
    start = tool_mm(t)
    run(t, [sticks(**kw)] * 30, t0=101.0)  # one second
    moved = tool_mm(t) - start
    assert sign * moved[axis] == pytest.approx(62.0, abs=4.0)  # plus the first, longer step
    assert np.delete(np.abs(moved), axis).max() < 1.0


def test_view_yaw_turns_the_stick_like_the_hand():
    t = make_vr(jog_speed_mm_s=60.0, view_yaw_deg=180.0)
    run(t, [sticks()])
    start = tool_mm(t)
    run(t, [sticks(ry=-1.0)] * 30, t0=101.0)
    assert (tool_mm(t) - start)[0] == pytest.approx(-62.0, abs=4.0)


def test_page_sends_both_sticks_and_clicks_the_scale():
    teleop = pytest.importorskip("teleop")
    from pathlib import Path

    from lerobot_teleoperator_gofa_vr.frontend import patch_page

    html = patch_page((Path(teleop.__file__).parent / "index.html").read_text("utf-8"))
    for key in ("rightStickX", "rightStickY", "leftStickY"):
        assert f"{key}: teleopJoystick.{key} || 0" in html
    assert "leftGrip: !!teleopJoystick.leftGrip" in html
    assert "leftStickClick: !!teleopJoystick.leftStickClick" in html
    assert "const gamepadAxis = 0;" in html
