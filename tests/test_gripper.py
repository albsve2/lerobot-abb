"""Gripper over RWS signals, without a controller."""

import json

import pytest

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_robot_abb.gripper import RwsGripper
from lerobot_robot_abb.rws import RwsClient, RwsError
from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig

# Shortened from the virtual GoFa 12 (RobotWare 7.18), GET /rw/iosystem/signals/doGripperClose
SIGNAL_ANSWER = json.dumps({
    "_links": {"base": {"href": "https://127.0.0.1:80/rw/iosystem/"},
               "self": {"href": "signals/doGripperClose"}},
    "_embedded": {"resources": [{
        "_type": "ios-signal-li", "_title": "doGripperClose", "name": "doGripperClose",
        "type": "DO", "category": "", "lvalue": "1", "lstate": "not simulated", "devicenm": "",
    }]},
})
# POST .../set-value when the signal's Access Level is Default
ACCESS_DENIED = ('{"status": {"code": -1073445881, '
                 '"msg": "rws_resource_iosystem.cpp[3156] Rejected code:-1073445881 icode:-2"}}')


class FakeResponse:
    def __init__(self, status, text="{}"):
        self.status_code = status
        self.text = text

    def json(self):
        return json.loads(self.text)


def test_get_signal_parses_real_answer(monkeypatch):
    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", lambda *a, **k: FakeResponse(200, SIGNAL_ANSWER))
    assert rws.get_signal("doGripperClose") == 1


def test_set_signal_posts_lvalue(monkeypatch):
    calls = []

    def fake_request(method, url, **kw):
        calls.append((method, url.split(":80")[1], kw.get("data")))
        return FakeResponse(204)

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", fake_request)
    rws.set_signal("doGripperClose", 1)
    rws.set_signal("doGripperClose", 0)  # the path is looked up once
    assert calls == [("GET", "/rw/iosystem/signals/doGripperClose", None),
                     ("POST", "/rw/iosystem/signals/doGripperClose/set-value", {"lvalue": "1"}),
                     ("POST", "/rw/iosystem/signals/doGripperClose/set-value", {"lvalue": "0"})]


def test_signal_on_a_device_is_found_by_name(monkeypatch):
    """Real OmniCore: ZG_DO1 sits on EtherNetIP/ABB_Scalable_IO2 and only answers at its
    full path."""
    listing = json.dumps({"_embedded": {"resources": [
        {"_title": "EtherNetIP/ABB_Scalable_IO2/ZG_DO0"},
        {"_title": "EtherNetIP/ABB_Scalable_IO2/ZG_DO1"}]}})
    calls = []

    def fake_request(method, url, **kw):
        path = url.split(":80")[1]
        calls.append((method, path))
        if path == "/rw/iosystem/signals/ZG_DO1":
            return FakeResponse(404, '{"status": {"msg": "not found"}}')
        if path == "/rw/iosystem/signals":
            return FakeResponse(200, listing)
        return FakeResponse(204)

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", fake_request)
    rws.set_signal("ZG_DO1", 1)
    full = "/rw/iosystem/signals/EtherNetIP/ABB_Scalable_IO2/ZG_DO1"
    assert calls[-1] == ("POST", full + "/set-value")


def test_access_level_gives_a_hint(monkeypatch):
    rws = RwsClient("https://127.0.0.1:80")

    def fake_request(method, url, **kw):
        if method == "GET":
            return FakeResponse(200, SIGNAL_ANSWER)
        return FakeResponse(403, ACCESS_DENIED)

    monkeypatch.setattr(rws.session, "request", fake_request)
    with pytest.raises(RwsError, match="Access Level to All"):
        rws.set_signal("doGripperClose", 1)


class FakeRws:
    """Signals in a dict, with the cross connection from the virtual controller."""

    def __init__(self, **signals):
        self.signals = {"doGripperClose": 0, "diGripperClosed": 0, **signals}
        self.writes = []

    def get_signal(self, name):
        if name not in self.signals:
            raise RwsError(f"no signal {name}")
        return self.signals[name]

    def set_signal(self, name, value):
        self.writes.append((name, value))
        self.signals[name] = value
        if name == "doGripperClose":
            self.signals["diGripperClosed"] = value


def test_connect_keeps_current_state():
    rws = FakeRws(doGripperClose=1)
    g = RwsGripper(rws, "doGripperClose")
    g.connect()
    assert g.commanded is True
    assert rws.writes == []  # connecting never moves the jaws


def test_writes_only_on_change():
    rws = FakeRws()
    g = RwsGripper(rws, "doGripperClose")
    g.connect()
    for close in (False, True, True, True, False, False):
        g.command(close)
    assert rws.writes == [("doGripperClose", 1), ("doGripperClose", 0)]


def test_separate_open_output_is_never_on_together_with_close():
    rws = FakeRws(doGripperOpen=1)
    g = RwsGripper(rws, "doGripperClose", open_signal="doGripperOpen")
    g.connect()
    g.command(True)
    g.command(False)
    assert rws.writes == [
        ("doGripperOpen", 0), ("doGripperClose", 1),
        ("doGripperClose", 0), ("doGripperOpen", 1),
    ]


def test_state_from_feedback_input():
    rws = FakeRws()
    g = RwsGripper(rws, "doGripperClose", closed_signal="diGripperClosed", poll_hz=1000)
    g.connect()
    try:
        assert g.state() == 0.0
        g.command(True)
        g._read_feedback()  # what the poll thread does
        assert g.state() == 1.0
    finally:
        g.disconnect()


def test_wrong_feedback_name_fails_at_connect():
    g = RwsGripper(FakeRws(), "doGripperClose", closed_signal="diNoSuchSignal")
    with pytest.raises(RwsError):
        g.connect()


def test_stale_feedback_raises():
    g = RwsGripper(FakeRws(), "doGripperClose", closed_signal="diGripperClosed", stale_after_s=0)
    g._feedback, g._feedback_time = True, 0.0
    with pytest.raises(RwsError, match="No gripper feedback"):
        g.state()


class FakeEgm:
    mci_state = "MCI_RUNNING"

    def __init__(self):
        self.target = None

    def get_feedback(self):
        return [0.0] * 6

    def feedback_age(self):
        return 0.0

    def set_target(self, joints):
        self.target = joints


def make_robot():
    robot = GoFa(GoFaConfig(rws_url="https://127.0.0.1:80", gripper_close_signal="doGripperClose",
                            gripper_closed_signal="diGripperClosed"))
    robot.egm = FakeEgm()
    robot._last_target = [0.0] * 6
    robot.gripper.rws = FakeRws()
    robot.gripper.connect()
    return robot


def test_features_include_gripper_only_when_configured():
    assert "gripper.pos" not in GoFa(GoFaConfig()).action_features
    robot = GoFa(GoFaConfig(rws_url="https://127.0.0.1:80", gripper_close_signal="doGripperClose"))
    assert robot.action_features["gripper.pos"] is float
    assert robot.observation_features["gripper.pos"] is float


def test_gripper_needs_rws():
    with pytest.raises(ValueError, match="rws_url"):
        GoFa(GoFaConfig(gripper_close_signal="doGripperClose"))


def test_robot_closes_and_reports():
    robot = make_robot()
    try:
        joints = {f"j{i}.pos": 0.0 for i in range(1, 7)}
        sent = robot.send_action({**joints, "gripper.pos": 0.8})
        assert sent["gripper.pos"] == 1.0
        robot.gripper._read_feedback()
        assert robot.get_observation()["gripper.pos"] == 1.0
        sent = robot.send_action(joints)  # no gripper key: keep closed
        assert sent["gripper.pos"] == 1.0
        assert robot.gripper.rws.writes == [("doGripperClose", 1)]
    finally:
        robot.gripper.disconnect()


def test_teleop_gripper_starts_from_controller_and_toggles():
    class TeleopRws(FakeRws):
        def joint_positions_deg(self):
            return [0.0] * 6

    t = GoFaKeyboard(GoFaKeyboardConfig(gripper_signal="doGripperClose"))
    t._rws = TeleopRws(doGripperClose=1)
    t.limits = [(-170.0, 170.0)] * 6
    assert t.get_action()["gripper.pos"] == 1.0
    t.toggle_gripper()
    assert t.get_action()["gripper.pos"] == 0.0


def test_teleop_and_robot_features_match_with_gripper():
    robot = GoFa(GoFaConfig(rws_url="https://127.0.0.1:80", gripper_close_signal="doGripperClose"))
    teleop = GoFaKeyboard(GoFaKeyboardConfig(gripper_signal="doGripperClose"))
    assert teleop.action_features == robot.action_features


def test_several_closed_inputs_count_as_closed_if_any_is_one():
    rws = FakeRws(ZG_DO1=0, ZG_DI3=0, ZG_DI7=1)
    g = RwsGripper(rws, "ZG_DO1", closed_signal="ZG_DI3, ZG_DI7")
    g._read_feedback()
    assert g._feedback is True
    rws.signals["ZG_DI7"] = 0
    g._read_feedback()
    assert g._feedback is False


def test_zimmer_setup_from_the_real_controller():
    """Read on the real GoFa: the MATCH app sets motor on and workpiece 2, and
    ZG_DI0 ("is opened") is the only input that changes between open and closed."""
    rws = FakeRws(ZG_DO0=0, ZG_DO1=0, ZG_DO3=0, ZG_DO5=1, ZG_DO6=0, ZG_DO7=0, ZG_DI0=1)
    g = RwsGripper(rws, "ZG_DO1", "ZG_DO0", "!ZG_DI0",
                   init_signals="ZG_DO3=1, ZG_DO5=0, ZG_DO6=1, ZG_DO7=0")
    g.connect()
    try:
        assert [rws.signals[s] for s in ("ZG_DO3", "ZG_DO5", "ZG_DO6", "ZG_DO7")] == [1, 0, 1, 0]
        assert g.state() == 0.0  # opened
        g.command(True)
        assert (rws.signals["ZG_DO1"], rws.signals["ZG_DO0"]) == (1, 0)
        rws.signals["ZG_DI0"] = 0
        g._read_feedback()
        assert g.state() == 1.0
    finally:
        g.disconnect()


def test_init_signals_are_checked():
    with pytest.raises(ValueError):
        RwsGripper(FakeRws(), "ZG_DO1", init_signals="ZG_DO3=on")


class FlakyRws(FakeRws):
    """Like FakeRws, but the network can be switched off."""

    def __init__(self, **signals):
        super().__init__(**signals)
        self.down = False

    def get_signal(self, name):
        if self.down:
            raise RwsError("RWS not reachable: timed out")
        return super().get_signal(name)

    def set_signal(self, name, value):
        if self.down:
            raise RwsError("RWS not reachable: timed out")
        super().set_signal(name, value)


def test_failed_write_is_retried_not_raised(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("lerobot_robot_abb.gripper.time.perf_counter", lambda: clock[0])
    rws = FlakyRws()
    g = RwsGripper(rws, "doGripperClose", retry_after_s=1.0)
    g.connect()
    rws.down = True
    g.command(True)  # fails quietly, the gripper keeps its state
    assert g.commanded is False
    rws.down = False
    clock[0] += 0.5
    g.command(True)  # too soon: no new request, so a dead link cannot slow the loop
    assert rws.writes == []
    clock[0] += 0.6
    g.command(True)
    assert g.commanded is True
    assert rws.writes == [("doGripperClose", 1)]


def test_short_feedback_gap_keeps_last_value(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("lerobot_robot_abb.gripper.time.perf_counter", lambda: clock[0])
    rws = FlakyRws(doGripperClose=1, diGripperClosed=1)
    g = RwsGripper(rws, "doGripperClose", closed_signal="diGripperClosed",
                   stale_after_s=1.0, fail_after_s=10.0)
    g._read_feedback()  # what connect() and the poll thread do
    clock[0] += 3.0  # RWS gone for 3 s
    assert g.state() == 1.0
    clock[0] += 8.0  # 11 s: something is really wrong
    with pytest.raises(RwsError, match="No gripper feedback"):
        g.state()


def test_send_action_survives_a_gripper_write_failure(monkeypatch):
    rws = FlakyRws()
    g = RwsGripper(rws, "doGripperClose")
    g.connect()
    rws.down = True
    g.command(True)  # what send_action does with gripper.pos 1.0
    assert float(g.commanded) == 0.0  # recorded as still open, which is the truth
