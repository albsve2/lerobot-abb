"""Starting EGM, motors and recovery during a run, without a controller."""

import pytest

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_robot_abb.gofa import EgmNotRunningError, MotorsOffError

JOINTS = {f"j{i}.pos": 0.0 for i in range(1, 7)}


class FakeEgm:
    """EGM that runs, except when the test stops it. A RAPID restart starts it again."""

    def __init__(self):
        self.mci_state = "MCI_RUNNING"
        self.age = 0.0
        self.feedback = [1.0] * 6
        self.target = None

    def feedback_age(self):
        return self.age

    def get_feedback(self):
        return list(self.feedback)

    def set_target(self, joints):
        self.target = joints

    def wait_until_running(self, timeout_s):
        if self.mci_state != "MCI_RUNNING" or self.age > 0.1:
            raise TimeoutError("not running")


class FakeRws:
    def __init__(self, egm, state="motoron"):
        self.egm = egm
        self.state = state
        self.calls = []

    def controller_state(self):
        return self.state

    def stop_rapid(self):
        self.calls.append("stop")

    def motors_on(self):
        self.calls.append("motors_on")
        self.state = "motoron"

    def restart_rapid(self):
        self.calls.append("restart")
        if self.state == "motoron":
            self.egm.mci_state = "MCI_RUNNING"
            self.egm.age = 0.0


def make_robot(state="motoron", **config):
    config.setdefault("max_joint_accel_deg_s2", 0.0)  # checked in test_safety
    robot = GoFa(GoFaConfig(rws_url="https://127.0.0.1:80", **config))
    robot.egm = FakeEgm()
    robot.rws = FakeRws(robot.egm, state)
    robot._last_target = [0.0] * 6
    return robot


def test_motors_off_gives_a_clear_error_at_once():
    robot = make_robot(state="motoroff")
    with pytest.raises(MotorsOffError, match="motors_on=true"):
        robot._start_egm(may_switch_motors_on=False)
    assert robot.rws.calls == []  # nothing was touched


def test_motors_on_switches_them_on_in_the_allowed_order():
    robot = make_robot(state="motoroff")
    robot._start_egm(may_switch_motors_on=True)
    assert robot.rws.calls == ["stop", "motors_on", "restart"]


@pytest.mark.parametrize("state", ["guardstop", "emergencystop"])
def test_never_overrides_a_safety_stop(state):
    robot = make_robot(state=state)
    with pytest.raises(MotorsOffError):
        robot._start_egm(may_switch_motors_on=True)
    assert robot.rws.calls == []


def test_recovers_when_egm_stops_during_a_run():
    robot = make_robot()
    robot.egm.mci_state = "MCI_STOPPED"
    robot.egm.feedback = [5.0] * 6  # where the robot really stands now
    sent = robot.send_action({f"j{i}.pos": 90.0 for i in range(1, 7)})
    assert robot.rws.calls == ["restart"]
    assert robot._recoveries == 1
    # The step limit starts from the real position, not the old target.
    assert all(v == 7.0 for v in sent.values())


def test_recovers_when_packets_stop():
    robot = make_robot()
    robot.egm.age = 5.0
    robot.get_observation()
    assert robot.rws.calls == ["restart"]


def test_gives_up_after_max_recoveries():
    robot = make_robot(max_recoveries=2)
    for _ in range(2):
        robot.egm.mci_state = "MCI_STOPPED"
        robot.send_action(JOINTS)
    robot.egm.mci_state = "MCI_STOPPED"
    with pytest.raises(EgmNotRunningError):
        robot.send_action(JOINTS)
    assert robot.rws.calls == ["restart", "restart"]


def test_never_switches_motors_on_during_a_run():
    robot = make_robot(motors_on=True)
    robot.egm.mci_state = "MCI_STOPPED"
    robot.rws.state = "motoroff"  # for example after a protective stop
    with pytest.raises(MotorsOffError):
        robot.send_action(JOINTS)
    assert "motors_on" not in robot.rws.calls
    assert robot.egm.target is None  # nothing was sent


def test_no_recovery_without_rws():
    robot = GoFa(GoFaConfig())
    robot.egm = FakeEgm()
    robot._last_target = [0.0] * 6
    robot.egm.mci_state = "MCI_STOPPED"
    with pytest.raises(EgmNotRunningError):
        robot.send_action(JOINTS)


class FakeCamera:
    def __init__(self, order):
        self.order = order
        self.is_connected = False

    def connect(self):
        self.order.append("camera")
        self.is_connected = True

    def disconnect(self):
        self.order.append("camera off")
        self.is_connected = False


def _connectable(order):
    robot = make_robot()
    robot.cameras = {"front": FakeCamera(order)}
    robot.egm.start = lambda: order.append("egm")
    robot.rws.joint_limits_deg = lambda: [(-170.0, 170.0)] * 6
    return robot


def test_cameras_connect_before_egm_starts():
    """A slow camera start must not happen while EGM waits for answers from the PC."""
    order = []
    robot = _connectable(order)
    robot.connect()
    assert order == ["camera", "egm"]
    assert robot.is_connected


def test_cameras_are_released_if_egm_does_not_start():
    order = []
    robot = _connectable(order)
    robot.egm.mci_state = "MCI_STOPPED"
    robot.rws.restart_rapid = lambda: None  # RAPID restart refused, EGM stays stopped
    with pytest.raises(TimeoutError):
        robot.connect()
    assert order == ["camera", "egm", "camera off"]
