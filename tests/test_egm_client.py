"""EgmClient against a fake controller over real UDP on localhost.

The fake behaves like the controller: it streams EgmRobot messages every 4 ms, reports
MCI_STOPPED until it has had answers for a while, then MCI_RUNNING, and moves its joints
toward the targets it receives only while running.
"""

import socket
import threading
import time

import pytest

egm_pb2 = pytest.importorskip("lerobot_robot_abb.egm.egm_pb2")
from lerobot_robot_abb.egm import EgmClient  # noqa: E402

PORT = 6531
START = [-3.63, 16.33, 45.59, 0.49, 28.76, 90.0]


class FakeController(threading.Thread):
    def __init__(self, port, start_running_after=25):
        super().__init__(daemon=True)
        self.port = port
        self.start_running_after = start_running_after
        self.pos = list(START)
        self.stop_flag = False
        self.answers = 0
        self.force = None  # measuredForce to send, if any
        self.utilization = None

    def run(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.settimeout(0.02)
        running = egm_pb2.EgmMCIState.MCI_RUNNING
        stopped = egm_pb2.EgmMCIState.MCI_STOPPED
        while not self.stop_flag:
            msg = egm_pb2.EgmRobot()
            msg.feedBack.joints.joints.extend(self.pos)
            is_running = self.answers >= self.start_running_after
            msg.mciState.state = running if is_running else stopped
            msg.motorState.state = egm_pb2.EgmMotorState.MOTORS_ON
            if self.force is not None:
                msg.measuredForce.force.extend(self.force)
            if self.utilization is not None:
                msg.utilizationRate = self.utilization
            sock.sendto(msg.SerializeToString(), ("127.0.0.1", self.port))
            try:
                reply = egm_pb2.EgmSensor()
                reply.ParseFromString(sock.recv(2048))
                self.answers += 1
                if is_running:
                    target = list(reply.planned.joints.joints)
                    self.pos = [p + 0.2 * (t - p) for p, t in zip(self.pos, target)]
            except TimeoutError:
                pass
            time.sleep(0.004)
        sock.close()


@pytest.fixture
def setup():
    client = EgmClient(PORT, watchdog_timeout_s=0.2)
    client.start()
    ctrl = FakeController(PORT)
    ctrl.start()
    yield client, ctrl
    ctrl.stop_flag = True
    ctrl.join()
    client.stop()


def test_waits_until_running_and_follows_target(setup):
    client, _ = setup
    assert client.wait_for_feedback(2) == START
    client.wait_until_running(2)
    assert client.mci_state == "MCI_RUNNING"

    target = list(START)
    target[5] = 95.0
    # Poll until there, with a generous limit: a busy CI machine runs the fake slowly.
    end = time.perf_counter() + 5.0
    while time.perf_counter() < end and abs(client.get_feedback()[5] - 95.0) >= 0.1:
        client.set_target(target)
        time.sleep(0.03)
    assert abs(client.get_feedback()[5] - 95.0) < 0.1


def test_watchdog_holds_when_targets_stop(setup):
    client, _ = setup
    client.wait_until_running(2)
    target = list(START)
    target[5] = 120.0
    client.set_target(target)  # one target, then silence
    time.sleep(0.6)
    held = client.get_feedback()[5]
    time.sleep(0.3)
    assert held < 120.0  # stopped before reaching the stale target
    assert abs(client.get_feedback()[5] - held) < 0.01  # and stays put


def test_detects_lost_controller(setup):
    client, ctrl = setup
    client.wait_until_running(2)
    assert client.is_running()
    ctrl.stop_flag = True
    ctrl.join()
    time.sleep(0.2)
    assert not client.is_running()
    assert client.feedback_age() > 0.1


def test_force_and_utilization_only_when_sent(setup):
    client, ctrl = setup
    client.wait_for_feedback(2)
    assert client.measured_force is None and client.utilization_rate is None
    ctrl.force = [1.0, -2.0, 3.5, 0.1, 0.2, 0.3]
    ctrl.utilization = 12.5
    end = time.perf_counter() + 2.0
    while time.perf_counter() < end and client.measured_force is None:
        time.sleep(0.01)
    assert client.measured_force == [1.0, -2.0, 3.5, 0.1, 0.2, 0.3]
    assert client.utilization_rate == 12.5
