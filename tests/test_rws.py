"""RWS client and the restart path in GoFa.connect(), without a controller."""

import pytest

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_robot_abb.rws import RwsClient, RwsError


class FakeResponse:
    def __init__(self, status, text="{}"):
        self.status_code = status
        self.text = text

    def json(self):
        import json
        return json.loads(self.text)


def test_restart_sequence(monkeypatch):
    calls = []

    def fake_request(method, url, **kw):
        calls.append((method, url.split(":80")[1]))
        return FakeResponse(204)

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", fake_request)
    monkeypatch.setattr("time.sleep", lambda s: None)
    rws.restart_rapid()
    assert [p for _, p in calls] == [
        "/rw/rapid/execution/stop",
        "/rw/mastership/edit/request",
        "/rw/rapid/execution/resetpp",
        "/rw/mastership/edit/release",
        "/rw/rapid/execution/start",
    ]


def test_mastership_conflict_gives_a_hint(monkeypatch):
    held = '{"status": {"msg": "Requested resource is held by someone else"}}'

    def fake_request(method, url, **kw):
        if "mastership/edit/request" in url:
            return FakeResponse(403, held)
        return FakeResponse(204)

    rws = RwsClient("https://127.0.0.1:80")
    monkeypatch.setattr(rws.session, "request", fake_request)
    monkeypatch.setattr("time.sleep", lambda s: None)
    with pytest.raises(RwsError, match="Release write access"):
        rws.restart_rapid()


class StuckThenRunningEgm:
    """EGM that only starts running after RAPID has been restarted."""

    def __init__(self):
        self.restarted = False

    def start(self):
        pass

    def wait_until_running(self, timeout_s):
        if not self.restarted:
            raise TimeoutError("stuck")

    def get_feedback(self):
        return [0.0] * 6


class FakeRws:
    def __init__(self, egm):
        self.egm = egm
        self.restarts = 0

    def restart_rapid(self):
        self.restarts += 1
        self.egm.restarted = True


def test_connect_restarts_rapid_when_egm_is_stuck():
    robot = GoFa(GoFaConfig(rws_url="https://127.0.0.1:80"))
    robot.egm = StuckThenRunningEgm()
    robot.rws = FakeRws(robot.egm)
    robot.connect()
    assert robot.rws.restarts == 1
    assert robot.is_connected


def test_connect_without_rws_does_not_restart():
    robot = GoFa(GoFaConfig())
    assert robot.rws is None
    robot.egm = StuckThenRunningEgm()
    with pytest.raises(TimeoutError):
        robot.connect()
