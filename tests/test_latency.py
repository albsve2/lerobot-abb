"""Frame-to-action latency: the recorder, the made-up delay and the rollout wrappers."""

import math
import time
from types import SimpleNamespace

import pytest

from lerobot_robot_abb.latency import LatencyRecorder, install, percentile
from test_recovery import make_robot


class Clock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t


def test_percentile_is_nearest_rank():
    assert percentile([3, 1, 2, 4], 50) == 2
    assert percentile([3, 1, 2, 4], 90) == 4
    assert math.isnan(percentile([], 50))


def test_recorder_summary_and_csv(tmp_path):
    clock = Clock()
    rec = LatencyRecorder(clock=clock)
    for age in (0.1, 0.2, 0.3, 0.4):
        rec.add(age, "rtc")
        clock.t += 0.1
    rec.add(-1.0, "rtc")  # clocks disagree: ignored
    s = rec.summary()
    assert s["actions"] == 4
    assert s["median_ms"] == pytest.approx(200)
    assert s["max_ms"] == pytest.approx(400)
    lines = rec.write_csv(tmp_path / "a.csv").read_text().splitlines()
    assert lines[0] == "t_s,age_ms,mode"
    assert len(lines) == 5


def test_frame_for_maps_lerobots_stamp_to_the_frame_time():
    rec = LatencyRecorder()
    rec.observed(10.0, 9.95)
    assert rec.frame_for(10.0) == 9.95
    assert rec.frame_for(11.0) == 11.0  # unknown: LeRobot's own stamp


class Cam:
    """A camera whose latest frame was stamped age_s ago on a fixed perf_counter clock."""

    def __init__(self, age_s):
        self.age_s = age_s

    def async_read(self):
        return "frame"

    @property
    def latest_timestamp(self):
        return 50.0 - self.age_s


def connected_robot(**config):
    robot = make_robot(**config)
    robot._connected = True
    return robot


def test_frame_time_is_the_oldest_camera_frame(monkeypatch):
    # Fixed clocks: on Windows time.monotonic() only ticks every 15.6 ms.
    monkeypatch.setattr(time, "monotonic", lambda: 100.0)
    monkeypatch.setattr(time, "perf_counter", lambda: 50.0)
    robot = connected_robot()
    robot.cameras = {"front": Cam(0.01), "wrist": Cam(0.05)}
    robot.get_observation()
    assert robot.frame_time == pytest.approx(99.95)


def test_frame_time_without_cameras_is_now():
    robot = connected_robot()
    before = time.monotonic()
    robot.get_observation()
    assert before <= robot.frame_time <= time.monotonic()


def test_observation_delay_hands_out_old_observations():
    robot = connected_robot(observation_delay_ms=50)
    robot.egm.feedback = [1.0] * 6
    first = robot.get_observation()
    robot.egm.feedback = [2.0] * 6
    assert robot.get_observation() is first  # nothing 50 ms old yet but the first
    time.sleep(0.1)  # well past 50 ms, also with Windows' coarse clock
    robot.egm.feedback = [3.0] * 6
    late = robot.get_observation()
    assert late["j1.pos"] == 2.0  # the newest one that is at least 50 ms old
    assert time.monotonic() - robot.frame_time >= 0.05


def test_install_measures_rtc_and_sync(monkeypatch):
    from lerobot.inference.execution import ChunkRuntime
    from lerobot.inference.sync import SyncInferenceEngine
    from lerobot.rollout.robot_wrapper import ThreadSafeRobot

    provenance = SimpleNamespace(capture_time=50.0)
    queue = {"n": 0}
    monkeypatch.setattr(ThreadSafeRobot, "get_observation", lambda self: {"x": 1})
    monkeypatch.setattr(ChunkRuntime, "pop", lambda self: ("action", provenance))
    monkeypatch.setattr(SyncInferenceEngine, "get_action", lambda self, obs: "action")

    clock = Clock(50.3)
    rec = LatencyRecorder(clock=clock)
    assert len(install(rec)) == 3

    wrapper = SimpleNamespace(_observation_time=50.0, _robot=SimpleNamespace(frame_time=49.9))
    ThreadSafeRobot.get_observation(wrapper)
    ChunkRuntime.pop(SimpleNamespace(clock=clock))
    assert rec.samples[-1][1:] == (pytest.approx(0.4), "rtc")  # from the frame, not the stamp

    policy = SimpleNamespace(count_queued_actions=lambda: queue["n"])
    engine = SimpleNamespace(_policy=policy)
    clock.t = 50.5
    SyncInferenceEngine.get_action(engine, {})  # queue empty: a new chunk from frame 49.9
    queue["n"] = 5
    wrapper._robot.frame_time = 50.4
    ThreadSafeRobot.get_observation(wrapper)
    clock.t = 50.6
    SyncInferenceEngine.get_action(engine, {})  # from the same chunk: still frame 49.9
    assert [round(a, 3) for _, a, m in rec.samples if m == "sync"] == [0.6, 0.7]
