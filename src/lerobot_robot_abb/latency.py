"""How old the camera frame is when the action computed from it reaches the robot.

A policy sees a frame, thinks, and its actions are sent later: with chunks, some of
them much later. This module measures that age for every action sent during
lerobot-rollout, in both inference modes:

- ``rtc``: each action carries the time of the observation it came from. The age is
  taken when LeRobot hands the action to the robot.
- ``sync``: a chunk is computed when the policy's queue is empty. Every action of
  that chunk is as old as the observation that started it.

The age starts at the oldest camera frame of the observation (``GoFa.frame_time``)
and so includes waiting for the camera and the policy, but not the time inside the
camera before the frame reaches the computer (one or two frame periods). LeRobot
times observations with time.monotonic(), which on Windows only ticks every 15.6 ms,
so each age is good to about 16 ms there.

It works by wrapping three LeRobot 0.7 methods. If they change in a later version,
``install`` says which ones it could not find and the rest keeps working.

    python examples/rollout_latency.py <the usual lerobot-rollout arguments>
"""

from __future__ import annotations

import csv
import logging
import math
import threading
import time
from collections import OrderedDict
from pathlib import Path

log = logging.getLogger(__name__)


def percentile(values: list[float], q: float) -> float:
    """Nearest-rank percentile, q in 0..100. NaN for no values."""
    if not values:
        return math.nan
    ordered = sorted(values)
    rank = max(1, math.ceil(q / 100 * len(ordered)))
    return ordered[min(rank, len(ordered)) - 1]


class LatencyRecorder:
    """Collects one age per action sent. Thread-safe: RTC sends from another thread."""

    def __init__(self, report_every_s: float = 5.0, clock=time.monotonic):
        self.clock = clock
        self.report_every_s = report_every_s
        self.samples: list[tuple[float, float, str]] = []  # (sent at, age, mode)
        self._lock = threading.Lock()
        self._frames: OrderedDict[float, float] = OrderedDict()  # sampled at -> frame time
        self.last_frame_time: float | None = None
        self.chunk_frame_time: float | None = None
        self._next_report = clock() + report_every_s
        self._since_report: list[float] = []

    # -- fed by the wrapped LeRobot methods --

    def observed(self, sampled_at: float | None, frame_time: float | None) -> None:
        """An observation was read. sampled_at is LeRobot's stamp for it."""
        frame = frame_time if frame_time is not None else sampled_at
        with self._lock:
            self.last_frame_time = frame
            if sampled_at is not None and frame is not None:
                self._frames[sampled_at] = frame
                while len(self._frames) > 500:
                    self._frames.popitem(last=False)

    def frame_for(self, sampled_at: float) -> float:
        """The camera frame time behind LeRobot's observation stamp."""
        with self._lock:
            return self._frames.get(sampled_at, sampled_at)

    def add(self, age_s: float, mode: str) -> None:
        if not math.isfinite(age_s) or age_s < 0:
            return
        now = self.clock()
        with self._lock:
            self.samples.append((now, age_s, mode))
            self._since_report.append(age_s)
            if now < self._next_report:
                return
            recent, self._since_report = self._since_report, []
            self._next_report = now + self.report_every_s
        log.info("frame to action: median %.0f ms, p90 %.0f ms, max %.0f ms (%d actions)",
                 percentile(recent, 50) * 1000, percentile(recent, 90) * 1000,
                 max(recent) * 1000, len(recent))

    # -- results --

    def summary(self) -> dict[str, float]:
        with self._lock:
            ages = [age for _, age, _ in self.samples]
        return {
            "actions": len(ages),
            "median_ms": percentile(ages, 50) * 1000,
            "p90_ms": percentile(ages, 90) * 1000,
            "max_ms": max(ages) * 1000 if ages else math.nan,
            "min_ms": min(ages) * 1000 if ages else math.nan,
        }

    def write_csv(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        with self._lock:
            rows = list(self.samples)
        start = rows[0][0] if rows else 0.0
        with path.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["t_s", "age_ms", "mode"])
            for sent, age, mode in rows:
                writer.writerow([f"{sent - start:.3f}", f"{age * 1000:.1f}", mode])
        return path


def install(recorder: LatencyRecorder) -> list[str]:
    """Wrap LeRobot's rollout so that recorder sees every observation and action.

    Returns the names of the methods it wrapped.
    """
    wrapped = []

    try:
        from lerobot.rollout.robot_wrapper import ThreadSafeRobot
    except ImportError:
        ThreadSafeRobot = None
    if ThreadSafeRobot is not None and hasattr(ThreadSafeRobot, "get_observation"):
        original_observe = ThreadSafeRobot.get_observation

        def get_observation(self, *args, **kwargs):
            obs = original_observe(self, *args, **kwargs)
            robot = getattr(self, "_robot", None)
            recorder.observed(getattr(self, "_observation_time", None),
                              getattr(robot, "frame_time", None))
            return obs

        ThreadSafeRobot.get_observation = get_observation
        wrapped.append("ThreadSafeRobot.get_observation")

    try:
        from lerobot.inference.execution import ChunkRuntime
    except ImportError:
        ChunkRuntime = None
    if ChunkRuntime is not None and hasattr(ChunkRuntime, "pop"):
        original_pop = ChunkRuntime.pop

        def pop(self, *args, **kwargs):
            item = original_pop(self, *args, **kwargs)
            if item is not None:
                provenance = item[1]
                captured = getattr(provenance, "capture_time", None)
                if captured is not None:
                    recorder.add(self.clock() - recorder.frame_for(captured), "rtc")
            return item

        ChunkRuntime.pop = pop
        wrapped.append("ChunkRuntime.pop")

    try:
        from lerobot.inference.sync import SyncInferenceEngine
    except ImportError:
        SyncInferenceEngine = None
    if SyncInferenceEngine is not None and hasattr(SyncInferenceEngine, "get_action"):
        original_get_action = SyncInferenceEngine.get_action

        def get_action(self, obs_frame, *args, **kwargs):
            policy = getattr(self, "_policy", None)
            queued = policy.count_queued_actions() if hasattr(policy, "count_queued_actions") else 0
            if queued == 0 or recorder.chunk_frame_time is None:
                recorder.chunk_frame_time = recorder.last_frame_time
            action = original_get_action(self, obs_frame, *args, **kwargs)
            if action is not None and recorder.chunk_frame_time is not None:
                recorder.add(recorder.clock() - recorder.chunk_frame_time, "sync")
            return action

        SyncInferenceEngine.get_action = get_action
        wrapped.append("SyncInferenceEngine.get_action")

    missing = {"ThreadSafeRobot.get_observation", "ChunkRuntime.pop",
               "SyncInferenceEngine.get_action"} - set(wrapped)
    if missing:
        log.warning("latency: could not wrap %s in this LeRobot version; those numbers "
                    "will be missing", ", ".join(sorted(missing)))
    return wrapped
