"""EGM client running in its own thread.

The controller sends an EgmRobot message every cycle. We answer each one with an
EgmSensor message holding the latest approved target. LeRobot never talks to the
socket directly: it only calls set_target(), so a slow policy cannot block EGM.

Requires egm_pb2.py, generated from ABB's egm.proto (see README).
"""

from __future__ import annotations

import socket
import threading
import time

# perf_counter, not monotonic: on Windows monotonic only ticks every ~15.6 ms,
# which makes 4 ms EGM intervals look like 0 or 31 ms.

JOINTS = 6


class EgmClient:
    def __init__(self, port: int, watchdog_timeout_s: float = 0.2):
        self.port = port
        self.watchdog_timeout_s = watchdog_timeout_s

        self._lock = threading.Lock()
        self._target_deg: list[float] | None = None
        self._target_time = 0.0
        self._feedback_deg: list[float] | None = None
        self._last_packet_time = 0.0
        self._intervals: list[float] = []  # for jitter measurements in phase 1

        self._sock: socket.socket | None = None
        self._thread: threading.Thread | None = None
        self._running = False
        self._seq = 0

    # ---- public API used by the GoFa class ----

    def start(self) -> None:
        from . import egm_pb2  # noqa: F401  fail early if the proto is not built

        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("", self.port))
        self._sock.settimeout(1.0)
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="egm", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._sock is not None:
            self._sock.close()

    def set_target(self, joints_deg: list[float]) -> None:
        with self._lock:
            self._target_deg = list(joints_deg)
            self._target_time = time.perf_counter()

    def get_feedback(self) -> list[float] | None:
        with self._lock:
            return None if self._feedback_deg is None else list(self._feedback_deg)

    def wait_for_feedback(self, timeout_s: float = 5.0) -> list[float]:
        end = time.perf_counter() + timeout_s
        while time.perf_counter() < end:
            fb = self.get_feedback()
            if fb is not None:
                return fb
            time.sleep(0.01)
        raise TimeoutError("No EGM packets received. Is the RAPID program running EGMRunJoint?")

    def jitter_stats(self) -> dict[str, float]:
        with self._lock:
            iv = list(self._intervals)
        if not iv:
            return {}
        iv.sort()
        return {
            "n": len(iv),
            "mean_ms": 1000 * sum(iv) / len(iv),
            "p99_ms": 1000 * iv[int(0.99 * (len(iv) - 1))],
            "max_ms": 1000 * iv[-1],
        }

    # ---- EGM thread ----

    def _loop(self) -> None:
        from . import egm_pb2

        robot_msg = egm_pb2.EgmRobot()
        while self._running:
            try:
                data, addr = self._sock.recvfrom(2048)
            except socket.timeout:
                continue

            now = time.perf_counter()
            robot_msg.ParseFromString(data)
            feedback = list(robot_msg.feedBack.joints.joints)[:JOINTS]

            with self._lock:
                if self._last_packet_time:
                    self._intervals.append(now - self._last_packet_time)
                    if len(self._intervals) > 100_000:
                        self._intervals = self._intervals[-50_000:]
                self._last_packet_time = now
                self._feedback_deg = feedback

                stale = (now - self._target_time) > self.watchdog_timeout_s
                if self._target_deg is None or stale:
                    # Watchdog: no fresh target, hold the current position.
                    target = feedback
                else:
                    target = self._target_deg

            self._sock.sendto(self._build_sensor_msg(egm_pb2, target), addr)

    def _build_sensor_msg(self, egm_pb2, joints_deg: list[float]) -> bytes:
        self._seq += 1
        msg = egm_pb2.EgmSensor()
        msg.header.seqno = self._seq
        msg.header.tm = int(time.perf_counter() * 1000) & 0xFFFFFFFF
        msg.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
        msg.planned.joints.joints.extend(joints_deg)
        return msg.SerializeToString()
