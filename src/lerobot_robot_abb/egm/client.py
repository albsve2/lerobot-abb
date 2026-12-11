"""EGM client running in its own thread.

The controller sends an EgmRobot message every cycle. We answer each one with an
EgmSensor message holding the latest approved target. LeRobot never talks to the
socket directly: it only calls set_target(), so a slow policy cannot block EGM.

Besides positions, every EgmRobot message tells us whether EGM is actually using our
targets (mci_state == "MCI_RUNNING"). The controller keeps streaming positions even
when EGM has stopped, so receiving packets is not enough: check is_running().

Requires egm_pb2.py, generated from ABB's egm.proto (see README).
"""

from __future__ import annotations

import logging
import socket
import threading
import time

log = logging.getLogger(__name__)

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
        self._mci_state = "MCI_UNDEFINED"
        self._motor_state = "MOTORS_UNDEFINED"
        self._force: list[float] | None = None  # measuredForce, if the controller sends it
        self._utilization: float | None = None  # utilizationRate, % of motor capacity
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

    def feedback_age(self) -> float:
        """Seconds since the last packet from the controller (inf if none yet)."""
        with self._lock:
            if not self._last_packet_time:
                return float("inf")
            return time.perf_counter() - self._last_packet_time

    @property
    def mci_state(self) -> str:
        with self._lock:
            return self._mci_state

    @property
    def motor_state(self) -> str:
        with self._lock:
            return self._motor_state

    @property
    def measured_force(self) -> list[float] | None:
        """The six values of EGM's measuredForce (force x, y, z then torque x, y, z), or
        None if the controller does not send them. What they mean depends on the
        controller's options; check them with examples/egm_status.py before use."""
        with self._lock:
            return None if self._force is None else list(self._force)

    @property
    def utilization_rate(self) -> float | None:
        """EGM's utilizationRate, or None if the controller does not send it."""
        with self._lock:
            return self._utilization

    def is_running(self, max_age_s: float = 0.1) -> bool:
        """True if packets are fresh AND EGM reports that it is using our targets."""
        return self.feedback_age() < max_age_s and self.mci_state == "MCI_RUNNING"

    def wait_for_feedback(self, timeout_s: float = 5.0) -> list[float]:
        end = time.perf_counter() + timeout_s
        while time.perf_counter() < end:
            fb = self.get_feedback()
            if fb is not None:
                return fb
            time.sleep(0.01)
        raise TimeoutError("No EGM packets received. Is the RAPID program running?")

    def wait_until_running(self, timeout_s: float = 30.0) -> None:
        end = time.perf_counter() + timeout_s
        next_report = time.perf_counter() + 2.0
        while time.perf_counter() < end:
            if self.is_running():
                return
            if time.perf_counter() >= next_report:
                age = self.feedback_age()
                if age == float("inf"):
                    log.info("Waiting for EGM: no packets yet. Is RAPID running?")
                else:
                    log.info(
                        "Waiting for EGM: packets arrive, mci state %s, motors %s",
                        self.mci_state, self.motor_state,
                    )
                next_report += 2.0
            time.sleep(0.01)
        raise TimeoutError(
            f"EGM did not start (mci state {self.mci_state}, motors {self.motor_state}). "
            "Check that RAPID is running rapid/LeRobotEGM.mod and the motors are on."
        )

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

        mci_names = egm_pb2.EgmMCIState.MCIStateType
        motor_names = egm_pb2.EgmMotorState.MotorStateType
        robot_msg = egm_pb2.EgmRobot()
        while self._running:
            try:
                data, addr = self._sock.recvfrom(2048)
            except TimeoutError:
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
                self._mci_state = mci_names.Name(robot_msg.mciState.state)
                self._motor_state = motor_names.Name(robot_msg.motorState.state)
                if robot_msg.HasField("measuredForce") and robot_msg.measuredForce.force:
                    self._force = list(robot_msg.measuredForce.force)
                if robot_msg.HasField("utilizationRate"):
                    self._utilization = robot_msg.utilizationRate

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
