"""Open/close gripper driven by digital signals on the controller, through RWS.

Fits grippers wired to the controller's I/O, for example a Zimmer MATCH gripper behind
a Zimmer SCM module, which turns IO-Link into plain digital inputs and outputs.

    close_signal    output: 1 closes, 0 opens                     (required)
    open_signal     output that must be the opposite of close     (optional, for
                    grippers with separate open and close inputs)
    closed_signal   input: 1 when the gripper reports closed       (optional)

LeRobot sees one value, gripper.pos: 0.0 open, 1.0 closed. Actions at or above 0.5 close.

Writes happen only when the command changes, so a 30 Hz loop sends one request per
open or close, not 30 per second. The feedback input is read by a background thread,
so get_observation() never waits for the network.
"""

from __future__ import annotations

import logging
import threading
import time

from .rws import RwsClient, RwsError

log = logging.getLogger(__name__)


class RwsGripper:
    def __init__(
        self,
        rws: RwsClient,
        close_signal: str,
        open_signal: str | None = None,
        closed_signal: str | None = None,
        poll_hz: float = 20.0,
        stale_after_s: float = 1.0,
    ):
        self.rws = rws
        self.close_signal = close_signal
        self.open_signal = open_signal
        self.closed_signal = closed_signal
        self.poll_period_s = 1.0 / poll_hz
        self.stale_after_s = stale_after_s
        self.commanded: bool | None = None  # True = closed
        self._feedback: bool | None = None
        self._feedback_time = 0.0
        self._error: Exception | None = None
        self._lock = threading.Lock()  # one request at a time on the shared session
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def connect(self) -> None:
        # Start from what the controller already does, so connecting never moves the jaws.
        with self._lock:
            self.commanded = self.rws.get_signal(self.close_signal) == 1
        if self.closed_signal is not None:
            self._read_feedback()  # fails here, early, if the name is wrong
            self._stop.clear()
            self._thread = threading.Thread(target=self._poll, name="gripper-poll", daemon=True)
            self._thread.start()

    def disconnect(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def command(self, close: bool) -> None:
        if close == self.commanded:
            return
        with self._lock:
            # Release the other output first, so both are never 1 at the same time.
            if self.open_signal is not None and close:
                self.rws.set_signal(self.open_signal, 0)
            self.rws.set_signal(self.close_signal, int(close))
            if self.open_signal is not None and not close:
                self.rws.set_signal(self.open_signal, 1)
        self.commanded = close
        log.info("Gripper %s", "close" if close else "open")

    def state(self) -> float:
        """0.0 open, 1.0 closed. Without a feedback input, the last command."""
        if self.closed_signal is None:
            return float(self.commanded)
        age = time.perf_counter() - self._feedback_time
        if age > self.stale_after_s:
            raise RwsError(f"No gripper feedback for {age:.1f} s: {self._error}")
        return float(self._feedback)

    def _read_feedback(self) -> None:
        with self._lock:
            value = self.rws.get_signal(self.closed_signal) == 1
        self._feedback = value
        self._feedback_time = time.perf_counter()

    def _poll(self) -> None:
        while not self._stop.wait(self.poll_period_s):
            try:
                self._read_feedback()
                self._error = None
            except RwsError as err:
                if self._error is None:
                    log.warning("Gripper feedback read failed: %s", err)
                self._error = err
