"""Open/close gripper driven by digital signals on the controller, through RWS.

Fits grippers wired to the controller's I/O, for example a Zimmer MATCH gripper behind
a Zimmer SCM module, which turns IO-Link into plain digital inputs and outputs.

    close_signal    output: 1 closes, 0 opens                     (required)
    open_signal     output that must be the opposite of close     (optional, for
                    grippers with separate open and close inputs)
    closed_signal   input: 1 when the gripper reports closed       (optional; several
                    inputs separated by commas count as closed if any is true, and
                    "!name" means "closed when this input is 0", for example
                    "!ZG_DI0" for Zimmer's "is opened")
    init_signals    outputs set once in connect(), before anything else, for example
                    "ZG_DO3=1,ZG_DO5=0,ZG_DO6=1,ZG_DO7=0": Zimmer's motor on and
                    workpiece (recipe) 2. Without a valid workpiece a Zimmer gripper
                    ignores Grip and Release.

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
        init_signals: str | None = None,
        poll_hz: float = 20.0,
        stale_after_s: float = 1.0,
        fail_after_s: float = 10.0,
        retry_after_s: float = 1.0,
    ):
        self.rws = rws
        self.close_signal = close_signal
        self.open_signal = open_signal
        self.closed_signal = closed_signal
        self.init_signals = parse_signal_values(init_signals)
        self.poll_period_s = 1.0 / poll_hz
        self.stale_after_s = stale_after_s
        self.fail_after_s = fail_after_s
        self.retry_after_s = retry_after_s
        self._retry_at = 0.0  # after a failed write, wait this long before the next try
        self._write_error: Exception | None = None
        self._last_stale_warning = 0.0
        self.commanded: bool | None = None  # True = closed
        self._feedback: bool | None = None
        self._feedback_time = 0.0
        self._error: Exception | None = None
        self._lock = threading.Lock()  # one request at a time on the shared session
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def connect(self) -> None:
        for name, value in self.init_signals:
            self.rws.set_signal(name, value)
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
        """Open or close. A failed write is not an error for the caller: the gripper
        keeps its last state, and the write is tried again after retry_after_s, as long
        as the same command keeps coming (the 30 Hz loop sends it every step)."""
        if close == self.commanded:
            return
        now = time.perf_counter()
        if now < self._retry_at:
            return
        try:
            with self._lock:
                # Release the other output first, so both are never 1 at the same time.
                if self.open_signal is not None and close:
                    self.rws.set_signal(self.open_signal, 0)
                self.rws.set_signal(self.close_signal, int(close))
                if self.open_signal is not None and not close:
                    self.rws.set_signal(self.open_signal, 1)
        except RwsError as err:
            if self._write_error is None:
                log.warning("Gripper %s failed, retrying every %.0f s: %s",
                            "close" if close else "open", self.retry_after_s, err)
            self._write_error = err
            self._retry_at = now + self.retry_after_s
            return
        if self._write_error is not None:
            log.info("Gripper writes work again")
            self._write_error = None
        self.commanded = close
        log.info("Gripper %s", "close" if close else "open")

    def state(self) -> float:
        """0.0 open, 1.0 closed. Without a feedback input, the last command.

        Short gaps in the feedback (RWS busy, a dropped request) give the last known
        value and a warning. Only feedback older than fail_after_s is an error."""
        if self.closed_signal is None:
            return float(self.commanded)
        now = time.perf_counter()
        age = now - self._feedback_time
        if age > self.fail_after_s:
            raise RwsError(f"No gripper feedback for {age:.1f} s: {self._error}")
        if age > self.stale_after_s and now - self._last_stale_warning > 2.0:
            self._last_stale_warning = now
            log.warning("Gripper feedback is %.1f s old, using the last value: %s",
                        age, self._error)
        return float(self._feedback)

    def _read_feedback(self) -> None:
        with self._lock:
            value = any(self._is_closed(name.strip()) for name in self.closed_signal.split(","))
        self._feedback = value
        self._feedback_time = time.perf_counter()

    def _is_closed(self, name: str) -> bool:
        if name.startswith("!"):
            return self.rws.get_signal(name[1:]) == 0
        return self.rws.get_signal(name) == 1

    def _poll(self) -> None:
        while not self._stop.wait(self.poll_period_s):
            try:
                self._read_feedback()
                self._error = None
            except RwsError as err:
                if self._error is None:
                    log.warning("Gripper feedback read failed: %s", err)
                self._error = err


def parse_signal_values(text: str | None) -> list[tuple[str, int]]:
    """'a=1, b=0' -> [('a', 1), ('b', 0)]."""
    if not text:
        return []
    pairs = []
    for item in text.split(","):
        name, _, value = item.partition("=")
        if not name.strip() or value.strip() not in ("0", "1"):
            raise ValueError(f"Expected name=0 or name=1 in init_signals, got {item!r}")
        pairs.append((name.strip(), int(value)))
    return pairs
