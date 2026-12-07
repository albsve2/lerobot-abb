"""Minimal RWS 2.0 client (OmniCore, RobotWare 7): read state, restart the RAPID program,
read and write I/O signals.

RWS is the web server inside the controller. We only use what this package needs.
Resetting the program pointer requires mastership, which only one client can hold:
RobotStudio's "Write Access" and the FlexPendant compete for the same thing.
Writing a signal needs no mastership, but the signal's Access Level must be "All".
"""

from __future__ import annotations

import json
import logging
import math
import time

import requests
import urllib3

log = logging.getLogger(__name__)

_ACCEPT = {"Accept": "application/hal+json;v=2.0"}
_FORM = {**_ACCEPT, "Content-Type": "application/x-www-form-urlencoded;v=2.0"}


# Signals are read and written from the 30 Hz loop and its helper threads: a request
# that hangs must give up long before the 5 s used for everything else.
SIGNAL_TIMEOUT_S = 1.0


class RwsError(RuntimeError):
    pass


class RwsClient:
    def __init__(self, url: str, user: str = "Default User", password: str = "robotics"):
        # The controller uses a self-signed certificate.
        urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)
        self.url = url.rstrip("/")
        self.session = requests.Session()
        self.session.auth = (user, password)
        self.session.verify = False

    def _request(self, method: str, path: str, timeout: float = 5.0,
                 **kw) -> requests.Response:
        try:
            r = self.session.request(method, self.url + path, timeout=timeout, **kw)
        except requests.RequestException as err:
            raise RwsError(f"RWS not reachable at {self.url}: {err}") from err
        if r.status_code >= 400:
            msg = r.text
            try:
                msg = json.loads(r.text)["status"]["msg"]
            except (ValueError, KeyError, TypeError):
                pass
            hint = ""
            if "held by someone else" in msg:
                hint = (" Release write access in RobotStudio (Controller > Release Write Access)"
                        " or on the FlexPendant, then try again.")
            elif r.status_code == 403 and path.endswith("/set-value"):
                hint = (" The signal's Access Level probably only lets RAPID and the FlexPendant"
                        " write it. Set Access Level to All (Configuration > I/O System >"
                        " Signal) and restart the controller.")
            elif r.status_code == 403 and path == "/rw/panel/ctrl-state":
                hint = (" The controller only allows Motors On in automatic mode with RAPID"
                        " stopped.")
            elif r.status_code == 404 and "/iosystem/signals/" in path:
                hint = " No signal with that name: check the I/O configuration."
            raise RwsError(f"{method} {path} failed ({r.status_code}): {msg}.{hint}")
        return r

    def _state(self, path: str, key: str) -> str:
        data = self._request("GET", path, headers=_ACCEPT).json()
        return data["state"][0][key]

    def rapid_state(self) -> str:
        """'running' or 'stopped'."""
        return self._state("/rw/rapid/execution", "ctrlexecstate")

    def controller_state(self) -> str:
        """For example 'motoron', 'motoroff', 'guardstop', 'emergencystop'."""
        return self._state("/rw/panel/ctrl-state", "ctrlstate")

    def joint_positions_deg(self, mechunit: str = "ROB_1") -> list[float]:
        """Current joint angles in degrees (rax_1..rax_6)."""
        data = self._request("GET", f"/rw/motionsystem/mechunits/{mechunit}/jointtarget",
                             headers=_ACCEPT).json()
        state = data["state"][0]
        return [float(state[f"rax_{i}"]) for i in range(1, 7)]

    def robtarget(self, mechunit: str = "ROB_1",
                  tool: str = "tool0") -> tuple[list[float], list[float]]:
        """Current tool position (mm) and orientation (quaternion, q1 scalar) in the
        robot's base frame, as the controller computes it."""
        data = self._request("GET", f"/rw/motionsystem/mechunits/{mechunit}/robtarget",
                             headers=_ACCEPT,
                             params={"tool": tool, "wobj": "wobj0", "coordinate": "Base"}).json()
        state = data["state"][0]
        return ([float(state[k]) for k in ("x", "y", "z")],
                [float(state[k]) for k in ("q1", "q2", "q3", "q4")])

    def joint_limits_deg(self) -> list[tuple[float, float]]:
        """Joint limits (lower, upper) in degrees for robot 1, read from MOC / ARM."""
        return parse_arm_limits(self._request("GET", "/rw/cfg/MOC/ARM/instances",
                                              headers=_ACCEPT).json())

    def _signal_path(self, name: str) -> str:
        """URL path of a signal. A virtual signal answers at /signals/<name>; a signal on
        a device (for example EtherNetIP/ABB_Scalable_IO2/ZG_DO1) only at its full path,
        which is looked up once in the signal list and remembered."""
        cache = self.__dict__.setdefault("_signal_paths", {})
        if name in cache:
            return cache[name]
        if "/" in name:
            path = f"/rw/iosystem/signals/{name}"
        else:
            try:
                self._request("GET", f"/rw/iosystem/signals/{name}", headers=_ACCEPT)
                path = f"/rw/iosystem/signals/{name}"
            except RwsError as err:
                if "(404)" not in str(err):
                    raise
                path = self._find_signal(name)
        cache[name] = path
        return path

    def _find_signal(self, name: str) -> str:
        data = self._request("GET", "/rw/iosystem/signals", headers=_ACCEPT,
                             params={"limit": 1000}).json()
        for item in data.get("_embedded", {}).get("resources", []):
            if item.get("_title", "").split("/")[-1] == name:
                return "/rw/iosystem/signals/" + item["_title"]
        raise RwsError(f"No signal named {name!r} on the controller: check the I/O "
                       "configuration.")

    def get_signal(self, name: str) -> int:
        """Value of a digital signal, 0 or 1. name may be the bare signal name."""
        data = self._request("GET", self._signal_path(name), timeout=SIGNAL_TIMEOUT_S,
                             headers=_ACCEPT).json()
        return int(data["_embedded"]["resources"][0]["lvalue"])

    def set_signal(self, name: str, value: int) -> None:
        """Set a digital output (or a virtual input) to 0 or 1."""
        self._request("POST", self._signal_path(name) + "/set-value",
                      timeout=SIGNAL_TIMEOUT_S, headers=_FORM, data={"lvalue": str(int(value))})

    def stop_rapid(self) -> None:
        self._request("POST", "/rw/rapid/execution/stop", headers=_FORM,
                      data={"stopmode": "stop", "usetsp": "normal"})

    def motors_on(self) -> None:
        """Switch the motors on. Allowed in automatic mode, with RAPID stopped."""
        self._request("POST", "/rw/panel/ctrl-state", headers=_FORM,
                      data={"ctrl-state": "motoron"})

    def restart_rapid(self) -> None:
        """Stop RAPID, move the program pointer to main and start again."""
        log.info("Restarting RAPID from main via RWS")
        self.stop_rapid()
        time.sleep(0.3)
        self._request("POST", "/rw/mastership/edit/request", headers=_FORM)
        try:
            self._request("POST", "/rw/rapid/execution/resetpp", headers=_FORM)
        finally:
            self._request("POST", "/rw/mastership/edit/release", headers=_FORM)
        self._request("POST", "/rw/rapid/execution/start", headers=_FORM, data={
            "regain": "continue", "execmode": "continue", "cycle": "forever",
            "condition": "none", "stopatbp": "disabled", "alltaskbytsp": "false",
        })


def parse_arm_limits(arm_config: dict, robot: str = "rob1") -> list[tuple[float, float]]:
    """Pick lower/upper_joint_bound (radians) for rob1_1..rob1_6 and return degrees."""
    limits = {}
    for res in arm_config["_embedded"]["resources"]:
        name = res["_title"]
        if not name.startswith(robot + "_"):
            continue
        attrib = {a["_title"]: a["value"] for a in res["attrib"]}
        lower = math.degrees(float(attrib["lower_joint_bound"]))
        upper = math.degrees(float(attrib["upper_joint_bound"]))
        limits[int(name.split("_")[1])] = (lower, upper)
    if sorted(limits) != list(range(1, 7)):
        raise RwsError(f"Expected joint limits for {robot}_1..6, got {sorted(limits)}")
    return [limits[i] for i in range(1, 7)]
