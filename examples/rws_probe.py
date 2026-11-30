"""Experiment: can Python talk to the controller over RWS 2.0 (OmniCore, RobotWare 7)?

Step 1, read only (safe):
    python examples/rws_probe.py
Step 2, restart the RAPID program from main:
    python examples/rws_probe.py --restart
Joint limits from the controller's motion configuration:
    python examples/rws_probe.py --limits
Current joint positions:
    python examples/rws_probe.py --joints
Read, write and cross-check digital signals:
    python examples/rws_probe.py --signal doGripperClose --set 1 --also diGripperClosed

Prints every request and the controller's answer, so failures can be diagnosed.
"""

import argparse
import time

import requests
import urllib3

urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)  # self-signed cert

ACCEPT = {"Accept": "application/hal+json;v=2.0"}
FORM = {**ACCEPT, "Content-Type": "application/x-www-form-urlencoded;v=2.0"}

parser = argparse.ArgumentParser()
parser.add_argument("--url", default=None, help="e.g. https://127.0.0.1 or https://192.168.125.1")
parser.add_argument("--user", default="Default User")
parser.add_argument("--password", default="robotics")
parser.add_argument("--restart", action="store_true", help="stop, reset PP to main, start")
parser.add_argument("--limits", action="store_true", help="dump joint limits from MOC/ARM")
parser.add_argument("--joints", action="store_true", help="read current joint positions")
parser.add_argument("--signal", default=None, help="find a signal by name and read it")
parser.add_argument("--set", type=int, default=None, help="with --signal: write 0 or 1")
parser.add_argument("--also", default=None, help="with --signal: also read this signal after")
args = parser.parse_args()

s = requests.Session()
s.auth = (args.user, args.password)
s.verify = False


def call(method, path, **kw):
    r = s.request(method, base + path, timeout=5, **kw)
    print(f"{method:4s} {path:45s} -> {r.status_code}")
    if r.status_code >= 400:
        print("     ", r.text[:300].replace("\n", " "))
    return r


# Find where RWS answers. A virtual controller usually listens on localhost.
candidates = [args.url] if args.url else [
    "https://127.0.0.1", "https://127.0.0.1:80", "http://127.0.0.1:80", "https://localhost",
]
base = None
for url in candidates:
    try:
        r = s.get(url + "/rw/system", headers=ACCEPT, timeout=3)
        print(f"GET  {url}/rw/system -> {r.status_code}")
        if r.status_code == 200:
            base = url
            break
    except requests.RequestException as err:
        print(f"GET  {url}/rw/system -> {type(err).__name__}")
if base is None:
    raise SystemExit("No RWS answer. Try --url with the controller's address.")

print(f"\nRWS answers at {base}\n")
call("GET", "/rw/system", headers=ACCEPT)
r = call("GET", "/rw/rapid/execution", headers=ACCEPT)
print("      execution:", r.text[:300].replace("\n", " "))
r = call("GET", "/rw/panel/ctrl-state", headers=ACCEPT)
print("      ctrl state:", r.text[:200].replace("\n", " "))

if args.restart:
    print("\nRestarting RAPID from main...")
    call("POST", "/rw/rapid/execution/stop", headers=FORM,
         data={"stopmode": "stop", "usetsp": "normal"})
    time.sleep(0.5)
    call("POST", "/rw/mastership/edit/request", headers=FORM)
    call("POST", "/rw/rapid/execution/resetpp", headers=FORM)
    call("POST", "/rw/mastership/edit/release", headers=FORM)
    call("POST", "/rw/rapid/execution/start", headers=FORM, data={
        "regain": "continue", "execmode": "continue", "cycle": "forever",
        "condition": "none", "stopatbp": "disabled", "alltaskbytsp": "false",
    })
    time.sleep(0.5)
    r = call("GET", "/rw/rapid/execution", headers=ACCEPT)
    print("      execution:", r.text[:300].replace("\n", " "))

if args.limits:
    print("\nJoint limits in the motion configuration (MOC / ARM):")
    r = call("GET", "/rw/cfg/MOC/ARM/instances", headers=ACCEPT)
    with open("arm_config.json", "w", encoding="utf-8") as f:
        f.write(r.text)
    print("      raw answer saved to arm_config.json")
    print("     ", r.text[:1500].replace("\n", " "))

if args.joints:
    print("\nCurrent joint positions of ROB_1:")
    r = call("GET", "/rw/motionsystem/mechunits/ROB_1/jointtarget", headers=ACCEPT)
    print("     ", r.text[:800].replace("\n", " "))


def find_signal(name):
    """Search the signal list for a name; return its path, e.g. /rw/iosystem/signals/x/y/z."""
    r = call("GET", "/rw/iosystem/signals?limit=1000", headers=ACCEPT)
    for item in r.json().get("_embedded", {}).get("resources", []):
        if item.get("_title", "").split("/")[-1] == name:
            print("      found:", {k: item.get(k) for k in ("_title", "type", "lvalue", "lstate")})
            href = item["_links"]["self"]["href"]
            return href if href.startswith("/") else "/rw/iosystem/" + href
    print("      not found among", len(r.json().get("_embedded", {}).get("resources", [])),
          "signals")
    return None


if args.signal:
    print(f"\nSignal {args.signal}:")
    path = find_signal(args.signal)
    if path:
        r = call("GET", path, headers=ACCEPT)
        print("     ", r.text[:400].replace("\n", " "))
        if args.set is not None:
            call("POST", path + "/set-value", headers=FORM, data={"lvalue": str(args.set)})
            time.sleep(0.2)
            r = call("GET", path, headers=ACCEPT)
            print("      after set:", r.text[:300].replace("\n", " "))
        if args.also:
            other = find_signal(args.also)
            if other:
                r = call("GET", other, headers=ACCEPT)
                print(f"      {args.also}:", r.text[:300].replace("\n", " "))
