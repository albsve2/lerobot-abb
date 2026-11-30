"""Move one joint slowly back and forth through the GoFa class, the same path LeRobot uses.

Start RAPID (rapid/LeRobotEGM.mod) and this script in any order:
    python examples/wiggle_joint.py --joint 6 --amplitude 10 --seconds 30

Watchdog test: --pause-at 10 stops sending targets for 3 s at t = 10 s.
The robot should stop and hold, then continue when targets come back.
"""

import argparse
import logging
import math
import time

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_robot_abb.gofa import EgmNotRunningError

parser = argparse.ArgumentParser()
parser.add_argument("--port", type=int, default=6510)
parser.add_argument("--joint", type=int, default=6, choices=range(1, 7))
parser.add_argument("--amplitude", type=float, default=10.0, help="degrees")
parser.add_argument("--period", type=float, default=8.0, help="seconds per back-and-forth")
parser.add_argument("--seconds", type=float, default=30.0)
parser.add_argument("--fps", type=float, default=30.0, help="same rate as LeRobot's loop")
parser.add_argument("--rws", default=None,
                    help="RWS url, e.g. https://127.0.0.1:80, lets connect() restart RAPID")
parser.add_argument("--pause-at", type=float, default=None, help="pause sending at this time")
args = parser.parse_args()
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)

peak_speed = args.amplitude * 2 * math.pi / args.period
print(f"Joint {args.joint}: +-{args.amplitude} deg, peak speed {peak_speed:.1f} deg/s")
if peak_speed > 20:
    raise SystemExit("Peak speed is above MaxSpeedDeviation (20 deg/s) in the RAPID module. "
                     "Use a smaller amplitude or a longer period.")

robot = GoFa(GoFaConfig(egm_port=args.port, connect_timeout_s=60, rws_url=args.rws))
print(f"Listening on UDP {args.port}, start the RAPID program if it is not running...")
robot.connect()  # returns when EGM reports MCI_RUNNING

key = f"j{args.joint}.pos"
start = robot.get_observation()
center = start[key]
print(f"Connected. {key} starts at {center:.2f} deg")

dt = 1.0 / args.fps
t0 = time.perf_counter()
next_print = 0.0
paused = False
paused_total = 0.0  # time spent paused, so the motion resumes where it stopped instead of jumping
try:
    while (t := time.perf_counter() - t0) < args.seconds:
        if args.pause_at is not None and args.pause_at <= t < args.pause_at + 3:
            if not paused:
                print(f"t={t:5.1f}s  pausing targets for 3 s, watchdog should hold the robot")
                paused = True
            time.sleep(dt)
            paused_total += dt
            continue
        paused = False
        phase = t - paused_total

        obs = robot.get_observation()
        action = {k: v for k, v in start.items() if k.endswith(".pos")}  # other joints stay put
        action[key] = center + args.amplitude * math.sin(2 * math.pi * phase / args.period)
        sent = robot.send_action(action)

        if t >= next_print:
            print(f"t={t:5.1f}s  target {sent[key]:7.2f}  actual {obs[key]:7.2f}  "
                  f"lag {sent[key] - obs[key]:6.2f} deg")
            next_print = math.floor(t) + 1.0
        time.sleep(dt)
finally:
    # Go back to the start position slowly before letting go.
    try:
        for _ in range(int(2 * args.fps)):
            obs = robot.get_observation()
            action = {k: v for k, v in start.items() if k.endswith(".pos")}
            action[key] = obs[key] + 0.3 * (center - obs[key])
            robot.send_action(action)
            time.sleep(dt)
    except EgmNotRunningError as err:
        print(f"EGM stopped, robot is holding where it is: {err}")
    robot.disconnect()
    print("Done.")
