"""Drive the robot to a fixed home pose, then stop. Run it before recording.

    python examples/go_home.py 8.3 11.2 38.1 2.7 46.3 35.4
    python examples/go_home.py 8.3 11.2 38.1 2.7 46.3 35.4 --speed 15

Give the same pose to lerobot-record, so that H drives there between episodes:

    --teleop.home_deg="[8.3, 11.2, 38.1, 2.7, 46.3, 35.4]"

All joints move together and arrive at the same time. The robot class applies its usual
safety layers (joint limits, step and acceleration limits). Ctrl+C stops at once: the
robot then holds where it is.
"""

import argparse
import logging
import time

from lerobot_robot_abb import GoFa, GoFaConfig

parser = argparse.ArgumentParser()
parser.add_argument("home", type=float, nargs=6, help="j1 ... j6 in degrees")
parser.add_argument("--rws", default="https://127.0.0.1:80")
parser.add_argument("--speed", type=float, default=20.0,
                    help="deg/s for the joint that has the farthest to go")
parser.add_argument("--motors-on", action="store_true", help="switch the motors on via RWS")
args = parser.parse_args()
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)

robot = GoFa(GoFaConfig(rws_url=args.rws, motors_on=args.motors_on))
robot.connect()
fps = 30
names = [f"j{i}.pos" for i in range(1, 7)]
try:
    obs = robot.get_observation()
    target = [obs[n] for n in names]
    print("From", [round(v, 1) for v in target])
    print("To  ", [round(v, 1) for v in args.home])
    deadline = time.perf_counter() + 120
    while time.perf_counter() < deadline:
        # Move the target toward home, all joints arriving together.
        diffs = [h - t for h, t in zip(args.home, target)]
        largest = max(abs(d) for d in diffs)
        step = args.speed / fps
        if largest <= step:
            target = list(args.home)
        else:
            target = [t + d * step / largest for t, d in zip(target, diffs)]
        robot.send_action(dict(zip(names, target)))
        obs = robot.get_observation()
        actual = [obs[n] for n in names]
        if target == list(args.home) and max(abs(a - h) for a, h in zip(actual, args.home)) < 0.1:
            break
        time.sleep(1 / fps)
    else:
        raise SystemExit(f"Did not reach home within 120 s, stopped at {actual}")
    print("Home:", [round(v, 2) for v in actual])
finally:
    robot.disconnect()
