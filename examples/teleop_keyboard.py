"""Drive GoFa from the keyboard through LeRobot's robot and teleoperator classes.

The same loop lerobot-record runs, without recording, to try the controls first:
    python examples/teleop_keyboard.py --rws https://127.0.0.1:80

    joint   1  2  3  4  5  6
    plus    Q  W  E  R  T  Y
    minus   A  S  D  F  G  H
    Shift   slow        Ctrl+C   stop

Keys are read globally, so do not type in other windows while this runs.
"""

import argparse
import logging
import time

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig

parser = argparse.ArgumentParser()
parser.add_argument("--rws", default="https://127.0.0.1:80")
parser.add_argument("--fps", type=float, default=30.0)
args = parser.parse_args()
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)

robot = GoFa(GoFaConfig(rws_url=args.rws, connect_timeout_s=60))
teleop = GoFaKeyboard(GoFaKeyboardConfig(rws_url=args.rws))
robot.connect()
teleop.connect()
print("Ready. Q/A W/S E/D R/F T/G Y/H move joints 1-6, Shift is slow, Ctrl+C stops.")

dt = 1.0 / args.fps
next_print = time.perf_counter()
try:
    while True:
        obs = robot.get_observation()
        robot.send_action(teleop.get_action())
        if time.perf_counter() >= next_print:
            print("  ".join(f"j{i} {obs[f'j{i}.pos']:7.2f}" for i in range(1, 7)), end="\r")
            next_print += 0.2
        time.sleep(dt)
except KeyboardInterrupt:
    print()
finally:
    teleop.disconnect()
    robot.disconnect()
