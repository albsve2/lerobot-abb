"""Drive GoFa from the keyboard through LeRobot's robot and teleoperator classes.

The same loop lerobot-record runs, without recording, to try the controls first:
    python examples/teleop_keyboard.py --rws https://127.0.0.1:80
    python examples/teleop_keyboard.py --gripper doGripperClose --gripper-feedback diGripperClosed
    python examples/teleop_keyboard.py --realsense 233622077350 --display

--display opens LeRobot's viewer (Rerun), the same as lerobot-record --display_data=true.
It needs: pip install "lerobot[viz]"

    1 ... 6     select joint
    Up / Down   move the selected joint
    Shift       slow          Space    open / close gripper
    Ctrl+C      stop

Keys are read globally, so do not type in other windows while this runs.
"""

import argparse
import logging
import time

from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.utils.visualization_utils import (
    init_visualization,
    log_visualization_data,
    shutdown_visualization,
)

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_teleoperator_gofa_keyboard import GoFaKeyboard, GoFaKeyboardConfig

parser = argparse.ArgumentParser()
parser.add_argument("--rws", default="https://127.0.0.1:80")
parser.add_argument("--fps", type=float, default=30.0)
parser.add_argument("--gripper", help="close output, e.g. doGripperClose")
parser.add_argument("--gripper-feedback", help="closed input, e.g. diGripperClosed")
parser.add_argument("--realsense", help="serial number, shown by: lerobot-find-cameras realsense")
parser.add_argument("--display", action="store_true", help="show cameras and joints in Rerun")
args = parser.parse_args()
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)

cameras = {}
if args.realsense:
    cameras["front"] = RealSenseCameraConfig(args.realsense, fps=30, width=640, height=480)
robot = GoFa(GoFaConfig(rws_url=args.rws, connect_timeout_s=60, cameras=cameras,
                        gripper_close_signal=args.gripper,
                        gripper_closed_signal=args.gripper_feedback))
teleop = GoFaKeyboard(GoFaKeyboardConfig(rws_url=args.rws, gripper_signal=args.gripper))
if args.display:
    init_visualization("rerun", session_name="teleop_keyboard")
robot.connect()
teleop.connect()
print("Ready. 1-6 selects a joint, Up/Down moves it, Shift is slow, Space toggles the gripper.")

dt = 1.0 / args.fps
next_print = time.perf_counter()
loops, loop_start = 0, time.perf_counter()
try:
    while True:
        t0 = time.perf_counter()
        obs = robot.get_observation()
        sent = robot.send_action(teleop.get_action())
        if args.display:
            log_visualization_data("rerun", observation=obs, action=sent)
        loops += 1
        if time.perf_counter() >= next_print:
            line = "  ".join(f"j{i} {obs[f'j{i}.pos']:7.2f}" for i in range(1, 7))
            if "gripper.pos" in obs:
                line += f"  grip {obs['gripper.pos']:.0f}"
            hz = loops / (time.perf_counter() - loop_start)
            print(f"{line}  {hz:4.1f} Hz", end="\r")
            next_print += 0.2
        # Sleep what is left of the period, like lerobot-record does.
        time.sleep(max(0.0, dt - (time.perf_counter() - t0)))
except KeyboardInterrupt:
    print()
finally:
    if args.display:
        shutdown_visualization("rerun")
    teleop.disconnect()
    robot.disconnect()
