"""Drive GoFa from the keyboard through LeRobot's robot and teleoperator classes.

The same loop lerobot-record runs, without recording, to try the controls first:
    python examples/teleop_keyboard.py --rws https://127.0.0.1:80
    python examples/teleop_keyboard.py --gripper doGripperClose --gripper-feedback diGripperClosed
    python examples/teleop_keyboard.py --realsense 233622077350 --display
    python examples/teleop_keyboard.py --realsense 233622077350 --wrist 263522072377 --display
    python examples/teleop_keyboard.py --screen 100,200,800,600 --display
    python examples/teleop_keyboard.py --tool 0,0,120      # steer a 120 mm pointer's tip
    python examples/teleop_keyboard.py --mode joint        # start in joint mode
    python examples/teleop_keyboard.py --home 10,15,40,0,45,35   # pose for H
    python examples/teleop_keyboard.py --tool 0,0,200 --workspace-min=-2000,-2000,120

--screen records part of the screen, such as RobotStudio's 3D view. Find the numbers
with: python -m lerobot_camera_screen.pick

--display opens LeRobot's viewer (Rerun), the same as lerobot-record --display_data=true.
It needs: pip install "lerobot[viz]"

    W / S       tool forward / back     A / D   left / right     Up / Down   up / down
    1 ... 6     joint mode, select joint (Up / Down moves it)     C   Cartesian mode again
    Shift       slow          Space    open / close gripper     H   home
    Ctrl+C      stop

Keys are read globally, so do not type in other windows while this runs.
"""

import argparse
import logging
import time

from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot_camera_screen import ScreenCameraConfig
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
parser.add_argument("--gripper-feedback",
                    help="closed input, e.g. diGripperClosed; !name: closed at 0")
parser.add_argument("--gripper-open", help="open output held opposite, e.g. ZG_DO0")
parser.add_argument("--gripper-init", help="outputs set on connect, e.g. ZG_DO3=1,ZG_DO6=1")
parser.add_argument("--zimmer", action="store_true",
                    help="Zimmer MATCH preset: ZG_DO1 close, ZG_DO0 open, !ZG_DI0, recipe 2")
parser.add_argument("--realsense", help="serial number, shown by: lerobot-find-cameras realsense")
parser.add_argument("--wrist", help="serial number of a second RealSense on the flange")
parser.add_argument("--screen", help="screen region left,top,width,height")
parser.add_argument("--display", action="store_true", help="show cameras and joints in Rerun")
parser.add_argument("--mode", choices=["cartesian", "joint"], default="cartesian")
parser.add_argument("--tool", default="0,0,0", help="steered point in tool0, mm: x,y,z")
parser.add_argument("--speed", type=float, default=200.0, help="tool speed, mm/s")
parser.add_argument("--view-yaw", type=float, default=0.0,
                    help="turn W/S and A/D about z, deg: 180 makes W -x and A -y")
parser.add_argument("--workspace-min", help="workspace box, base frame, mm: x,y,z")
parser.add_argument("--workspace-max", help="workspace box, base frame, mm: x,y,z")
parser.add_argument("--home", help="joint angles for H, deg: j1,...,j6 (default: start pose)")
args = parser.parse_args()
if args.zimmer:
    args.gripper = args.gripper or "ZG_DO1"
    args.gripper_open = args.gripper_open or "ZG_DO0"
    args.gripper_feedback = args.gripper_feedback or "!ZG_DI0"
    args.gripper_init = args.gripper_init or "ZG_DO3=1,ZG_DO5=0,ZG_DO6=1,ZG_DO7=0"
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)

cameras = {}
if args.realsense:
    cameras["front"] = RealSenseCameraConfig(args.realsense, fps=30, width=640, height=480)
if args.wrist:
    cameras["wrist"] = RealSenseCameraConfig(args.wrist, fps=30, width=640, height=480)
if args.screen:
    region = [int(v) for v in args.screen.split(",")]
    cameras["front"] = ScreenCameraConfig(region=region, fps=30, width=640, height=480)
def floats(text):
    return [float(v) for v in text.split(",")] if text else None


tool = floats(args.tool)
box = {"workspace_min_mm": floats(args.workspace_min),
       "workspace_max_mm": floats(args.workspace_max)}
robot = GoFa(GoFaConfig(rws_url=args.rws, connect_timeout_s=60, cameras=cameras,
                        gripper_close_signal=args.gripper,
                        gripper_open_signal=args.gripper_open,
                        gripper_init_signals=args.gripper_init,
                        gripper_closed_signal=args.gripper_feedback, tool_mm=tool, **box))
teleop = GoFaKeyboard(GoFaKeyboardConfig(
    rws_url=args.rws, gripper_signal=args.gripper, mode=args.mode, tool_mm=tool,
    linear_speed_mm_s=args.speed, home_deg=floats(args.home), view_yaw_deg=args.view_yaw,
    **box))
if args.display:
    init_visualization("rerun", session_name="teleop_keyboard")
robot.connect()
teleop.connect()
print("Ready. W/S, A/D and Up/Down move the tool. 1-6 jogs a joint, C goes back.")

dt = 1.0 / args.fps
next_print = time.perf_counter()
loops, loop_start = 0, time.perf_counter()
try:
    while True:
        t0 = time.perf_counter()
        obs = robot.get_observation()
        sent = robot.send_action(teleop.get_action())
        if args.display:
            # JPEG, like lerobot-record --display_compressed_images: raw frames slow the loop.
            log_visualization_data("rerun", observation=obs, action=sent, compress_images=True)
        loops += 1
        if time.perf_counter() >= next_print:
            # Short enough not to wrap: a wrapped line breaks the \r overwrite.
            # Tool position first: it is what you read off while jogging.
            tool = teleop.tool_position_mm()
            line = ""
            if tool is not None:
                line += "xyz " + " ".join(f"{v:5.0f}" for v in tool) + " mm | "
            line += "cart" if teleop.mode == "cartesian" else f"j{teleop.selected + 1}  "
            if "gripper.pos" in obs:
                line += f" grip {obs['gripper.pos']:.0f}"
            line += " | " + " ".join(f"{obs[f'j{i}.pos']:6.1f}" for i in range(1, 7))
            hz = loops / (time.perf_counter() - loop_start)
            print(f"{line} {hz:4.0f} Hz", end="\r")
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
