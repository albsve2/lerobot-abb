"""Drive GoFa with a Meta Quest controller through LeRobot's robot and teleoperator classes.

The same loop lerobot-record runs, without recording, to try the controls first:
    python examples/teleop_vr.py --no-robot                  # headset only, no controller
    python examples/teleop_vr.py --rws https://127.0.0.1:80  # RobotStudio
    python examples/teleop_vr.py --rws https://192.168.125.1 --zimmer --tool 0,0,200 \\
        --workspace-min=-490,250,0 --workspace-max=120,1150,350 --speed 80 \\
        --realsense 233622077350 --wrist 263522072377

Then put on the headset, open https://<this PC's IP>:4443 in the Quest browser, accept
the certificate warning and start the session. The PC prints its address at start.

    Trigger (index finger)   hold to move the tool with the hand, release to stop
    Grip (middle finger)     open / close the gripper
    Left thumbstick          turn the gripper about its axis (joint 6); in joint mode,
                             turn the chosen joint
    X / Y                    switch linear / joint mode; pick the next joint
    Right thumbstick         move forward / back, left / right    click: scale 1, 0.5, 0.25
    B / A (hold)             move up / down
    Left thumbstick click    home
    Left grip                episode succeeded (HIL-SERL)
    Left trigger             help page in the headset
    Ctrl+C                   stop

--no-robot needs neither a controller nor RWS: it starts from the lab's start pose and
only prints where the tool would go, to check the network and the directions first.

Needs: pip install "lerobot-robot-abb[vr]". The PC and the headset must reach each other
(the same network, and port 4443 open in the firewall).
"""

import argparse
import logging
import math
import time

from lerobot.cameras.realsense import RealSenseCameraConfig

from lerobot_robot_abb import GoFa, GoFaConfig
from lerobot_teleoperator_gofa_vr import GoFaVR, GoFaVRConfig

START = [119.6, 1.2, 68.0, 0.0, 20.8, 123.1]  # the lab's start pose, for --no-robot

parser = argparse.ArgumentParser()
parser.add_argument("--rws", default="https://127.0.0.1:80")
parser.add_argument("--no-robot", action="store_true",
                    help="no controller: print where the tool would go")
parser.add_argument("--fps", type=float, default=30.0)
parser.add_argument("--port", type=int, default=4443, help="port of the page for the headset")
parser.add_argument("--gripper", help="close output, e.g. doGripperClose")
parser.add_argument("--gripper-feedback",
                    help="closed input, e.g. diGripperClosed; !name: closed at 0")
parser.add_argument("--gripper-open", help="open output held opposite, e.g. ZG_DO0")
parser.add_argument("--gripper-init", help="outputs set on connect, e.g. ZG_DO3=1,ZG_DO6=1")
parser.add_argument("--zimmer", action="store_true",
                    help="Zimmer MATCH preset: ZG_DO1 close, ZG_DO0 open, !ZG_DI0, recipe 2")
parser.add_argument("--realsense", help="serial number, shown by: lerobot-find-cameras realsense")
parser.add_argument("--wrist", help="serial number of a second RealSense on the flange")
parser.add_argument("--tool", default="0,0,0", help="steered point in tool0, mm: x,y,z")
parser.add_argument("--speed", type=float, default=150.0, help="highest tool speed, mm/s")
parser.add_argument("--rot-speed", type=float, default=45.0, help="highest tool turn, deg/s")
parser.add_argument("--move-button", choices=["trigger", "grip"], default="trigger",
                    help="button held to move; the other one opens and closes the gripper")
parser.add_argument("--turn-speed", type=float, default=45.0,
                    help="left thumbstick: highest turn of the gripper, deg/s")
parser.add_argument("--jog-speed", type=float, default=80.0,
                    help="thumbsticks: highest tool speed, mm/s")
parser.add_argument("--joint-speed", type=float, default=20.0,
                    help="joint mode: highest joint speed with the left thumbstick, deg/s")
parser.add_argument("--position-only", action="store_true",
                    help="keep the tool's orientation, follow only the hand's position")
parser.add_argument("--view-yaw", type=float, default=0.0,
                    help="turn the hand's directions about z, deg: 180 makes forward -x")
parser.add_argument("--workspace-min", help="workspace box, base frame, mm: x,y,z")
parser.add_argument("--workspace-max", help="workspace box, base frame, mm: x,y,z")
parser.add_argument("--home", help="joint angles for A, deg: j1,...,j6 (default: start pose)")
args = parser.parse_args()
if args.zimmer:
    args.gripper = args.gripper or "ZG_DO1"
    args.gripper_open = args.gripper_open or "ZG_DO0"
    args.gripper_feedback = args.gripper_feedback or "!ZG_DI0"
    args.gripper_init = args.gripper_init or "ZG_DO3=1,ZG_DO5=0,ZG_DO6=1,ZG_DO7=0"
logging.basicConfig(level=logging.INFO, format="%(message)s", force=True)


def floats(text):
    return [float(v) for v in text.split(",")] if text else None


tool = floats(args.tool)
box = {"workspace_min_mm": floats(args.workspace_min),
       "workspace_max_mm": floats(args.workspace_max)}
teleop = GoFaVR(GoFaVRConfig(
    rws_url=args.rws, port=args.port, gripper_signal=args.gripper, tool_mm=tool,
    max_speed_mm_s=args.speed, max_rot_deg_s=args.rot_speed,
    follow_rotation=not args.position_only, home_deg=floats(args.home),
    view_yaw_deg=args.view_yaw, move_button=args.move_button,
    stick_turn_deg_s=args.turn_speed, joint_speed_deg_s=args.joint_speed,
    jog_speed_mm_s=args.jog_speed, **box))

robot = None
if args.no_robot:
    class StandIn:
        """Answers what the teleoperator asks RWS, from the start pose."""

        def joint_limits_deg(self):
            return [(-180.0, 180.0), (-180.0, 180.0), (-225.0, 85.0),
                    (-180.0, 180.0), (-180.0, 180.0), (-270.0, 270.0)]

        def joint_positions_deg(self):
            return list(START)

        def get_signal(self, name):
            return 0

    teleop._rws = StandIn()
    teleop.limits = teleop._rws.joint_limits_deg()
    teleop._start_server()
else:
    cameras = {}
    if args.realsense:
        cameras["front"] = RealSenseCameraConfig(args.realsense, fps=30, width=640, height=480)
    if args.wrist:
        cameras["wrist"] = RealSenseCameraConfig(args.wrist, fps=30, width=640, height=480)
    robot = GoFa(GoFaConfig(rws_url=args.rws, connect_timeout_s=60, cameras=cameras,
                            gripper_close_signal=args.gripper,
                            gripper_open_signal=args.gripper_open,
                            gripper_init_signals=args.gripper_init,
                            gripper_closed_signal=args.gripper_feedback, tool_mm=tool, **box))
    robot.connect()
    teleop.connect()
print(f"Ready. Open https://<this PC's IP>:{args.port} in the Quest browser, "
      f"then hold the {args.move_button} to move.")

dt = 1.0 / args.fps
next_print = time.perf_counter()
loops, loop_start = 0, time.perf_counter()
try:
    while True:
        t0 = time.perf_counter()
        action = teleop.get_action()
        if robot is not None:
            robot.get_observation()
            robot.send_action(action)
        loops += 1
        if time.perf_counter() >= next_print:
            # Short enough not to wrap: a wrapped line breaks the \r overwrite.
            pos = teleop.tool_position_mm()
            age = teleop.message_age()
            line = "xyz " + " ".join(f"{v:5.0f}" for v in pos) + " mm | "
            if teleop.homing:
                state = "home"
            elif teleop.moving:
                state = "MOVE"
            else:
                state = "hold"
            line += f"{teleop.mode_text()} {state} | "
            line += "no data " if math.isinf(age) else f"{age * 1000:4.0f} ms "
            if "gripper.pos" in action:
                line += "| grip " + ("closed" if action["gripper.pos"] else "open  ")
            why = teleop.clutch.reason or teleop.refused
            if why and not math.isinf(age):
                line += f" | {why}"
            hz = loops / (time.perf_counter() - loop_start)
            print(f"{line[:110]:110} {hz:3.0f} Hz", end="\r")
            next_print += 0.2
        # Sleep what is left of the period, like lerobot-record does.
        time.sleep(max(0.0, dt - (time.perf_counter() - t0)))
except KeyboardInterrupt:
    print()
finally:
    teleop.disconnect()
    if robot is not None:
        robot.disconnect()
