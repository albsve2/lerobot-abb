"""Diagnose EGM: print what the controller reports while asking joint 6 to move +5 degrees.

Run while RAPID sits on EGMRunJoint (rapid/LeRobotEGM.mod):
    python examples/egm_status.py --seconds 10

Columns:
  motors  MOTORS_ON / MOTORS_OFF
  mci     EGM state: MCI_RUNNING means EGM is using our targets, MCI_STOPPED or MCI_ERROR means not
  rapid   RAPID execution state
  conv    convergence condition met
  fb j6   measured position of joint 6 (feedBack)
  pl j6   planned position of joint 6 (what the controller is heading for)
  util    utilizationRate, if the controller sends it
  force   measuredForce (fx fy fz tx ty tz), if the controller sends it
"""

import argparse
import socket
import time

from lerobot_robot_abb.egm import egm_pb2

parser = argparse.ArgumentParser()
parser.add_argument("--port", type=int, default=6510)
parser.add_argument("--seconds", type=float, default=10)
parser.add_argument("--offset", type=float, default=5.0, help="degrees added to joint 6")
args = parser.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("", args.port))
sock.settimeout(5.0)

msg = egm_pb2.EgmRobot()
Motor = egm_pb2.EgmMotorState.MotorStateType
Mci = egm_pb2.EgmMCIState.MCIStateType
Rapid = egm_pb2.EgmRapidCtrlExecState.RapidCtrlExecStateType

start = None
seq = 0
end = time.perf_counter() + args.seconds
next_print = 0.0
print("waiting for EGM packets...")
while time.perf_counter() < end:
    try:
        data, addr = sock.recvfrom(2048)
    except TimeoutError:
        print("no packets for 5 s, EGM has stopped sending")
        break
    msg.ParseFromString(data)
    fb = list(msg.feedBack.joints.joints)[:6]
    if start is None:
        start = fb
        print(f"from {addr}, start {[round(v, 2) for v in start]}")

    target = list(start)
    target[5] += args.offset

    seq += 1
    out = egm_pb2.EgmSensor()
    out.header.seqno = seq
    out.header.tm = int(time.perf_counter() * 1000) & 0xFFFFFFFF
    out.header.mtype = egm_pb2.EgmHeader.MSGTYPE_CORRECTION
    out.planned.joints.joints.extend(target)
    sock.sendto(out.SerializeToString(), addr)

    now = time.perf_counter()
    if now >= next_print:
        planned = list(msg.planned.joints.joints)[:6]
        print(
            f"motors {Motor.Name(msg.motorState.state):10s} "
            f"mci {Mci.Name(msg.mciState.state):12s} "
            f"rapid {Rapid.Name(msg.rapidExecState.state):14s} "
            f"conv {msg.mciConvergenceMet!s:5s} "
            f"fb j6 {fb[5]:7.2f}  pl j6 {planned[5] if planned else float('nan'):7.2f}  "
            f"target j6 {target[5]:7.2f}"
            + (f"  util {msg.utilizationRate:5.1f}" if msg.HasField("utilizationRate") else "")
            + ("  force " + " ".join(f"{v:7.2f}" for v in msg.measuredForce.force)
               if msg.HasField("measuredForce") and msg.measuredForce.force else "")
        )
        next_print = now + 1.0
