"""Phase 1 test: hold the robot still over EGM and measure packet timing.

Run the RAPID program with EGMRunJoint first, then:
    python examples/measure_jitter.py --seconds 600
"""

import argparse
import time

from lerobot_robot_abb.egm import EgmClient

parser = argparse.ArgumentParser()
parser.add_argument("--port", type=int, default=6510)
parser.add_argument("--seconds", type=float, default=60)
parser.add_argument("--wait", type=float, default=60, help="seconds to wait for the first EGM packet")
args = parser.parse_args()

client = EgmClient(args.port)
client.start()
print(f"Listening on UDP {args.port}, start the RAPID program now...")
start_pose = client.wait_for_feedback(args.wait)
print("Connected, holding at", [round(v, 2) for v in start_pose])

end = time.monotonic() + args.seconds
try:
    while time.monotonic() < end:
        client.set_target(start_pose)  # keep the watchdog happy
        time.sleep(0.05)
finally:
    client.stop()

print(client.jitter_stats())
