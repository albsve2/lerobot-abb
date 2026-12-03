"""Compare this package's kinematics with the controller's own, at the current pose.

    python examples/check_kinematics.py
    python examples/check_kinematics.py --rws https://192.168.125.1

Reads the joint angles and tool0's position over RWS, computes tool0 from the joints
with lerobot_robot_abb.kinematics, and prints both. The difference should be well
under a millimetre and a tenth of a degree. Move the robot to a few different poses
and run it again: one pose can agree by chance, several cannot.
"""

import argparse

import numpy as np

from lerobot_robot_abb.kinematics import fk, quaternion_to_matrix
from lerobot_robot_abb.rws import RwsClient

parser = argparse.ArgumentParser()
parser.add_argument("--rws", default="https://127.0.0.1:80")
args = parser.parse_args()

rws = RwsClient(args.rws)
q = rws.joint_positions_deg()
xyz_mm, quat = rws.robtarget()

p, R = fk(q)
R_ctrl = quaternion_to_matrix(quat)
pos_diff = np.linalg.norm(p * 1000 - np.array(xyz_mm))
cos = np.clip((np.trace(R.T @ R_ctrl) - 1) / 2, -1.0, 1.0)
rot_diff = np.degrees(np.arccos(cos))

np.set_printoptions(precision=2, suppress=True)
print("joints (deg)        ", np.array(q))
print("controller tool0 mm ", np.array(xyz_mm))
print("computed   tool0 mm ", p * 1000)
print(f"difference          {pos_diff:.2f} mm, {rot_diff:.3f} deg")
if pos_diff < 1.0 and rot_diff < 0.1:
    print("OK: the kinematics match the controller.")
else:
    print("MISMATCH: do not use Cartesian jogging until this is solved. Send this output.")
