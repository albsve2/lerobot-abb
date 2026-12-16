"""A URDF for GoFa 12, made from the same chain as lerobot_robot_abb.kinematics.

Tools that expect a URDF (LeRobot's placo-based kinematics for HIL-SERL, MuJoCo,
visualisers) can then describe exactly the robot our own kinematics describes. It has
no meshes: links are frames, which is all kinematics needs. ABB's CAD models give the
looks if a simulator needs them.

    python -m lerobot_robot_abb.urdf                      # print the URDF
    python -m lerobot_robot_abb.urdf --tool 0,0,200 -o gofa12.urdf

Frames: base_link, link_1 ... link_6 (the flange), tool0 (ABB's tool0: z out of the
flange) and, with a tool offset, tcp. Joint names joint_1 ... joint_6, limits from the
controller of a GoFa 12 (RobotWare 7.18), in radians.
"""

from __future__ import annotations

import argparse
import math

import numpy as np

from .kinematics import _FLANGE_TO_TOOL0, GOFA12_CHAIN

# Lower and upper limits in degrees, as read from a GoFa 12 controller (MOC, ARM).
GOFA12_LIMITS_DEG = ((-270.0, 270.0), (-180.0, 180.0), (-225.0, 85.0),
                     (-180.0, 180.0), (-180.0, 180.0), (-270.0, 270.0))


def _rpy(R: np.ndarray) -> tuple[float, float, float]:
    """URDF roll, pitch, yaw (fixed axes x, y, z) of a rotation matrix."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: put everything in yaw
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    return roll, pitch, yaw


def _f(v: float) -> str:
    return f"{v:.9g}" if abs(v) > 1e-12 else "0"


def gofa12_urdf(tool_mm=None, name: str = "gofa12") -> str:
    """URDF text for GoFa 12. tool_mm adds a "tcp" frame at that offset in tool0's frame."""
    lines = ['<?xml version="1.0"?>', f'<robot name="{name}">', '  <link name="base_link"/>']
    parent = "base_link"
    for i, ((offset, axis), (lo, hi)) in enumerate(zip(GOFA12_CHAIN, GOFA12_LIMITS_DEG), 1):
        child = f"link_{i}"
        lines += [
            f'  <link name="{child}"/>',
            f'  <joint name="joint_{i}" type="revolute">',
            f'    <parent link="{parent}"/>',
            f'    <child link="{child}"/>',
            f'    <origin xyz="{" ".join(_f(v) for v in offset)}" rpy="0 0 0"/>',
            f'    <axis xyz="{" ".join(_f(v) for v in axis)}"/>',
            f'    <limit lower="{_f(math.radians(lo))}" upper="{_f(math.radians(hi))}" '
            'effort="100" velocity="3.14"/>',
            '  </joint>',
        ]
        parent = child
    roll, pitch, yaw = _rpy(_FLANGE_TO_TOOL0)
    lines += [
        '  <link name="tool0"/>',
        '  <joint name="link_6-tool0" type="fixed">',
        '    <parent link="link_6"/>',
        '    <child link="tool0"/>',
        f'    <origin xyz="0 0 0" rpy="{_f(roll)} {_f(pitch)} {_f(yaw)}"/>',
        '  </joint>',
    ]
    if tool_mm is not None and any(tool_mm):
        xyz = " ".join(_f(v / 1000.0) for v in tool_mm)
        lines += [
            '  <link name="tcp"/>',
            '  <joint name="tool0-tcp" type="fixed">',
            '    <parent link="tool0"/>',
            '    <child link="tcp"/>',
            f'    <origin xyz="{xyz}" rpy="0 0 0"/>',
            '  </joint>',
        ]
    lines.append('</robot>')
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description="Write a URDF for GoFa 12.")
    parser.add_argument("--tool", help="tcp offset in tool0's frame, mm: x,y,z")
    parser.add_argument("-o", "--output", help="file to write (default: print)")
    args = parser.parse_args()
    tool = [float(v) for v in args.tool.split(",")] if args.tool else None
    text = gofa12_urdf(tool)
    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            f.write(text)
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
