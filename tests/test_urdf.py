"""The URDF describes the same robot as our kinematics."""

import math
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from lerobot_robot_abb.kinematics import _rot, fk
from lerobot_robot_abb.urdf import GOFA12_LIMITS_DEG, gofa12_urdf


def rpy_matrix(roll, pitch, yaw):
    x, y, z = np.eye(3)
    return _rot(z, yaw) @ _rot(y, pitch) @ _rot(x, roll)


def urdf_fk(text, q_deg, frame):
    """Walk the URDF from base_link to frame, as any URDF tool would."""
    joints = {j.find("child").get("link"): j for j in ET.fromstring(text).iter("joint")}
    chain = []
    link = frame
    while link in joints:
        chain.append(joints[link])
        link = joints[link].find("parent").get("link")
    T = np.eye(4)
    for j in reversed(chain):
        o = j.find("origin")
        A = np.eye(4)
        A[:3, :3] = rpy_matrix(*map(float, o.get("rpy").split()))
        A[:3, 3] = list(map(float, o.get("xyz").split()))
        T = T @ A
        if j.get("type") == "revolute":
            i = int(j.get("name").split("_")[1]) - 1
            R = np.eye(4)
            R[:3, :3] = _rot(np.array(list(map(float, j.find("axis").get("xyz").split()))),
                             math.radians(q_deg[i]))
            T = T @ R
    return T


@pytest.mark.parametrize("seed", range(5))
def test_urdf_matches_our_kinematics(seed):
    rng = np.random.default_rng(seed)
    q = [rng.uniform(lo, hi) for lo, hi in GOFA12_LIMITS_DEG]
    text = gofa12_urdf(tool_mm=[0.0, 0.0, 200.0])
    p, R = fk(q, np.array([0.0, 0.0, 0.2]))
    T = urdf_fk(text, q, "tcp")
    assert np.allclose(T[:3, 3], p, atol=1e-9)
    assert np.allclose(T[:3, :3], R, atol=1e-9)
    p0, R0 = fk(q)
    T0 = urdf_fk(text, q, "tool0")
    assert np.allclose(T0[:3, 3], p0, atol=1e-9) and np.allclose(T0[:3, :3], R0, atol=1e-9)


def test_urdf_has_six_revolute_joints_with_limits():
    root = ET.fromstring(gofa12_urdf())
    revolute = [j for j in root.iter("joint") if j.get("type") == "revolute"]
    assert [j.get("name") for j in revolute] == [f"joint_{i}" for i in range(1, 7)]
    lower = float(revolute[2].find("limit").get("lower"))
    assert lower == pytest.approx(math.radians(-225.0))
    assert root.find("link[@name='tcp']") is None  # only with a tool offset


def test_lerobot_kinematics_agrees(tmp_path):
    """LeRobot's own (placo-based) kinematics, as HIL-SERL uses it, on our URDF."""
    pytest.importorskip("placo")
    from lerobot.model import RobotKinematics

    path = tmp_path / "gofa12.urdf"
    path.write_text(gofa12_urdf(tool_mm=[0.0, 0.0, 200.0]))
    kin = RobotKinematics(str(path), target_frame_name="tcp",
                          joint_names=[f"joint_{i}" for i in range(1, 7)])
    q = np.array([119.6, 1.2, 68.0, 0.0, 20.8, 123.1])
    T = kin.forward_kinematics(q)
    p, R = fk(q, np.array([0.0, 0.0, 0.2]))
    assert np.allclose(T[:3, 3], p, atol=1e-6) and np.allclose(T[:3, :3], R, atol=1e-6)
