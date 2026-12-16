"""Tower measurement on synthetic depth images, from above and from the side."""

import numpy as np
import pytest

from lerobot_robot_abb.tower import (
    Intrinsics, Measurement, TablePlane, average_depth, calibrate, deproject, measure)

K = Intrinsics(fx=600.0, fy=600.0, cx=320.0, cy=240.0)
W, H = 640, 480


def render(camera_height_m, pitch_deg, boxes=(), noise_mm=0.0, seed=0):
    """Depth image of a table at z=0 seen by a camera camera_height_m above it,
    tilted pitch_deg down from horizontal. boxes are (x, y, size, height) in metres
    on the table, x across the image and y away from the camera.
    """
    p = np.radians(pitch_deg)
    # camera axes in table coordinates: x right, y forward (optical axis), z up
    forward = np.array([0.0, np.cos(p), -np.sin(p)])
    down = np.array([0.0, -np.sin(p), -np.cos(p)])
    right = np.array([1.0, 0.0, 0.0])
    origin = np.array([0.0, 0.0, camera_height_m])
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = ((u - K.cx) / K.fx)[..., None] * right + ((v - K.cy) / K.fy)[..., None] * down \
        + forward
    t_best = np.full((H, W), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        t_table = -origin[2] / rays[..., 2]
    t_best = np.where(t_table > 0, t_table, t_best)
    for bx, by, size, bh in boxes:
        lo = np.array([bx - size / 2, by - size / 2, 0.0])
        hi = np.array([bx + size / 2, by + size / 2, bh])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (lo - origin) / rays
            t2 = (hi - origin) / rays
        tmin = np.nanmax(np.minimum(t1, t2), axis=-1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=-1)
        hit = (tmax >= tmin) & (tmin > 0)
        t_best = np.where(hit & (tmin < t_best), tmin, t_best)
    depth = np.where(np.isfinite(t_best), t_best * (rays @ forward), 0.0)  # z in camera
    depth = np.where(depth < 4.0, depth, 0.0)
    if noise_mm:
        rng = np.random.default_rng(seed)
        depth = np.where(depth > 0, depth + rng.normal(0, noise_mm / 1000, depth.shape), 0.0)
    return depth


def test_deproject_centre_pixel_lies_on_the_optical_axis():
    pts = deproject(np.full((H, W), 2.0), K)
    assert pts[240, 320] == pytest.approx([0, 0, 2])
    assert np.isnan(deproject(np.zeros((2, 2)), K)).all()


@pytest.mark.parametrize("height_m,pitch", [(1.0, 60), (0.45, 20)])  # above, and from the side
def test_tower_height_from_above_and_from_the_side(height_m, pitch):
    y = 0.8 if pitch == 60 else 0.9
    plane = calibrate(render(height_m, pitch, noise_mm=1), K)
    assert plane.rms_mm < 3
    m = measure(render(height_m, pitch, [(0.0, y, 0.04, 0.12)], noise_mm=1), K, plane)
    assert m.height_mm == pytest.approx(120, abs=4)
    assert m.blocks(40) == 3


def test_empty_region_measures_zero():
    plane = calibrate(render(1.0, 60), K)
    m = measure(render(1.0, 60, noise_mm=1), K, plane)
    assert m == Measurement(0.0, m.points) and m.points < 30


def test_region_limits_the_measurement():
    plane = calibrate(render(1.0, 60), K)
    depth = render(1.0, 60, [(0.0, 0.8, 0.04, 0.12)])
    assert measure(depth, K, plane, roi=(0, 0, 100, 100)).height_mm == 0


def test_calibration_region_avoids_a_wall(tmp_path):
    depth = render(0.45, 20, [(0.0, 1.6, 2.0, 1.5)])  # a wall-like box far behind
    plane = calibrate(depth, K, roi=(0, 400, W, 80))  # bottom of the image: table only
    assert plane.normal[1] < 0 and abs(plane.d - 0.45) < 0.01
    loaded = TablePlane.load(plane.save(tmp_path / "t.json"))
    assert loaded == plane


def test_average_depth_ignores_holes():
    a = np.array([[1.0, 0.0]])
    b = np.array([[3.0, 2.0]])
    assert average_depth([a, b]).tolist() == [[2.0, 2.0]]
