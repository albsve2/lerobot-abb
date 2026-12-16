"""Measure a tower of blocks with a depth camera.

The camera can look from any angle, from above or from the side. Calibration fits
the table plane once, from a depth image of the empty table. After that every
depth pixel becomes a height above the table, and the tower's height is the top
of the highest points inside a region of the image.

Only numpy here, so it can be tested without a camera. examples/tower_height.py
reads the RealSense and uses this module.

    plane = calibrate(depth_m, intrinsics, roi=table_roi)
    m = measure(depth_m, intrinsics, plane, roi=tower_roi)
    m.height_mm, m.blocks(block_mm=40)
"""

from __future__ import annotations

import json
import warnings
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

Roi = tuple[int, int, int, int]  # x, y, width, height in pixels


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole camera model of the depth image, in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float


def deproject(depth_m: np.ndarray, k: Intrinsics) -> np.ndarray:
    """Depth image (H, W) in metres to points (H, W, 3) in the camera frame.

    Pixels without depth (0) become NaN.
    """
    h, w = depth_m.shape
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    z = np.where(depth_m > 0, depth_m.astype(np.float64), np.nan)
    return np.stack([(u - k.cx) * z / k.fx, (v - k.cy) * z / k.fy, z], axis=-1)


def crop(image: np.ndarray, roi: Roi | None) -> np.ndarray:
    if roi is None:
        return image
    x, y, w, h = roi
    return image[y:y + h, x:x + w]


@dataclass(frozen=True)
class TablePlane:
    """The table as n·p + d = 0 in the camera frame, with n pointing up from the table.

    Height of a point p above the table is n·p + d.
    """

    normal: tuple[float, float, float]
    d: float
    rms_mm: float  # how flat the table looked during calibration

    def heights(self, points: np.ndarray) -> np.ndarray:
        return points @ np.asarray(self.normal) + self.d

    def save(self, path: Path) -> Path:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(asdict(self), indent=2))
        return path

    @classmethod
    def load(cls, path: Path) -> TablePlane:
        data = json.loads(Path(path).read_text())
        return cls(tuple(data["normal"]), data["d"], data["rms_mm"])


def fit_plane(points: np.ndarray, tol_m: float = 0.004, iterations: int = 300,
              seed: int = 0) -> TablePlane:
    """Fit the dominant plane through points (N, 3) with RANSAC, then least squares.

    The normal is turned toward the camera (the origin), which is up from a table
    the camera looks at.
    """
    pts = points[np.isfinite(points).all(axis=1)]
    if len(pts) < 50:
        raise ValueError(f"only {len(pts)} points with depth; is the region on the table?")
    rng = np.random.default_rng(seed)
    sample = pts[rng.choice(len(pts), min(len(pts), 5000), replace=False)]
    best_n, best_a, best_count = None, None, -1
    for _ in range(iterations):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        count = int((np.abs((sample - a) @ n) < tol_m).sum())
        if count > best_count:
            best_n, best_a, best_count = n, a, count
    inl = pts[np.abs((pts - best_a) @ best_n) < tol_m]
    centre = inl.mean(axis=0)
    _, _, vt = np.linalg.svd(inl - centre, full_matrices=False)
    n = vt[2]
    d = -float(n @ centre)
    if d < 0:  # the camera at the origin must be on the positive side
        n, d = -n, -d
    rms = float(np.sqrt(np.mean((inl @ n + d) ** 2)))
    return TablePlane(tuple(float(x) for x in n), d, rms * 1000)


def calibrate(depth_m: np.ndarray, k: Intrinsics, roi: Roi | None = None) -> TablePlane:
    """The table plane from a depth image of the empty table.

    roi should cover table only, not walls or the robot. Average a few frames first
    (see average_depth) for a steadier plane.
    """
    return fit_plane(crop(deproject(depth_m, k), roi).reshape(-1, 3))


def average_depth(frames: list[np.ndarray]) -> np.ndarray:
    """Median of several depth frames, ignoring pixels without depth."""
    stack = np.stack([np.where(f > 0, f, np.nan) for f in frames]).astype(np.float64)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # pixels with no depth in any frame
        med = np.nanmedian(stack, axis=0)
    return np.nan_to_num(med, nan=0.0)


@dataclass(frozen=True)
class Measurement:
    height_mm: float  # top of the tower above the table, 0 when nothing stands there
    points: int  # pixels above min_height_mm inside the region

    def blocks(self, block_mm: float) -> int:
        """How many blocks stand on top of each other, rounded."""
        return int(round(self.height_mm / block_mm)) if block_mm > 0 else 0


def measure(depth_m: np.ndarray, k: Intrinsics, plane: TablePlane, roi: Roi | None = None,
            min_height_mm: float = 8.0, top_percentile: float = 95.0,
            min_points: int = 30) -> Measurement:
    """Height of whatever stands in roi.

    The top is the given percentile of the heights above min_height_mm, not the
    maximum, so that single noisy pixels at block edges do not count.
    """
    h_mm = plane.heights(crop(deproject(depth_m, k), roi).reshape(-1, 3)) * 1000
    above = h_mm[np.isfinite(h_mm) & (h_mm > min_height_mm)]
    if len(above) < min_points:
        return Measurement(0.0, int(len(above)))
    return Measurement(float(np.percentile(above, top_percentile)), int(len(above)))
