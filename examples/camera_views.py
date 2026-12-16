"""Several RealSense cameras side by side in one Rerun view.

No robot needed. Ctrl+C stops it and saves the last picture to
outputs/camera_views.png.

    python examples/camera_views.py 233622077350 263522072377
"""

import argparse
import time
from pathlib import Path

import numpy as np
import rerun as rr
from PIL import Image

from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.cameras.utils import make_cameras_from_configs

parser = argparse.ArgumentParser()
parser.add_argument("serials", nargs="+", help="shown by: lerobot-find-cameras realsense")
parser.add_argument("--width", type=int, default=640)
parser.add_argument("--height", type=int, default=480)
args = parser.parse_args()

cameras = make_cameras_from_configs({
    serial: RealSenseCameraConfig(serial, fps=30, width=args.width, height=args.height)
    for serial in args.serials})
for camera in cameras.values():
    camera.connect()

rr.init("camera_views", spawn=True)
print(f"Showing {', '.join(args.serials)} side by side in Rerun. Ctrl+C to stop.")

picture = None
try:
    while True:
        gap = np.full((args.height, 8, 3), 255, np.uint8)
        frames = [cameras[s].async_read() for s in args.serials]
        parts = []
        for frame in frames:
            parts += [frame, gap]
        picture = np.hstack(parts[:-1])
        rr.log("cameras", rr.Image(picture))
        time.sleep(1 / 30)
except KeyboardInterrupt:
    pass
finally:
    for camera in cameras.values():
        camera.disconnect()
    if picture is not None:
        out = Path("outputs/camera_views.png")
        out.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(picture).save(out)
        print(f"\nSaved {out}")
