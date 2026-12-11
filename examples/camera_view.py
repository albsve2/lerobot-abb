"""Live view of a RealSense camera in Rerun, for aiming the camera.

No robot needed. A thin grid in thirds helps line up the table edges.
Ctrl+C stops it and saves the last frame to outputs/camera_view.png.

    python examples/camera_view.py 233622077350
"""

import argparse
import time
from pathlib import Path

import rerun as rr
from PIL import Image

from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.cameras.utils import make_cameras_from_configs

parser = argparse.ArgumentParser()
parser.add_argument("serial", help="shown by: lerobot-find-cameras realsense")
parser.add_argument("--width", type=int, default=640)
parser.add_argument("--height", type=int, default=480)
args = parser.parse_args()

w, h = args.width, args.height
cameras = make_cameras_from_configs(
    {"front": RealSenseCameraConfig(args.serial, fps=30, width=w, height=h)})
camera = cameras["front"]
camera.connect()

rr.init("camera_view", spawn=True)
thirds = [[[w / 3, 0], [w / 3, h]], [[2 * w / 3, 0], [2 * w / 3, h]],
          [[0, h / 3], [w, h / 3]], [[0, 2 * h / 3], [w, 2 * h / 3]]]
rr.log("camera/grid", rr.LineStrips2D(thirds, colors=[255, 255, 0], radii=0.5), static=True)
print("Showing the camera in Rerun. Ctrl+C to stop and save a snapshot.")

frame = None
try:
    while True:
        frame = camera.async_read()
        rr.log("camera/image", rr.Image(frame))
        time.sleep(1 / 30)
except KeyboardInterrupt:
    pass
finally:
    camera.disconnect()
    if frame is not None:
        out = Path("outputs/camera_view.png")
        out.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(frame).save(out)
        print(f"\nSaved {out}")
