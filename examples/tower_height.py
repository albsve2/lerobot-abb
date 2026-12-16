"""Measure the height of a tower of blocks with a RealSense depth camera.

No robot needed. Three steps:

1. Find the regions. Take a snapshot and open it in any image viewer to read the
   pixel coordinates, or use the region picker over the camera_view window:

    python examples/tower_height.py snapshot 233622077350

2. Calibrate on the empty table. --table is a region with only table in it:

    python examples/tower_height.py calibrate 233622077350 --table 100,300,400,150

3. Watch the tower. --tower is a region around where the tower stands:

    python examples/tower_height.py watch 233622077350 --tower 250,100,140,300 --block 30

Calibration is saved to outputs/tower/table.json. Depth is aligned to the colour
image, so regions are in the colour image's pixels.

Needs pyrealsense2, which LeRobot's RealSense support installs.
"""

import argparse
import time
from pathlib import Path

import numpy as np

from lerobot_robot_abb.tower import Intrinsics, TablePlane, average_depth, calibrate, measure

OUT = Path("outputs/tower")


def roi(text):
    x, y, w, h = (int(v) for v in text.split(","))
    return x, y, w, h


parser = argparse.ArgumentParser()
parser.add_argument("command", choices=["snapshot", "calibrate", "watch"])
parser.add_argument("serial", help="shown by: lerobot-find-cameras realsense")
parser.add_argument("--width", type=int, default=640)
parser.add_argument("--height", type=int, default=480)
parser.add_argument("--table", type=roi, help="region with only table in it: x,y,w,h")
parser.add_argument("--tower", type=roi, help="region around the tower: x,y,w,h")
parser.add_argument("--block", type=float, default=30.0, help="block height, mm")
parser.add_argument("--frames", type=int, default=15, help="frames averaged per reading")
parser.add_argument("--calibration", type=Path, default=OUT / "table.json")
args = parser.parse_args()

import pyrealsense2 as rs  # noqa: E402  (after argparse, so --help works without it)

pipeline = rs.pipeline()
config = rs.config()
config.enable_device(args.serial)
config.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, 30)
config.enable_stream(rs.stream.color, args.width, args.height, rs.format.rgb8, 30)
profile = pipeline.start(config)
scale = profile.get_device().first_depth_sensor().get_depth_scale()
align = rs.align(rs.stream.color)
intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
k = Intrinsics(intr.fx, intr.fy, intr.ppx, intr.ppy)


def grab(n):
    depths, colour = [], None
    for _ in range(n):
        frames = align.process(pipeline.wait_for_frames())
        depths.append(np.asanyarray(frames.get_depth_frame().get_data()) * scale)
        colour = np.asanyarray(frames.get_color_frame().get_data())
    return average_depth(depths), colour


try:
    for _ in range(30):  # let auto exposure settle
        pipeline.wait_for_frames()

    if args.command == "snapshot":
        from PIL import Image, ImageDraw

        depth, colour = grab(args.frames)
        OUT.mkdir(parents=True, exist_ok=True)
        image = Image.fromarray(colour)
        draw = ImageDraw.Draw(image)
        for x in range(0, args.width, 50):
            draw.line([(x, 0), (x, args.height)], fill=(255, 255, 0), width=1)
            draw.text((x + 2, 2), str(x), fill=(255, 255, 0))
        for y in range(0, args.height, 50):
            draw.line([(0, y), (args.width, y)], fill=(255, 255, 0), width=1)
            draw.text((2, y + 2), str(y), fill=(255, 255, 0))
        image.save(OUT / "snapshot.png")
        np.savez_compressed(OUT / "snapshot.npz", depth_m=depth, colour=colour,
                            intrinsics=np.array([k.fx, k.fy, k.cx, k.cy]))
        print(f"Saved {OUT / 'snapshot.png'} with a 50 px grid, and the depth in snapshot.npz")

    elif args.command == "calibrate":
        if args.table is None:
            parser.error("calibrate needs --table x,y,w,h")
        depth, _ = grab(args.frames * 2)
        plane = calibrate(depth, k, args.table)
        plane.save(args.calibration)
        print(f"Table plane saved to {args.calibration}. Flatness {plane.rms_mm:.1f} mm rms "
              "(under 3 mm is good; more means the region is not only table, or the "
              "camera looks at the table at a very flat angle)")

    else:
        if args.tower is None:
            parser.error("watch needs --tower x,y,w,h")
        plane = TablePlane.load(args.calibration)
        print("Ctrl+C to stop.")
        while True:
            depth, _ = grab(args.frames)
            m = measure(depth, k, plane, args.tower)
            print(f"\rheight {m.height_mm:6.1f} mm | {m.blocks(args.block)} blocks "
                  f"| {m.points:5d} px   ", end="", flush=True)
            time.sleep(0.1)
except KeyboardInterrupt:
    print()
finally:
    pipeline.stop()
