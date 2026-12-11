"""Check a recorded dataset before training.

    python examples/check_episodes.py albin/gofa_reach_marker_20261203_093903

For every episode: length, joints at the start and at the end, and a warning when an
episode starts somewhere else than the others (a sign that the reset went wrong).
Saves outputs/episodes_overview.png with the first and last camera frame of every episode,
so you can see where the marker was and where the arm ended up.
"""

import argparse
from pathlib import Path

import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from PIL import Image, ImageDraw

parser = argparse.ArgumentParser()
parser.add_argument("repo_id", help="dataset name, with the date and time LeRobot added")
parser.add_argument("--camera", default="observation.images.front")
parser.add_argument("--out", default="outputs/episodes_overview.png")
args = parser.parse_args()

ds = LeRobotDataset(args.repo_id)
eps = ds.meta.episodes
fps = ds.fps
starts, rows = [], []
print(f"{ds.num_episodes} episodes, {ds.num_frames} frames, {ds.num_frames / fps / 60:.1f} min")
print(f"{'ep':>3} {'s':>5}  start (j1..j6)                         end (j1..j6)")

thumb = (213, 160)
sheet = Image.new("RGB", (thumb[0] * 2 + 40, thumb[1] * ds.num_episodes), "white")
draw = ImageDraw.Draw(sheet)

for e in range(ds.num_episodes):
    first, last = int(eps["dataset_from_index"][e]), int(eps["dataset_to_index"][e]) - 1
    a, b = ds[first], ds[last]
    s0 = a["observation.state"].numpy()[:6]
    s1 = b["observation.state"].numpy()[:6]
    starts.append(s0)
    print(f"{e:>3} {(last - first + 1) / fps:5.1f}  {np.round(s0, 1)}  {np.round(s1, 1)}")
    for col, item in enumerate((a, b)):
        img = (item[args.camera].permute(1, 2, 0).numpy() * 255).astype(np.uint8)
        sheet.paste(Image.fromarray(img).resize(thumb), (40 + col * thumb[0], e * thumb[1]))
    draw.text((5, e * thumb[1] + 5), str(e), fill="black")

home = np.median(np.stack(starts), axis=0)
odd = [e for e, s in enumerate(starts) if np.abs(s - home).max() > 1.0]
print(f"Most episodes start at {np.round(home, 1)}")
if odd:
    print(f"WARNING: episodes {odd} start somewhere else. Check them, or record again.")
else:
    print("All episodes start at the same pose.")
Path(args.out).parent.mkdir(parents=True, exist_ok=True)
sheet.save(args.out)
print(f"Saved {args.out}: left column first frame, right column last frame")
