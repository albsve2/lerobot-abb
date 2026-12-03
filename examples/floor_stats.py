"""Give every joint in a dataset's statistics a minimum standard deviation, before training.

    python examples/floor_stats.py albin/gofa_reach_marker_20261203_100000
    python examples/floor_stats.py albin/gofa_reach_marker_20261203_100000 --min-std 1.0

Why: LeRobot normalises each joint as (value - mean) / (std + 1e-8). A joint that never
moved while recording (for example j4 to j6 when only j1 to j3 were used) has std 0, so
a few degrees of difference at rollout become hundreds of millions. With mixed precision
that overflows, and the policy answers NaN for every joint.

Run this after recording and before lerobot-train. It prints the statistics, raises any
joint std below --min-std (degrees) and a gripper std below --min-gripper-std (the
gripper runs from 0 to 1), and keeps a copy of the original file as stats.json.orig.
"""

import argparse
import shutil
from pathlib import Path

import numpy as np
from lerobot.datasets.io_utils import load_stats, write_stats
from lerobot.utils.constants import HF_LEROBOT_HOME

parser = argparse.ArgumentParser()
parser.add_argument("repo_id", help="dataset name, with the date and time LeRobot added")
parser.add_argument("--min-std", type=float, default=1.0, help="joints, degrees")
parser.add_argument("--min-gripper-std", type=float, default=0.1, help="gripper, 0 to 1")
parser.add_argument("--root", default=None, help="dataset folder, if not in the cache")
args = parser.parse_args()

root = Path(args.root) if args.root else HF_LEROBOT_HOME / args.repo_id
stats = load_stats(root)
if stats is None:
    raise SystemExit(f"No meta/stats.json in {root}")

changed = False
for key in ("observation.state", "action"):
    if key not in stats:
        continue
    std = np.asarray(stats[key]["std"], dtype=np.float64)
    print(f"{key:18} mean {np.round(stats[key]['mean'], 2)}")
    print(f"{'':18} std  {np.round(std, 3)}")
    # Entries 0 to 5 are j1 to j6 in degrees; a 7th entry is gripper.pos.
    floor = np.full_like(std, args.min_std)
    floor[6:] = args.min_gripper_std
    low = std < floor
    if low.any():
        stats[key]["std"] = np.maximum(std, floor)
        print(f"{'':18} raised entries {np.flatnonzero(low).tolist()} "
              f"to {np.round(stats[key]['std'][low], 3).tolist()}")
        changed = True

if changed:
    backup = root / "meta" / "stats.json.orig"
    if not backup.exists():
        shutil.copy2(root / "meta" / "stats.json", backup)
    write_stats(stats, root)
    print(f"Saved. Original kept as {backup}")
else:
    print("Nothing to change.")
