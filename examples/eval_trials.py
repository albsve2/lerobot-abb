"""Record policy trials on marked positions and compare policies.

Tape numbered marks on the table (10 is a good number), then run a policy once per mark
with lerobot-rollout, and answer two questions after each run:

    python examples/eval_trials.py record act_pick30 --positions 10
    python examples/eval_trials.py record smolvla_10k --positions 10
    python examples/eval_trials.py compare

Trials go to outputs/eval/<policy>.csv, one line each, so a comparison can be built over
several sessions. compare reads every CSV there (or the files given) and prints a
Markdown table with grasps and places per position, ready for the README.
"""

import argparse
from pathlib import Path

from lerobot_robot_abb.trials import Trial, append, load, table

DEFAULT_DIR = Path("outputs/eval")


def ask(question: str) -> bool:
    while True:
        answer = input(f"  {question} [y/n] ").strip().lower()
        if answer in ("y", "j", "yes", "ja"):
            return True
        if answer in ("n", "no", "nej"):
            return False


parser = argparse.ArgumentParser()
sub = parser.add_subparsers(dest="cmd", required=True)
rec = sub.add_parser("record", help="ask for the result of each trial")
rec.add_argument("policy", help="a short name for the policy, e.g. act_pick30")
rec.add_argument("--positions", type=int, default=10, help="number of marked positions")
rec.add_argument("--start", type=int, default=1, help="first position to run")
rec.add_argument("--dir", type=Path, default=DEFAULT_DIR)
cmp_ = sub.add_parser("compare", help="print the comparison table")
cmp_.add_argument("files", nargs="*", type=Path, help="CSV files (default: all in --dir)")
cmp_.add_argument("--dir", type=Path, default=DEFAULT_DIR)
args = parser.parse_args()

if args.cmd == "record":
    path = args.dir / f"{args.policy}.csv"
    print(f"Trials of {args.policy} go to {path}. Ctrl+C stops; run again with --start "
          "to carry on.")
    for position in range(args.start, args.positions + 1):
        input(f"\nPut the object on mark {position}, run the policy, then press Enter.")
        grasp = ask("Did it grasp the object?")
        place = ask("Did the object end up in place?") if grasp else False
        note = input("  Note (optional): ").strip()
        append(path, Trial(args.policy, position, grasp, place, note))
    print(f"\nDone. python examples/eval_trials.py compare --dir {args.dir}")
else:
    files = args.files or sorted(args.dir.glob("*.csv"))
    if not files:
        raise SystemExit(f"No trials in {args.dir}. Record some first.")
    trials = [t for f in files for t in load(f)]
    print(table(trials))
