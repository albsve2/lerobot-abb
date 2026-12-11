"""Count how often a policy succeeds, position by position, and compare policies.

A trial is one run of a policy with the object on one marked position. It records
whether the grasp worked and whether the object ended up where it should (placed).
Trials are kept in a CSV file per policy, so a comparison can grow over several days:

    policy,position,grasp,place,note
    act_pick30,1,1,1,
    act_pick30,2,1,0,dropped at the box edge

examples/eval_trials.py asks for each trial and prints the comparison table.
"""

from __future__ import annotations

import csv
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

FIELDS = ["policy", "position", "grasp", "place", "note"]


@dataclass
class Trial:
    policy: str
    position: int
    grasp: bool
    place: bool
    note: str = ""


def append(path: str | Path, trial: Trial) -> None:
    """Add one trial to the CSV file, creating it with a header if needed."""
    path = Path(path)
    new = not path.exists() or path.stat().st_size == 0
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        if new:
            w.writerow(FIELDS)
        w.writerow([trial.policy, trial.position, int(trial.grasp), int(trial.place),
                    trial.note])


def load(path: str | Path) -> list[Trial]:
    with Path(path).open(newline="", encoding="utf-8") as f:
        return [Trial(r["policy"], int(r["position"]), r["grasp"] == "1", r["place"] == "1",
                      r.get("note", "")) for r in csv.DictReader(f)]


def summary(trials: list[Trial]) -> dict[str, dict[str, tuple[int, int, int]]]:
    """policy -> {"total" or position as text: (grasps, places, trials)}."""
    out: dict[str, dict[str, list[int]]] = defaultdict(lambda: defaultdict(lambda: [0, 0, 0]))
    for t in trials:
        for key in (str(t.position), "total"):
            c = out[t.policy][key]
            c[0] += t.grasp
            c[1] += t.place
            c[2] += 1
    return {p: {k: tuple(v) for k, v in d.items()} for p, d in out.items()}


def table(trials: list[Trial]) -> str:
    """Markdown table: one row per position, one column per policy, "grasps/places of n"."""
    s = summary(trials)
    policies = sorted(s)
    positions = sorted({k for d in s.values() for k in d if k != "total"}, key=int)

    def cell(policy: str, key: str) -> str:
        if key not in s[policy]:
            return ""
        g, p, n = s[policy][key]
        return f"{g}/{p} of {n}"

    rows = ["| Position | " + " | ".join(policies) + " |",
            "| --- |" + " --- |" * len(policies)]
    rows += [f"| {k} | " + " | ".join(cell(p, k) for p in policies) + " |" for k in positions]
    rows.append("| **Total** | " + " | ".join(f"**{cell(p, 'total')}**" for p in policies)
                + " |")
    rows.append("")
    rows.append("Cells: successful grasps / successful places, of trials.")
    return "\n".join(rows)
