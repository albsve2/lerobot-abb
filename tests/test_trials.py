"""Counting policy trials for comparisons."""

from lerobot_robot_abb.trials import Trial, append, load, summary, table


def test_trials_round_trip_and_summary(tmp_path):
    path = tmp_path / "eval" / "act.csv"
    append(path, Trial("act", 1, True, True))
    append(path, Trial("act", 2, True, False, "dropped, at the box edge"))
    append(path, Trial("act", 2, False, False))
    trials = load(path)
    assert trials[1].note == "dropped, at the box edge"
    s = summary(trials)
    assert s["act"]["total"] == (2, 1, 3)
    assert s["act"]["2"] == (1, 0, 2)


def test_table_compares_policies_by_position():
    trials = [Trial("act", 1, True, True), Trial("smolvla", 1, False, False),
              Trial("act", 10, True, False), Trial("smolvla", 2, True, True)]
    text = table(trials)
    lines = text.splitlines()
    assert lines[0] == "| Position | act | smolvla |"
    assert lines[2] == "| 1 | 1/1 of 1 | 0/0 of 1 |"
    assert lines[3] == "| 2 |  | 1/1 of 1 |"
    assert lines[4] == "| 10 | 1/0 of 1 |  |"  # positions sort as numbers
    assert "**2/1 of 2**" in lines[5]
