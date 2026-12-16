"""Run lerobot-rollout and measure how old each camera frame is when its action is sent.

Takes exactly the same arguments as lerobot-rollout:

    python examples/rollout_latency.py --robot.type=gofa ... --policy.path=... \\
        --inference.type=rtc ...

Every 5 s it logs the median, p90 and max age, and at the end it prints a summary and
writes every action's age to outputs/latency/<time>.csv.

To see what latency costs, add a made-up delay and compare success with
examples/eval_trials.py:

    --robot.observation_delay_ms=200
"""

import logging
import sys
import time
from pathlib import Path

from lerobot_robot_abb.latency import LatencyRecorder, install

logging.basicConfig(level=logging.INFO)
recorder = LatencyRecorder()
print("latency: wrapped", ", ".join(install(recorder)))

from lerobot.scripts.lerobot_rollout import main  # noqa: E402  (after install)

sys.argv[0] = "lerobot-rollout"
try:
    main()
except KeyboardInterrupt:
    pass
finally:
    s = recorder.summary()
    if s["actions"]:
        path = recorder.write_csv(Path("outputs/latency") / f"{time.strftime('%Y%m%d-%H%M%S')}.csv")
        print(f"\nFrame to action over {s['actions']} actions: median {s['median_ms']:.0f} ms, "
              f"p90 {s['p90_ms']:.0f} ms, min {s['min_ms']:.0f} ms, max {s['max_ms']:.0f} ms")
        print(f"Every action: {path}")
    else:
        print("\nNo actions were sent, so there is nothing to report.")
