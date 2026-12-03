"""Time a trained policy's first calls, without a robot.

    python examples/time_policy.py outputs/train/act_smoke2/checkpoints/000300/pretrained_model

The first call on a GPU loads and prepares kernels and can take seconds. During that
time the EGM thread must keep answering the controller (RAPID gives up after 1 s). This
script runs the policy on made-up inputs while another thread ticks every 4 ms, like the
EGM thread, and reports how long each call took and the longest pause the ticker saw.
"""

import argparse
import threading
import time

import torch
from lerobot.configs.policies import PreTrainedConfig
from lerobot.configs.types import FeatureType
from lerobot.policies.factory import get_policy_class

parser = argparse.ArgumentParser()
parser.add_argument("path", help="pretrained_model folder of a checkpoint")
parser.add_argument("--calls", type=int, default=5)
args = parser.parse_args()

cfg = PreTrainedConfig.from_pretrained(args.path)
policy = get_policy_class(cfg.type).from_pretrained(args.path)
policy.eval()
device = next(policy.parameters()).device
print(f"{cfg.type} on {device}, use_amp={getattr(cfg, 'use_amp', None)}")


def made_up_batch() -> dict:
    batch = {}
    for name, ft in cfg.input_features.items():
        if ft.type == FeatureType.VISUAL:
            batch[name] = torch.rand(1, *ft.shape, device=device)
        else:
            batch[name] = torch.zeros(1, *ft.shape, device=device)
    return batch


gaps: list[float] = []
stop = threading.Event()


def tick() -> None:
    last = time.perf_counter()
    while not stop.is_set():
        time.sleep(0.004)
        now = time.perf_counter()
        gaps.append(now - last)
        last = now


ticker = threading.Thread(target=tick, daemon=True)
ticker.start()
try:
    for i in range(args.calls):
        policy.reset()  # ACT otherwise answers from its queue of planned actions
        before = len(gaps)
        t0 = time.perf_counter()
        with torch.inference_mode():
            policy.select_action(made_up_batch())
        if device.type == "cuda":
            torch.cuda.synchronize()
        took = time.perf_counter() - t0
        pause = max(gaps[before:], default=0.0)
        print(f"call {i + 1}: {took * 1000:8.1f} ms   longest pause in other thread "
              f"{pause * 1000:6.0f} ms")
finally:
    stop.set()
    ticker.join()

worst = max(gaps, default=0.0)
print(f"longest pause overall: {worst * 1000:.0f} ms "
      f"({'would stop EGM' if worst > 1.0 else 'EGM would keep running'})")
