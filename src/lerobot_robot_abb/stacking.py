"""When has the robot stacked a block, and what reward does an attempt earn.

One attempt places one block on top of whatever stands in the tower region. The
depth camera measures the tower (lerobot_robot_abb.tower) at every step, and a
judge decides from those heights and the gripper:

- success: the tower is one block higher than at the start, the gripper is open
  and has lifted clear_mm above the tower, and the height has held for settle_s.
  A tower that is only high while the gripper holds the block is no success, and
  the gripper hovering over the tower must not be mistaken for a block.
- collapse: the tower is lower than at the start. Something was knocked over.
- timeout: max_steps without either.

Reward is sparse, as in HIL-SERL: 1 for success, 0 otherwise. A small penalty on
the size of the residual correction keeps the learned policy close to the
imitation policy it corrects, and a penalty for each step a person had to take
over teaches it to need help less.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class StackingConfig:
    block_mm: float = 30.0
    tolerance_mm: float = 10.0  # how far from exactly one block higher still counts
    settle_s: float = 1.0  # the tower must hold this long after the release
    clear_mm: float = 60.0  # the gripper must be this far above the target height
    max_steps: int = 600  # 20 s at 30 Hz
    success_reward: float = 1.0
    residual_penalty: float = 0.02  # per step, times (|residual| / residual limit)²
    intervention_penalty: float = 0.01  # per step a person steers


@dataclass(frozen=True)
class Verdict:
    done: bool
    success: bool
    reason: str  # "", "success", "collapse", "timeout"


@dataclass
class StackingJudge:
    config: StackingConfig = field(default_factory=StackingConfig)
    start_mm: float = 0.0
    steps: int = 0
    _settled_since: float | None = None

    def start(self, height_mm: float) -> None:
        """A new attempt, with the tower measured before it."""
        self.start_mm = height_mm
        self.steps = 0
        self._settled_since = None

    @property
    def target_mm(self) -> float:
        return self.start_mm + self.config.block_mm

    def check(self, height_mm: float, gripper_open: bool, now: float,
              tool_z_mm: float | None = None) -> Verdict:
        """tool_z_mm: height of the gripper tip above the table, if known."""
        cfg = self.config
        clear = tool_z_mm is None or tool_z_mm >= self.target_mm + cfg.clear_mm
        self.steps += 1
        if height_mm < self.start_mm - cfg.tolerance_mm:
            return Verdict(True, False, "collapse")
        stacked = abs(height_mm - self.target_mm) <= cfg.tolerance_mm
        if stacked and gripper_open and clear:
            if self._settled_since is None:
                self._settled_since = now
            if now - self._settled_since >= cfg.settle_s:
                return Verdict(True, True, "success")
        else:
            self._settled_since = None
        if self.steps >= cfg.max_steps:
            return Verdict(True, False, "timeout")
        return Verdict(False, False, "")


def reward(verdict: Verdict, residual_fraction: float, intervened: bool,
           config: StackingConfig) -> float:
    """Reward for one step.

    residual_fraction: size of the residual correction relative to its limit, 0..1.
    """
    r = config.success_reward if verdict.success else 0.0
    r -= config.residual_penalty * residual_fraction ** 2
    if intervened:
        r -= config.intervention_penalty
    return r
