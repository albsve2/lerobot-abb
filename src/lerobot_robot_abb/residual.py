"""Residual RL: a small policy that corrects an imitation policy's actions.

The imitation policy (ACT) does the whole motion. The residual policy adds a
small shift of the tool, at most limit_mm in each of x, y and z of the robot's
base frame, to every action. It learns with soft actor-critic (SAC) from the
stacking reward. ACT's typical mistake, missing by a centimetre, is exactly what
such a shift can fix, and a residual that starts at zero cannot make ACT worse
than it already is.

This module has the pieces that need no robot:

- apply_residual: base joint targets plus a tool shift, back to joint targets.
- residual_from_joints: the shift a person made when they took over, so that the
  correction can be learned from (human in the loop, as in HIL-SERL).
- features: the residual policy's input.
- Sac and ReplayBuffer: the learner.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import numpy as np
import torch
from torch import nn

from lerobot_robot_abb.cartesian import solve_step
from lerobot_robot_abb.kinematics import fk

# --- actions ---------------------------------------------------------------


def apply_residual(base_deg, residual_mm, tool_m, limits_deg=None, box_min_mm=None,
                   box_max_mm=None) -> tuple[list[float], str | None]:
    """Joint targets for the base policy's targets with the tool moved by residual_mm.

    The orientation stays the base policy's. If the shifted pose cannot be reached
    (limits, singularity, workspace), the base targets are returned unchanged with
    the reason.
    """
    base = [float(v) for v in base_deg]
    if not np.any(residual_mm):
        return base, None
    p, R = fk(base, tool_m)
    joints, reason = solve_step(base, p + np.asarray(residual_mm, dtype=float) / 1000, R,
                                tool_m, limits_deg, box_min_mm=box_min_mm,
                                box_max_mm=box_max_mm)
    return (joints, None) if joints is not None else (base, reason)


def residual_from_joints(base_deg, executed_deg, tool_m, limit_mm: float) -> np.ndarray:
    """The tool shift (mm, clipped to limit_mm) between the base targets and what
    was executed, for example a person's correction."""
    p_base, _ = fk(base_deg, tool_m)
    p_exec, _ = fk(executed_deg, tool_m)
    return np.clip((p_exec - p_base) * 1000, -limit_mm, limit_mm)


def features(joints_deg, gripper: float, base_deg, tool_m, tower_mm: float,
             progress: float) -> np.ndarray:
    """What the residual policy sees, scaled to about -1..1.

    The arm's joints and gripper, where ACT wants the tool to go relative to where
    it is, the tower height and how far into the attempt we are. Images are left
    out for now: ACT already looked at them, and what the residual mostly has to
    learn is where ACT tends to miss.
    """
    p_now, _ = fk(joints_deg, tool_m)
    p_base, _ = fk(base_deg, tool_m)
    return np.concatenate([
        np.asarray(joints_deg, dtype=float) / 180.0,
        [gripper],
        (p_base - p_now) / 0.05,  # 5 cm -> 1
        p_now - np.array([0.0, 0.7, 0.2]),  # roughly centred on the table, metres
        [tower_mm / 100.0, progress],
    ]).astype(np.float32)


FEATURES = 6 + 1 + 3 + 3 + 2

# --- learner ---------------------------------------------------------------


class ReplayBuffer:
    def __init__(self, obs_dim: int, act_dim: int, size: int = 200_000, seed: int = 0):
        self.obs = np.zeros((size, obs_dim), np.float32)
        self.next_obs = np.zeros((size, obs_dim), np.float32)
        self.act = np.zeros((size, act_dim), np.float32)
        self.rew = np.zeros(size, np.float32)
        self.done = np.zeros(size, np.float32)
        self.human = np.zeros(size, bool)
        self.size, self.n, self.i = size, 0, 0
        self.rng = np.random.default_rng(seed)

    def add(self, obs, act, rew, next_obs, done, human=False):
        i = self.i
        self.obs[i], self.act[i], self.rew[i] = obs, act, rew
        self.next_obs[i], self.done[i], self.human[i] = next_obs, done, human
        self.i = (i + 1) % self.size
        self.n = min(self.n + 1, self.size)

    def sample(self, batch: int):
        idx = self.rng.integers(0, self.n, batch)
        return (torch.as_tensor(self.obs[idx]), torch.as_tensor(self.act[idx]),
                torch.as_tensor(self.rew[idx]), torch.as_tensor(self.next_obs[idx]),
                torch.as_tensor(self.done[idx]))

    def save(self, path):
        np.savez_compressed(path, obs=self.obs[:self.n], act=self.act[:self.n],
                            rew=self.rew[:self.n], next_obs=self.next_obs[:self.n],
                            done=self.done[:self.n], human=self.human[:self.n])


def _mlp(inp: int, out: int, hidden: int) -> nn.Sequential:
    return nn.Sequential(nn.Linear(inp, hidden), nn.ReLU(), nn.Linear(hidden, hidden),
                         nn.ReLU(), nn.Linear(hidden, out))


@dataclass
class SacConfig:
    hidden: int = 256
    lr: float = 3e-4
    gamma: float = 0.99
    tau: float = 0.005
    batch: int = 256
    init_alpha: float = 0.1
    target_entropy_scale: float = 1.0  # target entropy = -scale * action dims


class Actor(nn.Module):
    """Squashed Gaussian policy, actions in -1..1 (times the limit outside)."""

    def __init__(self, obs_dim: int, act_dim: int, hidden: int):
        super().__init__()
        self.net = _mlp(obs_dim, 2 * act_dim, hidden)
        # start at zero correction: the first residual must not disturb ACT
        nn.init.zeros_(self.net[-1].weight)
        nn.init.zeros_(self.net[-1].bias)

    def forward(self, obs, deterministic=False):
        mu, log_std = self.net(obs).chunk(2, dim=-1)
        log_std = log_std.clamp(-5, 1) - 1.5
        if deterministic:
            return torch.tanh(mu), None
        dist = torch.distributions.Normal(mu, log_std.exp())
        u = dist.rsample()
        a = torch.tanh(u)
        log_prob = dist.log_prob(u).sum(-1) - torch.log(1 - a.pow(2) + 1e-6).sum(-1)
        return a, log_prob


class Sac:
    """Soft actor-critic with two critics and learned temperature."""

    def __init__(self, obs_dim: int, act_dim: int, config: SacConfig | None = None,
                 seed: int = 0):
        torch.manual_seed(seed)
        self.cfg = c = config or SacConfig()
        self.actor = Actor(obs_dim, act_dim, c.hidden)
        self.q1 = _mlp(obs_dim + act_dim, 1, c.hidden)
        self.q2 = _mlp(obs_dim + act_dim, 1, c.hidden)
        self.q1_target, self.q2_target = copy.deepcopy(self.q1), copy.deepcopy(self.q2)
        self.log_alpha = torch.tensor(np.log(c.init_alpha), dtype=torch.float32,
                                      requires_grad=True)
        self.target_entropy = -c.target_entropy_scale * act_dim
        self.actor_opt = torch.optim.Adam(self.actor.parameters(), lr=c.lr)
        self.q_opt = torch.optim.Adam([*self.q1.parameters(), *self.q2.parameters()], lr=c.lr)
        self.alpha_opt = torch.optim.Adam([self.log_alpha], lr=c.lr)

    @torch.no_grad()
    def act(self, obs: np.ndarray, deterministic: bool = False) -> np.ndarray:
        a, _ = self.actor(torch.as_tensor(obs, dtype=torch.float32)[None], deterministic)
        return a[0].numpy()

    def update(self, buffer: ReplayBuffer) -> dict[str, float]:
        obs, act, rew, next_obs, done = buffer.sample(self.cfg.batch)
        alpha = self.log_alpha.exp().detach()
        with torch.no_grad():
            next_a, next_logp = self.actor(next_obs)
            x = torch.cat([next_obs, next_a], -1)
            q_next = torch.min(self.q1_target(x), self.q2_target(x)).squeeze(-1)
            target = rew + self.cfg.gamma * (1 - done) * (q_next - alpha * next_logp)
        x = torch.cat([obs, act], -1)
        q_loss = ((self.q1(x).squeeze(-1) - target) ** 2).mean() \
            + ((self.q2(x).squeeze(-1) - target) ** 2).mean()
        self.q_opt.zero_grad()
        q_loss.backward()
        self.q_opt.step()

        a, logp = self.actor(obs)
        x = torch.cat([obs, a], -1)
        actor_loss = (alpha * logp - torch.min(self.q1(x), self.q2(x)).squeeze(-1)).mean()
        self.actor_opt.zero_grad()
        actor_loss.backward()
        self.actor_opt.step()

        alpha_loss = -(self.log_alpha * (logp.detach() + self.target_entropy)).mean()
        self.alpha_opt.zero_grad()
        alpha_loss.backward()
        self.alpha_opt.step()

        with torch.no_grad():
            for net, tgt in ((self.q1, self.q1_target), (self.q2, self.q2_target)):
                for p, tp in zip(net.parameters(), tgt.parameters()):
                    tp.mul_(1 - self.cfg.tau).add_(self.cfg.tau * p)
        return {"q_loss": q_loss.item(), "actor_loss": actor_loss.item(),
                "alpha": float(alpha)}

    def save(self, path):
        torch.save({"actor": self.actor.state_dict(), "q1": self.q1.state_dict(),
                    "q2": self.q2.state_dict(), "log_alpha": self.log_alpha.detach()}, path)

    def load(self, path):
        state = torch.load(path)
        self.actor.load_state_dict(state["actor"])
        self.q1.load_state_dict(state["q1"])
        self.q2.load_state_dict(state["q2"])
        self.q1_target, self.q2_target = copy.deepcopy(self.q1), copy.deepcopy(self.q2)
        with torch.no_grad():
            self.log_alpha.copy_(state["log_alpha"])
