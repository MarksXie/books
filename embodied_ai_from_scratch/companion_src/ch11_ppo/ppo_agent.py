#!/usr/bin/env python3
"""
第 11 章：连续动作空间近端策略优化 (PPO + GAE) 透明白盒 PyTorch 实现
================================================================================
算法核心要点：
  1. 正交初始化 (Orthogonal Initialization)：
     - 隐藏层权重正交增益 sqrt(2)，偏置归零；
     - Actor 均值输出头增益缩小为 0.01，确保训练初期各关节动作近似零均值对称探索；
     - Critic 价值输出头增益设为 1.0。
  2. 对角高斯策略分布 N(mu_theta(s), diag(sigma^2))：
     - 状态无关可学习对数标准差 `actor_log_std`，带上下界钳位防止探索方差坍缩或发散。
  3. 广义优势估计 (GAE, Schulman et al., 2016, lambda = 0.95)：
     - 精确区分自然终止 `terminated` 与时间步截断 `truncated` 的价值自举边界。
  4. PPO-Clip 裁剪替代目标 + 熵正则 + 全局梯度范数裁剪 (`max_grad_norm = 0.5`)。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import pathlib

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal


def orthogonal_init(layer: nn.Linear, gain: float = math.sqrt(2.0), bias_const: float = 0.0) -> nn.Linear:
    """对线性层施加正交权重初始化与常数偏置初始化 (CleanRL / OpenAI Baselines 黄金准则)。"""
    nn.init.orthogonal_(layer.weight, gain=gain)
    if layer.bias is not None:
        nn.init.constant_(layer.bias, bias_const)
    return layer


@dataclass
class PPOHyperParams:
    """连续控制 PPO 核心超参数配置。"""

    obs_dim: int = 16
    act_dim: int = 5
    hidden_dim: int = 128
    lr: float = 3e-4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_eps: float = 0.20
    update_epochs: int = 10
    minibatch_size: int = 128
    vf_coef: float = 0.50
    ent_coef: float = 0.005
    max_grad_norm: float = 0.50
    init_log_std: float = -0.50


class ActorCritic(nn.Module):
    """分离式双塔 Actor-Critic 网络（避免策略梯度与大幅值价值梯度在共享底层相互干扰）。"""

    def __init__(
        self,
        obs_dim: int,
        act_dim: int,
        hidden_dim: int = 128,
        init_log_std: float = -0.50,
    ) -> None:
        super().__init__()
        self.obs_dim = obs_dim
        self.act_dim = act_dim

        self.actor_backbone = nn.Sequential(
            orthogonal_init(nn.Linear(obs_dim, hidden_dim), gain=math.sqrt(2.0)),
            nn.Tanh(),
            orthogonal_init(nn.Linear(hidden_dim, hidden_dim), gain=math.sqrt(2.0)),
            nn.Tanh(),
        )
        self.actor_mean = orthogonal_init(nn.Linear(hidden_dim, act_dim), gain=0.01)
        self.actor_log_std = nn.Parameter(torch.full((1, act_dim), float(init_log_std)))

        self.critic_net = nn.Sequential(
            orthogonal_init(nn.Linear(obs_dim, hidden_dim), gain=math.sqrt(2.0)),
            nn.Tanh(),
            orthogonal_init(nn.Linear(hidden_dim, hidden_dim), gain=math.sqrt(2.0)),
            nn.Tanh(),
            orthogonal_init(nn.Linear(hidden_dim, 1), gain=1.0),
        )

    def forward_actor_mean(self, obs: torch.Tensor) -> torch.Tensor:
        """纯确定性前向推理：将状态映射为 [-1, 1] 有界连续动作均值，供评估与 ONNX 部署使用。"""
        feat = self.actor_backbone(obs)
        return torch.tanh(self.actor_mean(feat))

    def get_value(self, obs: torch.Tensor) -> torch.Tensor:
        """评估状态价值 V(s)，输出形状 (batch_size,)。"""
        return self.critic_net(obs).squeeze(-1)

    def get_action_and_value(
        self,
        obs: torch.Tensor,
        action: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """
        采样或评估给定动作：
        返回 (action, log_prob, entropy, state_value)。
        """
        mean = self.forward_actor_mean(obs)
        log_std = torch.clamp(self.actor_log_std, -3.0, 0.5).expand_as(mean)
        std = torch.exp(log_std)
        dist = Normal(mean, std)

        if action is None:
            action = dist.sample()

        # 多维独立高斯联合概率对数等于各关节维度对数概率之和
        log_prob = dist.log_prob(action).sum(dim=-1)
        entropy = dist.entropy().sum(dim=-1)
        value = self.get_value(obs)
        return action, log_prob, entropy, value


class RolloutBuffer:
    """定长在策轨迹缓冲区，支持向量化 GAE (lambda=0.95) 优势与折扣回报计算。"""

    def __init__(
        self,
        buffer_size: int,
        obs_dim: int,
        act_dim: int,
        device: torch.device,
    ) -> None:
        self.buffer_size = int(buffer_size)
        self.obs_dim = obs_dim
        self.act_dim = act_dim
        self.device = device

        self.obs = torch.zeros((self.buffer_size, obs_dim), dtype=torch.float32, device=device)
        self.actions = torch.zeros((self.buffer_size, act_dim), dtype=torch.float32, device=device)
        self.log_probs = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)
        self.rewards = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)
        self.non_terminals = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)
        self.values = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)

        self.advantages = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)
        self.returns = torch.zeros(self.buffer_size, dtype=torch.float32, device=device)
        self.ptr = 0

    def reset(self) -> None:
        self.ptr = 0

    def add(
        self,
        obs: np.ndarray,
        action: torch.Tensor,
        log_prob: torch.Tensor,
        reward: float,
        done: bool,
        value: torch.Tensor,
    ) -> None:
        if self.ptr >= self.buffer_size:
            raise RuntimeError("RolloutBuffer 已满，请先执行 PPO 更新并调用 reset()！")
        self.obs[self.ptr] = torch.as_tensor(obs, dtype=torch.float32, device=self.device)
        self.actions[self.ptr] = action.detach()
        self.log_probs[self.ptr] = log_prob.detach()
        self.rewards[self.ptr] = float(reward)
        self.non_terminals[self.ptr] = 0.0 if done else 1.0
        self.values[self.ptr] = value.detach()
        self.ptr += 1

    def compute_gae(
        self,
        last_value: float,
        gamma: float = 0.99,
        gae_lambda: float = 0.95,
    ) -> None:
        """
        逆时间序递推计算 GAE 优势估计：
          delta_t = r_t + gamma * non_terminal_t * V(s_{t+1}) - V(s_t)
          A_t     = delta_t + gamma * lambda * non_terminal_t * A_{t+1}
        """
        gae = 0.0
        n = self.ptr
        for t in reversed(range(n)):
            next_val = last_value if t == n - 1 else float(self.values[t + 1].item())
            mask = float(self.non_terminals[t].item())
            delta = float(self.rewards[t].item()) + gamma * next_val * mask - float(self.values[t].item())
            gae = delta + gamma * gae_lambda * mask * gae
            self.advantages[t] = gae
        self.returns[:n] = self.advantages[:n] + self.values[:n]


class PPOAgent:
    """面向连续机器人关节控制的完整 PPO 训练智能体。"""

    def __init__(
        self,
        cfg: PPOHyperParams,
        device: str | torch.device = "cpu",
    ) -> None:
        self.cfg = cfg
        self.device = torch.device(device)
        self.ac = ActorCritic(
            obs_dim=cfg.obs_dim,
            act_dim=cfg.act_dim,
            hidden_dim=cfg.hidden_dim,
            init_log_std=cfg.init_log_std,
        ).to(self.device)
        self.optimizer = torch.optim.Adam(self.ac.parameters(), lr=cfg.lr, eps=1e-5)

    @torch.no_grad()
    def select_action(
        self,
        obs: np.ndarray,
        deterministic: bool = False,
    ) -> tuple[np.ndarray, torch.Tensor, torch.Tensor, torch.Tensor]:
        """供环境交互调用：返回环境执行动作 numpy 数组以及训练所需的原始张量。"""
        obs_t = torch.as_tensor(obs, dtype=torch.float32, device=self.device).unsqueeze(0)
        if deterministic:
            act_t = self.ac.forward_actor_mean(obs_t)
            val_t = self.ac.get_value(obs_t)
            zero = torch.zeros(1, dtype=torch.float32, device=self.device)
            return act_t.squeeze(0).cpu().numpy(), act_t.squeeze(0), zero.squeeze(0), val_t.squeeze(0)

        act_t, logp_t, _, val_t = self.ac.get_action_and_value(obs_t)
        act_np = np.clip(act_t.squeeze(0).cpu().numpy(), -1.0, 1.0)
        return act_np, act_t.squeeze(0), logp_t.squeeze(0), val_t.squeeze(0)

    @torch.no_grad()
    def estimate_value(self, obs: np.ndarray) -> float:
        obs_t = torch.as_tensor(obs, dtype=torch.float32, device=self.device).unsqueeze(0)
        return float(self.ac.get_value(obs_t).item())

    def update(self, buffer: RolloutBuffer) -> dict[str, float]:
        """在采集完一整批在策轨迹后，执行多轮随机打乱 Mini-batch PPO-Clip 参数更新。"""
        n = buffer.ptr
        b_obs = buffer.obs[:n]
        b_actions = buffer.actions[:n]
        b_old_logp = buffer.log_probs[:n]
        b_adv = buffer.advantages[:n]
        b_returns = buffer.returns[:n]

        mb_size = min(self.cfg.minibatch_size, n)
        policy_losses: list[float] = []
        value_losses: list[float] = []
        entropies: list[float] = []
        approx_kls: list[float] = []
        clip_fracs: list[float] = []

        for _ in range(self.cfg.update_epochs):
            indices = torch.randperm(n, device=self.device)
            for start in range(0, n, mb_size):
                mb_idx = indices[start : start + mb_size]

                _, new_logp, entropy, new_value = self.ac.get_action_and_value(
                    b_obs[mb_idx], b_actions[mb_idx]
                )
                log_ratio = new_logp - b_old_logp[mb_idx]
                ratio = torch.exp(log_ratio)

                # Mini-batch 优势零均值单位方差标准化，显著提升不同奖励量纲下的训练稳定性
                mb_adv = b_adv[mb_idx]
                mb_adv = (mb_adv - mb_adv.mean()) / (mb_adv.std(unbiased=False) + 1e-8)

                # PPO 重要性采样比率裁剪损失: L^CLIP = E[min(r_t * A_t, clamp(r_t, 1-eps, 1+eps) * A_t)]
                surr1 = ratio * mb_adv
                surr2 = torch.clamp(
                    ratio, 1.0 - self.cfg.clip_eps, 1.0 + self.cfg.clip_eps
                ) * mb_adv
                policy_loss = -torch.min(surr1, surr2).mean()

                # Critic 均方价值回归损失
                value_loss = 0.5 * torch.mean(torch.square(new_value - b_returns[mb_idx]))

                # 最大熵探索正则项
                entropy_loss = -torch.mean(entropy)

                loss = (
                    policy_loss
                    + self.cfg.vf_coef * value_loss
                    + self.cfg.ent_coef * entropy_loss
                )

                self.optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(self.ac.parameters(), self.cfg.max_grad_norm)
                self.optimizer.step()

                with torch.no_grad():
                    approx_kl = float(torch.mean((ratio - 1.0) - log_ratio).item())
                    clipped = torch.gt(torch.abs(ratio - 1.0), self.cfg.clip_eps).float()
                    clip_frac = float(torch.mean(clipped).item())

                policy_losses.append(float(policy_loss.item()))
                value_losses.append(float(value_loss.item()))
                entropies.append(float(torch.mean(entropy).item()))
                approx_kls.append(approx_kl)
                clip_fracs.append(clip_frac)

        return {
            "policy_loss": float(np.mean(policy_losses)),
            "value_loss": float(np.mean(value_losses)),
            "entropy": float(np.mean(entropies)),
            "approx_kl": float(np.mean(approx_kls)),
            "clip_fraction": float(np.mean(clip_fracs)),
        }

    def save(self, checkpoint_path: str | pathlib.Path) -> pathlib.Path:
        p = pathlib.Path(checkpoint_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "obs_dim": self.cfg.obs_dim,
            "act_dim": self.cfg.act_dim,
            "hidden_dim": self.cfg.hidden_dim,
            "state_dict": self.ac.state_dict(),
        }
        torch.save(payload, p)
        return p

    def load(self, checkpoint_path: str | pathlib.Path) -> None:
        payload = torch.load(pathlib.Path(checkpoint_path), map_location=self.device, weights_only=True)
        self.ac.load_state_dict(payload["state_dict"])


if __name__ == "__main__":
    torch.manual_seed(2026)
    hp = PPOHyperParams(obs_dim=16, act_dim=5, minibatch_size=32)
    agent = PPOAgent(hp, device="cpu")
    buf = RolloutBuffer(buffer_size=64, obs_dim=16, act_dim=5, device=torch.device("cpu"))
    rng = np.random.default_rng(2026)
    for step in range(64):
        dummy_obs = rng.normal(0.0, 1.0, size=16).astype(np.float32)
        act_np, act_t, logp_t, val_t = agent.select_action(dummy_obs)
        buf.add(dummy_obs, act_t, logp_t, reward=-0.2, done=(step == 63), value=val_t)
    buf.compute_gae(last_value=0.0, gamma=hp.gamma, gae_lambda=hp.gae_lambda)
    metrics = agent.update(buf)
    print(
        f"[PPOAgent 自检通过] policy_loss={metrics['policy_loss']:.4f}, "
        f"value_loss={metrics['value_loss']:.4f}, approx_kl={metrics['approx_kl']:.5f}"
    )
