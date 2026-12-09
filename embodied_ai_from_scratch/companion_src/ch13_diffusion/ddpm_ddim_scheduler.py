#!/usr/bin/env python3
"""
第 13 章：零黑盒手写扩散噪声调度器 (DDPM 100步 + DDIM 10步跳步加速) 与双峰绕障实验
================================================================================
核心数学公式：
  1. 前向任意时刻 t 一步闭合加噪 (重参数化高斯边缘分布)：
       q(x_t | x_0) = N(x_t; sqrt(alpha_bar_t) * x_0, (1 - alpha_bar_t) * I)
       x_t = sqrt(alpha_bar_t) * x_0 + sqrt(1 - alpha_bar_t) * eps,  eps ~ N(0, I)

  2. DDPM 100 步随机反向马尔可夫去噪步 (Ho et al., 2020)：
       x_0_pred = clip((x_t - sqrt(1 - alpha_bar_t) * eps_theta) / sqrt(alpha_bar_t), -1, 1)
       p_theta(x_{t-1} | x_t) = N(x_{t-1}; mu_tilde_t(x_t, x_0_pred), beta_tilde_t * I)

  3. DDIM 10 步确定性非马尔可夫跳步采样器 (Song et al., 2021, eta = 0)：
       从子序列 tau = [T-1, ..., 0] 跨步跳跃 (如 99 -> 89 -> ... -> 0 仅需 10 次网络前向！)：
       x_{t_prev} = sqrt(alpha_bar_{t_prev}) * x_0_pred + sqrt(1 - alpha_bar_{t_prev}) * eps_theta
     将推理延迟直接压缩 10 倍，使 10~30Hz 实时机器人闭环控制成为现实！

内置玩具对照实验 (`run_bimodal_obstacle_experiment`)：
  在正中间 (0, 0) 放置半径 R=0.35 的圆形障碍物，专家轨迹 50% 从上方左绕、50% 从下方右绕。
  定量证明：单步 MSE 回归输出条件均值必直撞中间障碍物 (碰撞率 100%)，而 DDIM 10 步完美分离左右双模态！
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def make_beta_schedule(
    num_train_timesteps: int = 100,
    schedule_type: str = "cosine",
    beta_start: float = 1e-4,
    beta_end: float = 0.02,
) -> torch.Tensor:
    """
    构建扩散方差调度表 beta_t in (0, 1)：
      - 'linear': 经典线性递增 [beta_start, beta_end]
      - 'cosine': Nichol & Dhariwal 平方余弦 alpha_bar 调度，在机器人低维连续动作空间表现显著更优！
    """
    if schedule_type == "linear":
        return torch.linspace(beta_start, beta_end, num_train_timesteps, dtype=torch.float32)

    if schedule_type == "cosine":
        s = 0.008
        steps = num_train_timesteps + 1
        t = torch.linspace(0, num_train_timesteps, steps, dtype=torch.float64) / num_train_timesteps
        alphas_cumprod = torch.cos(((t + s) / (1.0 + s)) * math.pi * 0.5) ** 2
        alphas_cumprod = alphas_cumprod / alphas_cumprod[0]
        betas = 1.0 - (alphas_cumprod[1:] / alphas_cumprod[:-1])
        return torch.clamp(betas, min=1e-4, max=0.999).to(torch.float32)

    raise ValueError(f"未知的噪声调度类型: {schedule_type} (支持 'cosine' 或 'linear')")


class NoiseScheduler(nn.Module):
    """自包含 DDPM / DDIM 扩散调度器 (所有系数注册为 buffer，自动跟随模型切换 CPU / CUDA)。"""

    def __init__(
        self,
        num_train_timesteps: int = 100,
        schedule_type: str = "cosine",
        clip_sample: bool = True,
        clip_range: float = 1.0,
    ) -> None:
        super().__init__()
        self.num_train_timesteps = num_train_timesteps
        self.schedule_type = schedule_type
        self.clip_sample = clip_sample
        self.clip_range = clip_range

        betas = make_beta_schedule(num_train_timesteps, schedule_type=schedule_type)
        alphas = 1.0 - betas
        alphas_cumprod = torch.cumprod(alphas, dim=0)
        alphas_cumprod_prev = torch.cat(
            [torch.ones(1, dtype=torch.float32), alphas_cumprod[:-1]], dim=0
        )

        self.register_buffer("betas", betas)
        self.register_buffer("alphas", alphas)
        self.register_buffer("alphas_cumprod", alphas_cumprod)
        self.register_buffer("alphas_cumprod_prev", alphas_cumprod_prev)

        self.register_buffer("sqrt_alphas_cumprod", torch.sqrt(alphas_cumprod))
        self.register_buffer("sqrt_one_minus_alphas_cumprod", torch.sqrt(1.0 - alphas_cumprod))

        # DDPM 后验分布 q(x_{t-1} | x_t, x_0) 均值系数与真实方差 beta_tilde_t
        posterior_variance = betas * (1.0 - alphas_cumprod_prev) / (1.0 - alphas_cumprod)
        self.register_buffer("posterior_variance", torch.clamp(posterior_variance, min=1e-20))
        self.register_buffer(
            "posterior_mean_coef1",
            betas * torch.sqrt(alphas_cumprod_prev) / (1.0 - alphas_cumprod),
        )
        self.register_buffer(
            "posterior_mean_coef2",
            (1.0 - alphas_cumprod_prev) * torch.sqrt(alphas) / (1.0 - alphas_cumprod),
        )

    def _expand_to_sample(self, coeff_1d: torch.Tensor, target_shape: torch.Size) -> torch.Tensor:
        """将 (B,) 系数张量自动扩展为 (B, 1, 1, ...) 以广播匹配任意动作块形状。"""
        out = coeff_1d
        while out.ndim < len(target_shape):
            out = out.unsqueeze(-1)
        return out

    def add_noise(
        self,
        x_0: torch.Tensor,
        noise: torch.Tensor,
        timesteps: torch.Tensor,
    ) -> torch.Tensor:
        """前向一步加噪: x_t = sqrt(alpha_bar_t) * x_0 + sqrt(1 - alpha_bar_t) * noise。"""
        s_a = self._expand_to_sample(self.sqrt_alphas_cumprod[timesteps], x_0.shape)
        s_1ma = self._expand_to_sample(self.sqrt_one_minus_alphas_cumprod[timesteps], x_0.shape)
        return s_a * x_0 + s_1ma * noise

    def predict_x0_from_eps(
        self,
        x_t: torch.Tensor,
        eps_pred: torch.Tensor,
        t_index: int,
    ) -> torch.Tensor:
        """由当前带噪样本 x_t 与预测噪声 eps_pred 反推干净动作估计 x_0_hat。"""
        sqrt_ab = self.sqrt_alphas_cumprod[t_index]
        sqrt_1mab = self.sqrt_one_minus_alphas_cumprod[t_index]
        x0_hat = (x_t - sqrt_1mab * eps_pred) / torch.clamp(sqrt_ab, min=1e-8)
        if self.clip_sample:
            x0_hat = torch.clamp(x0_hat, -self.clip_range, self.clip_range)
        return x0_hat

    def step_ddpm(
        self,
        eps_pred: torch.Tensor,
        t_index: int,
        x_t: torch.Tensor,
        generator: torch.Generator | None = None,
    ) -> torch.Tensor:
        """执行单步 DDPM 随机反向采样: x_t -> x_{t-1}。"""
        x0_hat = self.predict_x0_from_eps(x_t, eps_pred, t_index)
        mean = (
            self.posterior_mean_coef1[t_index] * x0_hat
            + self.posterior_mean_coef2[t_index] * x_t
        )
        if t_index == 0:
            return mean

        if generator is not None:
            z = torch.randn(x_t.shape, dtype=x_t.dtype, device=x_t.device, generator=generator)
        else:
            z = torch.randn_like(x_t)
        std = torch.sqrt(self.posterior_variance[t_index])
        return mean + std * z

    def get_ddim_timesteps(self, num_inference_steps: int = 10) -> list[int]:
        """生成均匀跨步的 DDIM 反向时间步序列，如 T=100, K=10 -> [90, 80, ..., 10, 0] 或含首尾均匀序列。"""
        if num_inference_steps > self.num_train_timesteps:
            raise ValueError("DDIM 推理步数不能超过训练总步数！")
        raw = np.linspace(0, self.num_train_timesteps - 1, num_inference_steps)
        steps = sorted({int(round(v)) for v in raw}, reverse=True)
        return steps

    def step_ddim(
        self,
        eps_pred: torch.Tensor,
        t_curr: int,
        t_prev: int,
        x_t: torch.Tensor,
        eta: float = 0.0,
    ) -> torch.Tensor:
        """
        执行单步 DDIM 跳步更新: x_{t_curr} -> x_{t_prev}。
        当 t_prev < 0 时代表抵达干净终点 x_0；默认 eta = 0.0 为 100% 确定性常微分方程积分步。
        """
        alpha_bar_t = self.alphas_cumprod[t_curr]
        alpha_bar_prev = (
            self.alphas_cumprod[t_prev]
            if t_prev >= 0
            else torch.tensor(1.0, dtype=x_t.dtype, device=x_t.device)
        )

        x0_hat = self.predict_x0_from_eps(x_t, eps_pred, t_curr)
        # 若开启 clip_sample，根据裁剪后的 x0_hat 重新对齐等效方向 eps_eff，确保 DDIM 轨迹严格收敛
        eps_eff = (x_t - torch.sqrt(alpha_bar_t) * x0_hat) / torch.clamp(
            torch.sqrt(1.0 - alpha_bar_t), min=1e-8
        )

        if eta > 0.0 and t_prev >= 0:
            sigma_t = eta * torch.sqrt(
                (1.0 - alpha_bar_prev)
                / torch.clamp(1.0 - alpha_bar_t, min=1e-8)
                * (1.0 - alpha_bar_t / torch.clamp(alpha_bar_prev, min=1e-8))
            )
            noise = torch.randn_like(x_t)
        else:
            sigma_t = torch.tensor(0.0, dtype=x_t.dtype, device=x_t.device)
            noise = torch.zeros_like(x_t)

        dir_xt_coef = torch.sqrt(torch.clamp(1.0 - alpha_bar_prev - sigma_t ** 2, min=0.0))
        x_prev = torch.sqrt(alpha_bar_prev) * x0_hat + dir_xt_coef * eps_eff + sigma_t * noise
        return x_prev


# ==============================================================================
# 二维“双分支绕障双峰轨迹分布”玩具对照实验 (直观揭示为什么多模态必须用扩散策略)
# ==============================================================================


def generate_bimodal_avoidance_trajectories(
    num_samples: int = 512,
    horizon: int = 16,
    seed: int = 42,
) -> np.ndarray:
    """
    构造从起点 (-0.85, 0.0) 到终点 (+0.85, 0.0) 绕过中心 (0, 0) 半径 R=0.35 圆柱障碍物的双峰轨迹集：
      - 分支 A (50%): 上弧线 y(s) = +0.68 * sin(pi * s) + 微小扰动
      - 分支 B (50%): 下弧线 y(s) = -0.68 * sin(pi * s) + 微小扰动
    所有坐标严格落在 [-1, 1] 内，形状: (num_samples, horizon, 2)。
    """
    rng = np.random.default_rng(seed)
    s = np.linspace(0.0, 1.0, horizon, dtype=np.float32)
    x_base = -0.85 + 1.70 * s

    trajs = np.zeros((num_samples, horizon, 2), dtype=np.float32)
    for i in range(num_samples):
        sign = 1.0 if (i % 2 == 0) else -1.0
        amp = sign * float(rng.uniform(0.60, 0.76))
        y_arc = amp * np.sin(math.pi * s)
        trajs[i, :, 0] = x_base + rng.normal(0.0, 0.01, size=horizon)
        trajs[i, :, 1] = y_arc + rng.normal(0.0, 0.015, size=horizon)
    return np.clip(trajs, -1.0, 1.0)


class ToyDenoiseMLP(nn.Module):
    """用于二维玩具轨迹集 (H, 2) 的轻量去噪网络 eps_theta(x_t, t, start_xy)。"""

    def __init__(self, horizon: int = 16, hidden_dim: int = 256) -> None:
        super().__init__()
        self.horizon = horizon
        in_dim = horizon * 2 + 2 + 16  # 展平轨迹 + 起点坐标(2) + 正弦时间嵌入(16)
        self.net = nn.Sequential(
            nn.Linear(in_dim, hidden_dim),
            nn.SiLU(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.SiLU(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.SiLU(),
            nn.Linear(hidden_dim, horizon * 2),
        )

    def _time_emb(self, t: torch.Tensor) -> torch.Tensor:
        half = 8
        freqs = torch.exp(
            torch.arange(half, dtype=torch.float32, device=t.device) * (-math.log(1000.0) / half)
        )
        args = t.float().unsqueeze(-1) * freqs.unsqueeze(0)
        return torch.cat([torch.sin(args), torch.cos(args)], dim=-1)

    def forward(self, x_t: torch.Tensor, t: torch.Tensor, cond_start: torch.Tensor) -> torch.Tensor:
        B = x_t.size(0)
        flat = x_t.reshape(B, -1)
        temb = self._time_emb(t)
        inp = torch.cat([flat, cond_start, temb], dim=-1)
        return self.net(inp).reshape(B, self.horizon, 2)


def check_obstacle_collision(trajs: np.ndarray, obs_radius: float = 0.35) -> tuple[float, int, int]:
    """
    统计一批轨迹 (N, H, 2) 中：
      1. 撞入中心圆形障碍物 (||p|| < obs_radius) 的碰撞比例 (%)；
      2. 成功从上方左绕 (y_mid > +0.35) 与下方右绕 (y_mid < -0.35) 的样本计数。
    """
    dists = np.linalg.norm(trajs, axis=-1)  # (N, H)
    collided = np.any(dists < obs_radius, axis=-1)  # (N,)
    collision_rate = 100.0 * float(np.mean(collided))

    mid_idx = trajs.shape[1] // 2
    y_mid = trajs[:, mid_idx, 1]
    upper_count = int(np.sum((~collided) & (y_mid > obs_radius)))
    lower_count = int(np.sum((~collided) & (y_mid < -obs_radius)))
    return collision_rate, upper_count, lower_count


def run_bimodal_obstacle_experiment(quick: bool = False) -> None:
    """运行单步 MSE 回归 vs. DDPM(100步) vs. DDIM(10步) 双峰绕障对比实验。"""
    torch.manual_seed(2026)
    np.random.seed(2026)

    horizon = 16
    obs_radius = 0.35
    num_data = 256 if quick else 600
    train_steps = 220 if quick else 600

    gt_trajs_np = generate_bimodal_avoidance_trajectories(num_samples=num_data, horizon=horizon)
    gt_trajs = torch.from_numpy(gt_trajs_np)
    # 所有样本共享相同初始观测: 起点 (-0.85, 0.0)
    cond_starts = gt_trajs[:, 0, :].clone()

    # 1. 训练传统 MSE 直接回归器 f_mse(start_xy) -> traj
    mse_reg = nn.Sequential(
        nn.Linear(2, 128),
        nn.SiLU(),
        nn.Linear(128, 128),
        nn.SiLU(),
        nn.Linear(128, horizon * 2),
    )
    opt_mse = torch.optim.AdamW(mse_reg.parameters(), lr=2e-3)
    for _ in range(train_steps // 2):
        idx = torch.randint(0, num_data, (64,))
        pred = mse_reg(cond_starts[idx]).reshape(-1, horizon, 2)
        loss = F.mse_loss(pred, gt_trajs[idx])
        opt_mse.zero_grad()
        loss.backward()
        opt_mse.step()

    # 2. 训练扩散去噪网络
    scheduler = NoiseScheduler(num_train_timesteps=100, schedule_type="cosine")
    denoiser = ToyDenoiseMLP(horizon=horizon, hidden_dim=256)
    opt_diff = torch.optim.AdamW(denoiser.parameters(), lr=2e-3)

    for _ in range(train_steps):
        idx = torch.randint(0, num_data, (64,))
        x0 = gt_trajs[idx]
        c = cond_starts[idx]
        t = torch.randint(0, scheduler.num_train_timesteps, (64,), dtype=torch.long)
        noise = torch.randn_like(x0)
        xt = scheduler.add_noise(x0, noise, t)

        eps_pred = denoiser(xt, t, c)
        loss_d = F.mse_loss(eps_pred, noise)
        opt_diff.zero_grad()
        loss_d.backward()
        opt_diff.step()

    # 3. 采样 40 条测试轨迹并统计碰撞率与模态覆盖度
    N_eval = 40
    test_cond = torch.tensor([[-0.85, 0.0]], dtype=torch.float32).repeat(N_eval, 1)

    with torch.no_grad():
        # (A) MSE 回归推理
        mse_samples = mse_reg(test_cond).reshape(N_eval, horizon, 2).numpy()

        # (B) DDPM 100 步随机采样
        t0 = time.perf_counter()
        x_ddpm = torch.randn(N_eval, horizon, 2)
        for t_idx in reversed(range(scheduler.num_train_timesteps)):
            t_batch = torch.full((N_eval,), t_idx, dtype=torch.long)
            eps_p = denoiser(x_ddpm, t_batch, test_cond)
            x_ddpm = scheduler.step_ddpm(eps_p, t_idx, x_ddpm)
        ddpm_ms = (time.perf_counter() - t0) * 1000.0
        ddpm_samples = x_ddpm.numpy()

        # (C) DDIM 10 步确定性跳步采样
        t1 = time.perf_counter()
        x_ddim = torch.randn(N_eval, horizon, 2)
        ddim_steps = scheduler.get_ddim_timesteps(num_inference_steps=10)
        for i, t_curr in enumerate(ddim_steps):
            t_prev = ddim_steps[i + 1] if (i + 1) < len(ddim_steps) else -1
            t_batch = torch.full((N_eval,), t_curr, dtype=torch.long)
            eps_p = denoiser(x_ddim, t_batch, test_cond)
            x_ddim = scheduler.step_ddim(eps_p, t_curr, t_prev, x_ddim, eta=0.0)
        ddim_ms = (time.perf_counter() - t1) * 1000.0
        ddim_samples = x_ddim.numpy()

    mse_col, mse_up, mse_low = check_obstacle_collision(mse_samples, obs_radius)
    ddpm_col, ddpm_up, ddpm_low = check_obstacle_collision(ddpm_samples, obs_radius)
    ddim_col, ddim_up, ddim_low = check_obstacle_collision(ddim_samples, obs_radius)

    print("=" * 82)
    print(" 第 13 章 双分支绕障多模态轨迹实验 (中心障碍物半径 R=0.35, 评估采样 N=40)")
    print("-" * 82)
    print(
        f"1. 单步 MSE 回归 (取条件期望平均) : 撞障率 = {mse_col:5.1f}% | "
        f"左绕分支={mse_up:2d}, 右绕分支={mse_low:2d} (中点 y_mid={mse_samples[0, horizon//2, 1]:+.3f})"
    )
    print(
        f"2. DDPM 100 步反向去噪采样        : 撞障率 = {ddpm_col:5.1f}% | "
        f"左绕分支={ddpm_up:2d}, 右绕分支={ddpm_low:2d} | 耗时 {ddpm_ms:6.2f} ms"
    )
    print(
        f"3. DDIM  10 步跳步确定性采样      : 撞障率 = {ddim_col:5.1f}% | "
        f"左绕分支={ddim_up:2d}, 右绕分支={ddim_low:2d} | 耗时 {ddim_ms:6.2f} ms "
        f"(提速 {ddpm_ms / max(ddim_ms, 1e-3):.1f}x!)"
    )
    print("=" * 82)


def main() -> None:
    parser = argparse.ArgumentParser(description="手写 DDPM/DDIM 扩散调度器与双峰绕障玩具实验")
    parser.add_argument("--quick", action="store_true", help="快速冒烟实验模式")
    args = parser.parse_args()
    run_bimodal_obstacle_experiment(quick=args.quick)


if __name__ == "__main__":
    main()
