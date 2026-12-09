#!/usr/bin/env python3
"""
第 11 章：SO-100 三维目标触达 PPO 训练、定量评估与归一化统计量导出脚本
================================================================================
用法示例：
  1. 完整训练 (Y7000 GTX 1060 FP32 / Win11 RTX 4060)：
     python ch11_ppo/train_and_eval_ppo.py --total-steps 81920
  2. 快速冒烟验证 (数秒内走通完整训练 -> 权重保存 -> ActionStateNormalizer 导出 -> 评估)：
     python ch11_ppo/train_and_eval_ppo.py --quick
"""

from __future__ import annotations

import argparse
import pathlib
import sys
import time

import numpy as np
import torch

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from common.normalizer import ActionStateNormalizer
from ppo_agent import PPOAgent, PPOHyperParams, RolloutBuffer
from so100_reach_env import SO100ReachEnv

DEFAULT_CKPT_DIR = pathlib.Path(__file__).resolve().parent / "checkpoints"


def resolve_compute_device(requested: str) -> torch.device:
    """根据硬件环境解析计算设备；遵循 CONVENTIONS.md 对 Pascal sm_61 统一使用 FP32。"""
    if requested != "auto":
        return torch.device(requested)
    if torch.cuda.is_available():
        return torch.device("cuda")
    return torch.device("cpu")


def evaluate_policy(
    agent: PPOAgent,
    normalizer: ActionStateNormalizer,
    num_episodes: int = 10,
    seed: int = 9000,
) -> dict[str, float]:
    """在确定性策略下评估平均末端触达误差 (mm)、平均回合回报与成功率 (%)。"""
    eval_env = SO100ReachEnv(enable_domain_rand=False, max_episode_steps=120)
    final_distances: list[float] = []
    episode_returns: list[float] = []
    successes: list[float] = []

    try:
        for ep in range(num_episodes):
            obs, info = eval_env.reset(seed=seed + ep)
            ep_ret = 0.0
            ever_succeeded = bool(info.get("is_success", False))
            while True:
                norm_obs = normalizer.normalize_state(obs).astype(np.float32)
                act_np, _, _, _ = agent.select_action(norm_obs, deterministic=True)
                obs, rew, term, trunc, info = eval_env.step(act_np)
                ep_ret += rew
                if info.get("is_success", False):
                    ever_succeeded = True
                if term or trunc:
                    break
            final_distances.append(float(info["distance"]))
            episode_returns.append(ep_ret)
            successes.append(1.0 if ever_succeeded else 0.0)
    finally:
        eval_env.close()

    return {
        "mean_return": float(np.mean(episode_returns)),
        "mean_final_dist_mm": float(np.mean(final_distances) * 1000.0),
        "success_rate_pct": float(np.mean(successes) * 100.0),
    }


def build_initial_normalizer(env: SO100ReachEnv, seed: int = 42) -> ActionStateNormalizer:
    """先用短随机预热轨迹估计观测与物理关节目标位置的均值/标准差，锁定部署反归一化尺度。"""
    obs_samples: list[np.ndarray] = []
    phys_q6_samples: list[np.ndarray] = []
    rng = np.random.default_rng(seed)

    obs, _ = env.reset(seed=seed)
    for _ in range(256):
        obs_samples.append(obs.copy())
        rand_act = rng.uniform(-1.0, 1.0, size=env.ACT_DIM).astype(np.float32)
        obs, _, term, trunc, info = env.step(rand_act)
        q5 = np.asarray(info["target_q5"], dtype=np.float64)
        phys_q6_samples.append(np.concatenate([q5, [0.010]]))
        if term or trunc:
            obs, _ = env.reset()

    normalizer = ActionStateNormalizer(mode="gaussian")
    normalizer.fit(
        states=np.stack(obs_samples, axis=0),
        actions=np.stack(phys_q6_samples, axis=0),
    )
    return normalizer


def train_ppo(
    total_steps: int = 40960,
    rollout_steps: int = 1024,
    enable_domain_rand: bool = True,
    seed: int = 2026,
    device_str: str = "auto",
    save_dir: str | pathlib.Path = DEFAULT_CKPT_DIR,
    eval_episodes: int = 10,
) -> dict[str, float]:
    np.random.seed(seed)
    torch.manual_seed(seed)
    device = resolve_compute_device(device_str)
    torch.set_float32_matmul_precision("high")

    out_dir = pathlib.Path(save_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    env = SO100ReachEnv(enable_domain_rand=enable_domain_rand, max_episode_steps=120)
    normalizer = build_initial_normalizer(env, seed=seed)

    hp = PPOHyperParams(
        obs_dim=SO100ReachEnv.OBS_DIM,
        act_dim=SO100ReachEnv.ACT_DIM,
        hidden_dim=128,
        lr=3e-4,
        gamma=0.99,
        gae_lambda=0.95,
        clip_eps=0.20,
        update_epochs=10,
        minibatch_size=min(128, rollout_steps),
    )
    agent = PPOAgent(hp, device=device)
    buffer = RolloutBuffer(
        buffer_size=rollout_steps,
        obs_dim=hp.obs_dim,
        act_dim=hp.act_dim,
        device=device,
    )

    num_updates = max(1, total_steps // rollout_steps)
    obs, _ = env.reset(seed=seed)
    ep_return = 0.0
    recent_returns: list[float] = []
    collected_states: list[np.ndarray] = []
    collected_q6_cmds: list[np.ndarray] = []

    t0 = time.perf_counter()
    print(
        f"[PPO Train] 设备={device} | 总步数={num_updates * rollout_steps} | "
        f"单轮采样={rollout_steps} | Sim2Real域随机化={enable_domain_rand}"
    )

    try:
        for update_idx in range(1, num_updates + 1):
            buffer.reset()
            # 线性学习率退火，减小后期策略震荡
            frac = 1.0 - (update_idx - 1.0) / float(num_updates)
            agent.optimizer.param_groups[0]["lr"] = hp.lr * max(frac, 0.1)

            for _ in range(rollout_steps):
                collected_states.append(obs.copy())
                norm_obs = normalizer.normalize_state(obs).astype(np.float32)
                act_np, act_t, logp_t, val_t = agent.select_action(norm_obs, deterministic=False)

                next_obs, reward, terminated, truncated, info = env.step(act_np)
                done = bool(terminated or truncated)

                # 若仅因时间上限截断而非真正物理吸收态，需加上截断时刻的折扣自举价值修正
                effective_reward = float(reward)
                if truncated and not terminated:
                    norm_next = normalizer.normalize_state(next_obs).astype(np.float32)
                    boot_v = agent.estimate_value(norm_next)
                    effective_reward += hp.gamma * boot_v

                buffer.add(
                    obs=norm_obs,
                    action=act_t,
                    log_prob=logp_t,
                    reward=effective_reward,
                    done=done,
                    value=val_t,
                )

                q5_cmd = np.asarray(info["target_q5"], dtype=np.float64)
                collected_q6_cmds.append(np.concatenate([q5_cmd, [0.010]]))

                ep_return += float(reward)
                if done:
                    recent_returns.append(ep_return)
                    ep_return = 0.0
                    obs, _ = env.reset()
                else:
                    obs = next_obs

            norm_last = normalizer.normalize_state(obs).astype(np.float32)
            last_val = agent.estimate_value(norm_last)
            buffer.compute_gae(last_value=last_val, gamma=hp.gamma, gae_lambda=hp.gae_lambda)
            metrics = agent.update(buffer)

            if update_idx == 1 or update_idx % max(1, num_updates // 8) == 0 or update_idx == num_updates:
                avg_ret = float(np.mean(recent_returns[-20:])) if recent_returns else ep_return
                fps = int((update_idx * rollout_steps) / max(time.perf_counter() - t0, 1e-6))
                print(
                    f"  [Update {update_idx:03d}/{num_updates:03d}] "
                    f"avg_return={avg_ret:7.2f} | pi_loss={metrics['policy_loss']:7.4f} | "
                    f"vf_loss={metrics['value_loss']:7.4f} | kl={metrics['approx_kl']:.4f} | fps={fps}"
                )
    finally:
        env.close()

    # 保存 PPO Actor-Critic 权重与部署归一化器 JSON
    ckpt_path = out_dir / "ppo_reach_actor_critic.pt"
    norm_path = out_dir / "ppo_reach_normalizer.json"
    agent.save(ckpt_path)

    # 保存与训练观测尺度严格一致的统计量（更新动作分布以便输出 C++ robot_so100.cfg 参考配置）
    export_norm = ActionStateNormalizer(mode="gaussian")
    export_norm.fit(
        states=np.stack(collected_states[-min(len(collected_states), 4096) :], axis=0),
        actions=np.stack(collected_q6_cmds[-min(len(collected_q6_cmds), 4096) :], axis=0),
    )
    # 锁定训练时实际喂给 Actor 的观测均值/方差，保证评估与部署 100% 零偏移
    export_norm.state_mean = normalizer.state_mean.copy()
    export_norm.state_std = normalizer.state_std.copy()
    export_norm.save(norm_path)

    eval_stats = evaluate_policy(agent, export_norm, num_episodes=eval_episodes, seed=seed + 500)
    print(
        f"[PPO Eval] 评估 {eval_episodes} 回合 | 平均回报={eval_stats['mean_return']:.2f} | "
        f"末端平均残余距离={eval_stats['mean_final_dist_mm']:.1f} mm | "
        f"触达成功率={eval_stats['success_rate_pct']:.1f}%"
    )
    print(f"[Saved] 模型权重: {ckpt_path}")
    print(f"[Saved] 归一化器: {norm_path}")
    return eval_stats


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 空间触达 PPO+GAE 训练与评估脚本")
    parser.add_argument("--total-steps", type=int, default=40960, help="总环境交互步数 (默认: 40960)")
    parser.add_argument("--rollout-steps", type=int, default=1024, help="每次 PPO 更新采集的步数")
    parser.add_argument("--seed", type=int, default=2026, help="随机种子")
    parser.add_argument("--device", type=str, default="auto", choices=["auto", "cpu", "cuda"], help="计算设备")
    parser.add_argument("--no-domain-rand", action="store_true", help="关闭 Sim2Real 域随机化做消融对比")
    parser.add_argument("--save-dir", type=str, default=str(DEFAULT_CKPT_DIR), help="权重与归一化器保存目录")
    parser.add_argument("--quick", action="store_true", help="快速冒烟测试模式 (2048 步快速走通全流程)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    total_steps = 2048 if args.quick else args.total_steps
    rollout_steps = 512 if args.quick else args.rollout_steps
    eval_eps = 4 if args.quick else 12
    train_ppo(
        total_steps=total_steps,
        rollout_steps=rollout_steps,
        enable_domain_rand=(not args.no_domain_rand),
        seed=args.seed,
        device_str=args.device,
        save_dir=args.save_dir,
        eval_episodes=eval_eps,
    )


if __name__ == "__main__":
    main()
