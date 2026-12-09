#!/usr/bin/env python3
"""
第 13 章：Diffusion Policy 完整训练、EMA 权重平滑、DDIM 10步闭环仿真与 ONNX 单步去噪导出
================================================================================
工业级实战细节：
  1. 指数移动平均 (EMA, Exponential Moving Average)：
     扩散模型对网络高频权重振荡高度敏感。我们在每个梯度步后维护影子权重：
       theta_ema <- decay * theta_ema + (1 - decay) * theta
     闭环推理与导出 ONNX 时一律使用 `ema_policy`，轨迹平滑度与成功率显著高于裸权重！
  2. 滚动时域控制 (Receding Horizon Control, RHC)：
     每次观测通过 DDIM 10 步预测未来 `H = 16` 步动作块，实际闭环连续执行前 `T_a = 8` 步后再触发下一次推理，
     兼顾抗延迟连贯性与实时视觉纠偏响应，将平均单步均摊推理开销再降 8 倍！
  3. 零前置依赖开箱即跑：
     若第 12 章 HDF5 数据集尚未存在，自动触发 `collect_expert_dataset` 现场采集。
"""

from __future__ import annotations

import argparse
import copy
import sys
import time
from pathlib import Path

import h5py
import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.scripted_expert_collector import (
    DEFAULT_DATASET_PATH,
    collect_expert_dataset,
)
from ch12_imitation.train_bc_and_act import HDF5ChunkDataset, select_compute_device
from ch13_diffusion.diffusion_policy_unet1d import ConditionalUnet1D, DiffusionPolicy
from common.mujoco_env import SO100TabletopSim
from common.normalizer import ActionStateNormalizer

DEFAULT_DIFF_CKPT_DIR = Path(__file__).resolve().parent / "checkpoints"


class EMAModel:
    """轻量级无第三方依赖的模型参数指数移动平均维护器。"""

    def __init__(self, model: nn.Module, decay: float = 0.995) -> None:
        self.decay = decay
        self.shadow_model = copy.deepcopy(model).eval()
        for p in self.shadow_model.parameters():
            p.requires_grad_(False)

    @torch.no_grad()
    def step(self, live_model: nn.Module) -> None:
        for s_param, l_param in zip(self.shadow_model.parameters(), live_model.parameters()):
            s_param.data.mul_(self.decay).add_(l_param.data, alpha=1.0 - self.decay)
        for s_buf, l_buf in zip(self.shadow_model.buffers(), live_model.buffers()):
            s_buf.data.copy_(l_buf.data)


class SingleDenoiseStepONNXWrapper(nn.Module):
    """
    供边缘 C++17 ONNX Runtime 循环调用 DDIM 步的单步去噪静态图包装器：
      输入: noisy_action (B, H, 6), timestep (B,), global_cond (B, D_cond)
      输出: eps_pred (B, H, 6)
    """

    def __init__(self, unet: ConditionalUnet1D) -> None:
        super().__init__()
        self.unet = unet

    def forward(
        self,
        noisy_action: torch.Tensor,
        timestep: torch.Tensor,
        global_cond: torch.Tensor,
    ) -> torch.Tensor:
        return self.unet(noisy_action, timestep, global_cond)


def evaluate_diffusion_closed_loop(
    sim: SO100TabletopSim,
    policy: DiffusionPolicy,
    normalizer: ActionStateNormalizer,
    device: torch.device,
    ddim_steps: int = 10,
    action_horizon: int = 8,
    num_episodes: int = 3,
    max_steps: int = 120,
    seed: int = 2026,
) -> dict[str, float]:
    """在 SO100TabletopSim 中使用 DDIM 滚动时域控制执行闭环抓取评测。"""
    policy.eval()
    rng = np.random.default_rng(seed)

    lift_count = 0
    place_count = 0
    infer_times_ms: list[float] = []
    jerk_list: list[float] = []

    for _ in range(num_episodes):
        obs = sim.reset(rng=rng)
        lifted = False
        exec_queue: list[np.ndarray] = []
        traj_cmds: list[np.ndarray] = []

        for _step in range(max_steps):
            if not exec_queue:
                q_norm = normalizer.normalize_state(obs["qpos"]).astype(np.float32)
                q_t = torch.from_numpy(q_norm).unsqueeze(0).to(device)
                top_t = (
                    torch.from_numpy(
                        np.transpose(obs["top_rgb"], (2, 0, 1)).astype(np.float32) / 255.0
                    )
                    .unsqueeze(0)
                    .to(device)
                )
                wrist_t = (
                    torch.from_numpy(
                        np.transpose(obs["wrist_rgb"], (2, 0, 1)).astype(np.float32) / 255.0
                    )
                    .unsqueeze(0)
                    .to(device)
                )

                t_infer0 = time.perf_counter()
                chunk_norm = (
                    policy.sample_action_chunk(
                        q_t, top_t, wrist_t, num_inference_steps=ddim_steps, use_ddim=True
                    )
                    .squeeze(0)
                    .cpu()
                    .numpy()
                )
                infer_times_ms.append((time.perf_counter() - t_infer0) * 1000.0)

                chunk_phys = normalizer.unnormalize_action(chunk_norm)
                take_n = min(action_horizon, chunk_phys.shape[0])
                exec_queue = [chunk_phys[i] for i in range(take_n)]

            cmd = exec_queue.pop(0)
            traj_cmds.append(cmd.copy())
            obs = sim.step_position_ctrl(cmd, n_substeps=10)
            if sim.is_cube_lifted():
                lifted = True

        if lifted:
            lift_count += 1
        if sim.is_cube_in_tray():
            place_count += 1

        traj_arr = np.stack(traj_cmds, axis=0)
        jerk_list.append(float(np.mean(np.diff(traj_arr, n=3, axis=0) ** 2)))

    return {
        "lift_rate": 100.0 * lift_count / max(num_episodes, 1),
        "place_rate": 100.0 * place_count / max(num_episodes, 1),
        "avg_ddim_latency_ms": float(np.mean(infer_times_ms)) if infer_times_ms else 0.0,
        "mean_sq_jerk": float(np.mean(jerk_list)),
    }


def try_export_unet_onnx(
    policy: DiffusionPolicy,
    onnx_path: Path,
    vis_dim: int,
) -> bool:
    """将单步去噪网络导出为 ONNX，供 C++ 端在微秒级循环内执行 10 步 DDIM 迭代。"""
    wrapper = SingleDenoiseStepONNXWrapper(policy.unet).to("cpu").eval()
    dummy_noisy = torch.zeros(1, policy.chunk_size, policy.action_dim, dtype=torch.float32)
    dummy_t = torch.tensor([50], dtype=torch.long)
    dummy_cond = torch.zeros(1, vis_dim, dtype=torch.float32)

    try:
        torch.onnx.export(
            wrapper,
            (dummy_noisy, dummy_t, dummy_cond),
            str(onnx_path),
            input_names=["noisy_action", "timestep", "global_cond"],
            output_names=["eps_pred"],
            opset_version=17,
            do_constant_folding=True,
        )
        return True
    except Exception as exc:
        print(f"[ONNX-Export] 提示：当前环境缺少可选 onnx 导出依赖，跳过导出 ({exc})")
        return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="训练 SO-100 Diffusion Policy 并执行 DDIM 闭环评估")
    parser.add_argument("--dataset", type=str, default=str(DEFAULT_DATASET_PATH), help="HDF5 数据集路径")
    parser.add_argument("--ckpt-dir", type=str, default=str(DEFAULT_DIFF_CKPT_DIR), help="模型输出目录")
    parser.add_argument("--chunk-size", type=int, default=16, help="预测动作时域长度 H (需为4的倍数)")
    parser.add_argument("--action-horizon", type=int, default=8, help="每次推理实际滚动执行步数 T_a")
    parser.add_argument("--ddim-steps", type=int, default=10, help="DDIM 反向跳步采样次数")
    parser.add_argument("--epochs", type=int, default=35, help="训练轮数")
    parser.add_argument("--batch-size", type=int, default=32, help="小批量大小")
    parser.add_argument("--lr", type=float, default=2e-4, help="AdamW 学习率")
    parser.add_argument("--eval-episodes", type=int, default=5, help="闭环评估回合数")
    parser.add_argument("--quick", action="store_true", help="快速冒烟训练与评估模式")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    torch.manual_seed(2026)
    np.random.seed(2026)

    dataset_path = Path(args.dataset)
    ckpt_dir = Path(args.ckpt_dir)
    ckpt_dir.mkdir(parents=True, exist_ok=True)

    if not dataset_path.exists():
        auto_eps = 3 if args.quick else 20
        print(f"[TrainDiffusion] 未找到 {dataset_path}，自动调用脚本专家采集 {auto_eps} 条轨迹...")
        collect_expert_dataset(output_path=dataset_path, target_episodes=auto_eps, image_size=96)

    epochs = 2 if args.quick else args.epochs
    batch_size = 16 if args.quick else args.batch_size
    vis_dim = 64 if args.quick else 128
    down_dims = (32, 64, 128) if args.quick else (64, 128, 256)
    eval_eps = 2 if args.quick else args.eval_episodes

    dataset = HDF5ChunkDataset(dataset_path, chunk_size=args.chunk_size)
    dataset.normalizer.save(ckpt_dir / "normalizer_stats.json")
    loader = DataLoader(dataset, batch_size=batch_size, shuffle=True)

    device = select_compute_device()
    print(
        f"[TrainDiffusion] 样本总数={len(dataset)}, 设备={device}, "
        f"H={args.chunk_size}, T_a={args.action_horizon}, DDIM步数={args.ddim_steps}"
    )

    policy = DiffusionPolicy(
        state_dim=6,
        action_dim=6,
        chunk_size=args.chunk_size,
        vis_dim=vis_dim,
        down_dims=down_dims,
        num_train_timesteps=100,
    ).to(device)

    ema = EMAModel(policy, decay=0.98 if args.quick else 0.995)
    optimizer = torch.optim.AdamW(policy.parameters(), lr=args.lr, weight_decay=1e-4)
    lr_sched = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=max(epochs, 1))

    t0 = time.perf_counter()
    for ep in range(1, epochs + 1):
        policy.train()
        loss_sum = 0.0
        steps_cnt = 0

        for batch in loader:
            qpos = batch["qpos"].to(device)
            top_img = batch["top_img"].to(device)
            wrist_img = batch["wrist_img"].to(device)
            act_chunk = batch["action_chunk"].to(device)

            optimizer.zero_grad()
            loss = policy.compute_loss(qpos, top_img, wrist_img, act_chunk)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(policy.parameters(), 1.0)
            optimizer.step()
            ema.step(policy)

            loss_sum += float(loss.detach().cpu().item())
            steps_cnt += 1

        lr_sched.step()
        print(
            f"Epoch [{ep:02d}/{epochs:02d}] | Diffusion Noise MSE = {loss_sum / max(steps_cnt, 1):.5f} "
            f"| LR = {lr_sched.get_last_lr()[0]:.6f}"
        )

    print(f"[TrainDiffusion] 训练完成 (耗时 {time.perf_counter() - t0:.2f}s)，保存 EMA 权重...")
    ema_policy = ema.shadow_model.to(device)
    torch.save(ema_policy.state_dict(), ckpt_dir / "diffusion_policy_ema.pt")

    with h5py.File(dataset_path, "r") as h5f:
        img_h = int(h5f.attrs.get("image_height", 96))
        img_w = int(h5f.attrs.get("image_width", 96))

    sim = SO100TabletopSim(enable_cameras=True, image_width=img_w, image_height=img_h)
    try:
        metrics = evaluate_diffusion_closed_loop(
            sim=sim,
            policy=ema_policy,
            normalizer=dataset.normalizer,
            device=device,
            ddim_steps=args.ddim_steps,
            action_horizon=args.action_horizon,
            num_episodes=eval_eps,
        )
    finally:
        sim.close()

    print("\n" + "=" * 78)
    print(
        f" Diffusion Policy 闭环评测 (DDIM {args.ddim_steps}步, 滚动执行 T_a={args.action_horizon}): "
        f"抬升率={metrics['lift_rate']:.1f}%, 入盘率={metrics['place_rate']:.1f}%, "
        f"单次动作块推理={metrics['avg_ddim_latency_ms']:.2f} ms, Jerk={metrics['mean_sq_jerk']:.7f}"
    )
    print("=" * 78)

    onnx_file = ckpt_dir / "diffusion_unet_step.onnx"
    if try_export_unet_onnx(ema_policy, onnx_file, vis_dim=vis_dim):
        print(f"[TrainDiffusion] 已成功导出单步去噪 ONNX 模型: {onnx_file}")


if __name__ == "__main__":
    main()
