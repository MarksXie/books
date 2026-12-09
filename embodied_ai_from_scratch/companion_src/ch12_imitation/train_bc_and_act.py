#!/usr/bin/env python3
"""
第 12 章：单步行为克隆 (Single-Step BC) vs. 分块 ACT 策略训练、ONNX 导出与复合误差对比实验
================================================================================
开箱即跑保证：
  - 若本地尚未生成 `data/so100_pick_place.hdf5` 数据集，脚本将自动调用 `collect_expert_dataset`
    采集最小可运行成功轨迹集，无需任何手工前置操作！
  - 在完全相同的视觉+本体数据集与归一化器 (`ActionStateNormalizer`) 上，分别训练：
      1. `SingleStepBC` : 传统单步回归 pi(a_t | o_t)，暴露长序列复合累积误差与卡顿悬停痛点；
      2. `ACTPolicy`    : CVAE + Transformer 分块预测 pi(a_{t:t+H} | o_t) + `TemporalEnsembler`；
  - 自动落盘：
      - `checkpoints/normalizer_stats.json` (以及供 C++17 `robot_so100.cfg` 使用的参数片段)
      - `checkpoints/bc_single_step.pt` & `checkpoints/act_policy.pt`
      - `checkpoints/act_policy.onnx` (静态确定性 z=0 计算图，可直接交给第 16 章板端 ONNX Runtime)
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import h5py
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.act_cvae_policy import ACTPolicy, DualViewCNNEncoder, TemporalEnsembler
from ch12_imitation.scripted_expert_collector import (
    DEFAULT_DATASET_PATH,
    collect_expert_dataset,
)
from common.mujoco_env import SO100TabletopSim
from common.normalizer import ActionStateNormalizer

DEFAULT_CKPT_DIR = Path(__file__).resolve().parent / "checkpoints"


class HDF5ChunkDataset(Dataset):
    """
    兼容 LeRobot / ALOHA 字段规范的多模态动作块数据集：
      对于任意回合内的起始帧 t，提取：
        - qpos_norm   : (6,) 归一化本体关节位置
        - top_img     : (3, H_img, W_img) float32 in [0, 1]
        - wrist_img   : (3, H_img, W_img) float32 in [0, 1]
        - action_chunk: (chunk_size, 6) 归一化未来动作块 (超出回合末尾自动重复末帧保持稳态)
    """

    def __init__(self, hdf5_path: str | Path, chunk_size: int = 16) -> None:
        super().__init__()
        self.hdf5_path = Path(hdf5_path)
        self.chunk_size = chunk_size
        self.episodes: list[dict[str, np.ndarray]] = []
        self.index_map: list[tuple[int, int]] = []

        all_qpos = []
        all_actions = []

        with h5py.File(self.hdf5_path, "r") as h5f:
            ep_keys = sorted(k for k in h5f.keys() if k.startswith("episode_"))
            if not ep_keys:
                raise RuntimeError(f"数据集 {self.hdf5_path} 中未找到任何 episode_* 分组！")

            for ep_idx, k in enumerate(ep_keys):
                grp = h5f[k]
                qpos = grp["observations/qpos"][:].astype(np.float64)
                top = grp["observations/images/top_cam"][:].astype(np.uint8)
                wrist = grp["observations/images/wrist_cam"][:].astype(np.uint8)
                act = grp["action"][:].astype(np.float64)

                self.episodes.append(
                    {"qpos": qpos, "top": top, "wrist": wrist, "action": act}
                )
                all_qpos.append(qpos)
                all_actions.append(act)

                T_len = act.shape[0]
                for t in range(T_len):
                    self.index_map.append((ep_idx, t))

        self.normalizer = ActionStateNormalizer(mode="minmax").fit(
            states=np.concatenate(all_qpos, axis=0),
            actions=np.concatenate(all_actions, axis=0),
        )

    def __len__(self) -> int:
        return len(self.index_map)

    def __getitem__(self, idx: int) -> dict[str, torch.Tensor]:
        ep_idx, t = self.index_map[idx]
        ep = self.episodes[ep_idx]
        T_len = ep["action"].shape[0]

        qpos_norm = self.normalizer.normalize_state(ep["qpos"][t]).astype(np.float32)

        top_chw = np.transpose(ep["top"][t], (2, 0, 1)).astype(np.float32) / 255.0
        wrist_chw = np.transpose(ep["wrist"][t], (2, 0, 1)).astype(np.float32) / 255.0

        end_t = min(t + self.chunk_size, T_len)
        raw_chunk = ep["action"][t:end_t]
        if raw_chunk.shape[0] < self.chunk_size:
            pad_len = self.chunk_size - raw_chunk.shape[0]
            pad_tail = np.repeat(ep["action"][-1:], repeats=pad_len, axis=0)
            raw_chunk = np.concatenate([raw_chunk, pad_tail], axis=0)

        act_chunk_norm = self.normalizer.normalize_action(raw_chunk).astype(np.float32)

        return {
            "qpos": torch.from_numpy(qpos_norm),
            "top_img": torch.from_numpy(top_chw),
            "wrist_img": torch.from_numpy(wrist_chw),
            "action_chunk": torch.from_numpy(act_chunk_norm),
        }


class SingleStepBC(nn.Module):
    """与 ACT 共享同级别双视角视觉特征提取器的单步行为克隆基线模型 pi(a_t | o_t)。"""

    def __init__(self, state_dim: int = 6, action_dim: int = 6, d_model: int = 128) -> None:
        super().__init__()
        self.visual_encoder = DualViewCNNEncoder(d_model=d_model)
        self.mlp = nn.Sequential(
            nn.Linear(d_model + state_dim, d_model * 2),
            nn.LayerNorm(d_model * 2),
            nn.GELU(),
            nn.Linear(d_model * 2, d_model),
            nn.GELU(),
            nn.Linear(d_model, action_dim),
            nn.Tanh(),
        )

    def forward(
        self, qpos: torch.Tensor, top_img: torch.Tensor, wrist_img: torch.Tensor
    ) -> torch.Tensor:
        vis_tokens = self.visual_encoder(top_img, wrist_img)
        vis_pooled = vis_tokens.mean(dim=1)
        x = torch.cat([vis_pooled, qpos], dim=-1)
        return self.mlp(x)


def select_compute_device() -> torch.device:
    """自动选择 CUDA 或 CPU 设备，兼容 GTX 1060 (FP32) 与 RTX 4060。"""
    if torch.cuda.is_available():
        return torch.device("cuda")
    return torch.device("cpu")


def evaluate_closed_loop(
    sim: SO100TabletopSim,
    normalizer: ActionStateNormalizer,
    device: torch.device,
    bc_model: SingleStepBC | None = None,
    act_model: ACTPolicy | None = None,
    use_temporal_ensemble: bool = True,
    num_eval_episodes: int = 3,
    max_steps: int = 120,
    seed: int = 100,
) -> dict[str, float]:
    """在 MuJoCo 物理闭环中定量评测单步 BC 与分块 ACT 的抓取抬升率、入盘率及关节加加速度抖动。"""
    rng = np.random.default_rng(seed)
    lift_successes = 0
    place_successes = 0
    jerk_values = []

    for _ in range(num_eval_episodes):
        obs = sim.reset(rng=rng)
        lifted_ever = False
        executed_actions = []

        ensembler = (
            TemporalEnsembler(chunk_size=act_model.chunk_size, action_dim=6, exp_weight_m=0.025)
            if (act_model is not None and use_temporal_ensemble)
            else None
        )
        open_loop_buffer: list[np.ndarray] = []

        for _step in range(max_steps):
            q_norm = normalizer.normalize_state(obs["qpos"]).astype(np.float32)
            top_t = (
                torch.from_numpy(np.transpose(obs["top_rgb"], (2, 0, 1)).astype(np.float32) / 255.0)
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
            q_t = torch.from_numpy(q_norm).unsqueeze(0).to(device)

            with torch.no_grad():
                if bc_model is not None:
                    a_norm = bc_model(q_t, top_t, wrist_t).squeeze(0).cpu().numpy()
                    cmd = normalizer.unnormalize_action(a_norm)
                elif act_model is not None:
                    if use_temporal_ensemble and ensembler is not None:
                        chunk_norm = act_model(q_t, top_t, wrist_t).squeeze(0).cpu().numpy()
                        chunk_phys = normalizer.unnormalize_action(chunk_norm)
                        cmd = ensembler.update(chunk_phys)
                    else:
                        if not open_loop_buffer:
                            chunk_norm = act_model(q_t, top_t, wrist_t).squeeze(0).cpu().numpy()
                            chunk_phys = normalizer.unnormalize_action(chunk_norm)
                            open_loop_buffer = [chunk_phys[k] for k in range(chunk_phys.shape[0])]
                        cmd = open_loop_buffer.pop(0)
                else:
                    raise ValueError("必须提供 bc_model 或 act_model 之一！")

            executed_actions.append(cmd.copy())
            obs = sim.step_position_ctrl(cmd, n_substeps=10)
            if sim.is_cube_lifted():
                lifted_ever = True

        if lifted_ever:
            lift_successes += 1
        if sim.is_cube_in_tray():
            place_successes += 1

        traj = np.stack(executed_actions, axis=0)
        # 计算离散三阶导数平方均值 (Mean Squared Jerk) 衡量电机指令平滑度
        d3 = np.diff(traj, n=3, axis=0)
        jerk_values.append(float(np.mean(d3 ** 2)))

    return {
        "lift_rate": 100.0 * lift_successes / max(num_eval_episodes, 1),
        "place_rate": 100.0 * place_successes / max(num_eval_episodes, 1),
        "mean_sq_jerk": float(np.mean(jerk_values)),
    }


def try_export_act_onnx(
    act_model: ACTPolicy,
    onnx_path: Path,
    image_size: int = 96,
) -> bool:
    """将训练好的 ACT 策略导出为静态图 ONNX 模型 (z=0 确定性推理分支)。"""
    act_cpu = act_model.to("cpu").eval()
    dummy_qpos = torch.zeros(1, 6, dtype=torch.float32)
    dummy_top = torch.zeros(1, 3, image_size, image_size, dtype=torch.float32)
    dummy_wrist = torch.zeros(1, 3, image_size, image_size, dtype=torch.float32)

    try:
        torch.onnx.export(
            act_cpu,
            (dummy_qpos, dummy_top, dummy_wrist),
            str(onnx_path),
            input_names=["qpos_norm", "top_img", "wrist_img"],
            output_names=["action_chunk_norm"],
            opset_version=17,
            do_constant_folding=True,
        )
        return True
    except Exception as exc:
        print(f"[ONNX-Export] 提示：当前环境未安装 onnx/onnxscript 可选包，跳过导出 ({exc})")
        return False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="训练并对比 Single-Step BC 与 ACT 动作块策略")
    parser.add_argument("--dataset", type=str, default=str(DEFAULT_DATASET_PATH), help="HDF5 数据集路径")
    parser.add_argument("--ckpt-dir", type=str, default=str(DEFAULT_CKPT_DIR), help="权重与统计量输出目录")
    parser.add_argument("--chunk-size", type=int, default=16, help="ACT 预测动作块步长 H (默认: 16)")
    parser.add_argument("--epochs", type=int, default=25, help="训练轮数")
    parser.add_argument("--batch-size", type=int, default=32, help="小批量大小")
    parser.add_argument("--lr", type=float, default=2e-4, help="AdamW 学习率")
    parser.add_argument("--d-model", type=int, default=128, help="特征隐藏维")
    parser.add_argument("--eval-episodes", type=int, default=5, help="闭环评估回合数")
    parser.add_argument("--quick", action="store_true", help="快速冒烟训练与对比模式")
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
        print(f"[TrainBC&ACT] 未检测到数据集 {dataset_path}，自动启动脚本专家采集 {auto_eps} 条样本...")
        collect_expert_dataset(output_path=dataset_path, target_episodes=auto_eps, image_size=96)

    epochs = 2 if args.quick else args.epochs
    batch_size = 16 if args.quick else args.batch_size
    d_model = 64 if args.quick else args.d_model
    eval_eps = 2 if args.quick else args.eval_episodes

    dataset = HDF5ChunkDataset(dataset_path, chunk_size=args.chunk_size)
    norm_path = ckpt_dir / "normalizer_stats.json"
    dataset.normalizer.save(norm_path)
    (ckpt_dir / "robot_so100_norm_snippet.cfg").write_text(
        dataset.normalizer.to_cpp_cfg_lines(), encoding="utf-8"
    )
    print(f"[TrainBC&ACT] 数据集加载完毕 (共 {len(dataset)} 个时间窗样本)，归一化参数已存至 {norm_path}")

    loader = DataLoader(dataset, batch_size=batch_size, shuffle=True, drop_last=False)
    device = select_compute_device()
    print(f"[TrainBC&ACT] 当前训练计算设备: {device}")

    bc_model = SingleStepBC(state_dim=6, action_dim=6, d_model=d_model).to(device)
    act_model = ACTPolicy(
        state_dim=6,
        action_dim=6,
        chunk_size=args.chunk_size,
        d_model=d_model,
        latent_dim=16 if args.quick else 32,
    ).to(device)

    opt_bc = torch.optim.AdamW(bc_model.parameters(), lr=args.lr, weight_decay=1e-4)
    opt_act = torch.optim.AdamW(act_model.parameters(), lr=args.lr, weight_decay=1e-4)

    t0 = time.perf_counter()
    for ep in range(1, epochs + 1):
        bc_model.train()
        act_model.train()
        bc_loss_acc = 0.0
        act_l1_acc = 0.0
        act_kl_acc = 0.0
        n_batches = 0

        for batch in loader:
            qpos = batch["qpos"].to(device)
            top_img = batch["top_img"].to(device)
            wrist_img = batch["wrist_img"].to(device)
            act_chunk = batch["action_chunk"].to(device)

            # 1. 训练单步 BC (仅监督当前步 a_t = act_chunk[:, 0, :])
            opt_bc.zero_grad()
            pred_single = bc_model(qpos, top_img, wrist_img)
            loss_bc = F.mse_loss(pred_single, act_chunk[:, 0, :])
            loss_bc.backward()
            torch.nn.utils.clip_grad_norm_(bc_model.parameters(), 1.0)
            opt_bc.step()

            # 2. 训练分块 ACT (监督未来 H 步动作块 + CVAE KL 正则)
            opt_act.zero_grad()
            loss_act, act_info = act_model.compute_loss(
                qpos, top_img, wrist_img, act_chunk, kl_weight=5.0
            )
            loss_act.backward()
            torch.nn.utils.clip_grad_norm_(act_model.parameters(), 1.0)
            opt_act.step()

            bc_loss_acc += float(loss_bc.detach().cpu().item())
            act_l1_acc += act_info["l1_loss"]
            act_kl_acc += act_info["kl_loss"]
            n_batches += 1

        print(
            f"Epoch [{ep:02d}/{epochs:02d}] | "
            f"SingleStepBC MSE={bc_loss_acc / max(n_batches, 1):.5f} | "
            f"ACT Chunk-L1={act_l1_acc / max(n_batches, 1):.5f}, KL={act_kl_acc / max(n_batches, 1):.4f}"
        )

    print(f"[TrainBC&ACT] 训练耗时 {time.perf_counter() - t0:.2f}s，正在保存模型权重...")
    torch.save(bc_model.state_dict(), ckpt_dir / "bc_single_step.pt")
    torch.save(act_model.state_dict(), ckpt_dir / "act_policy.pt")

    # 闭环物理对比评估
    bc_model.eval()
    act_model.eval()
    with h5py.File(dataset_path, "r") as h5f:
        img_h = int(h5f.attrs.get("image_height", 96))
        img_w = int(h5f.attrs.get("image_width", 96))

    sim = SO100TabletopSim(enable_cameras=True, image_width=img_w, image_height=img_h)
    try:
        res_bc = evaluate_closed_loop(
            sim, dataset.normalizer, device, bc_model=bc_model, num_eval_episodes=eval_eps
        )
        res_act_raw = evaluate_closed_loop(
            sim,
            dataset.normalizer,
            device,
            act_model=act_model,
            use_temporal_ensemble=False,
            num_eval_episodes=eval_eps,
        )
        res_act_ens = evaluate_closed_loop(
            sim,
            dataset.normalizer,
            device,
            act_model=act_model,
            use_temporal_ensemble=True,
            num_eval_episodes=eval_eps,
        )
    finally:
        sim.close()

    print("\n" + "=" * 78)
    print(" 第 12 章 模仿学习闭环对比报表 (复合误差与关节抖动定量分析)")
    print("-" * 78)
    print(f"{'策略变体':<28} | {'抓取抬升率':>10} | {'入盘成功率':>10} | {'均方加加速度 Jerk (越低越丝滑)':>22}")
    print("-" * 78)
    for title, r in [
        ("1. SingleStepBC (单步克隆)", res_bc),
        ("2. ACT (仅动作分块开环)", res_act_raw),
        ("3. ACT + TemporalEnsembler", res_act_ens),
    ]:
        print(
            f"{title:<28} | {r['lift_rate']:>9.1f}% | {r['place_rate']:>9.1f}% | {r['mean_sq_jerk']:>22.7f}"
        )
    print("=" * 78)

    onnx_out = ckpt_dir / "act_policy.onnx"
    if try_export_act_onnx(act_model, onnx_out, image_size=img_h):
        print(f"[TrainBC&ACT] 已成功导出板端推理静态图: {onnx_out}")


if __name__ == "__main__":
    main()
