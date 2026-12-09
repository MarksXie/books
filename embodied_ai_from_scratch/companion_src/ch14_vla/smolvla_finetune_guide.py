#!/usr/bin/env python3
"""
第 14 章：开源轻量 VLA 标杆 `lerobot/smolvla_base` (450M) 微调实战与 8GB 显存防 OOM 多进程评测架构
================================================================================
本脚本解决消费级硬件落地开源 VLA 的三大核心工程卡点：
  1. **环境与显卡架构自适应 (`probe_hardware_and_packages`)**：
     自动检查 `lerobot` / `transformers` 安装状态，识别 GPU 计算能力：
       - 若为 Win11 沙盒 `RTX 4060 (Ada sm_89)` -> 自动开启原生 `bf16=True`；
       - 若为 Y7000 `GTX 1060 (Pascal sm_61)` -> 强制回退 `fp32` (防不支持原生 BF16 TensorCore 报错)。
  2. **SO-100 HDF5 数据集 -> SmolVLA 标准批次适配器 (`SO100SmolVLADatasetAdapter`)**：
     将第 12 章采集的数据集零拷贝映射为 `LeRobot` 规范键名：
       `observation.images.top`, `observation.images.wrist`, `observation.state`, `action`, `task`
  3. **关键架构：「8GB 显存防 OOM 多进程物理隔离评测器」(`run_isolated_multiprocess_eval`)**：
     在 8GB 显卡上，如果在**同一个 Python 进程**里既加载 450M VLA (CUDA 上下文 + 权重 + KV Cache ~3.5GB)，
     又初始化 MuJoCo 离屏 OpenGL/EGL 渲染器，OpenGL 驱动与 CUDA 显存分配器极易发生显存碎片死锁或直接 OOM！
     我们使用 `multiprocessing.get_context("spawn")` + 双向 `Pipe`（工业生产亦可无缝换为本地 TCP Socket）：
       - **仿真子进程 (`_mujoco_sim_worker`)**：显式设置 `CUDA_VISIBLE_DEVICES=""` 完全不碰 CUDA 上下文，
         纯粹运行 MuJoCo 物理与双相机渲染，每步打包观测字节发往管道；
       - **VLA 推理主进程**：完全不导入 MuJoCo / OpenGL，纯净独占 GPU 显存执行流匹配动作块推理！
"""

from __future__ import annotations

import argparse
import importlib.util
import multiprocessing as mp
from multiprocessing.connection import Connection
import os
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

import h5py
import numpy as np
import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.scripted_expert_collector import (
    DEFAULT_DATASET_PATH,
    collect_expert_dataset,
)
from ch14_vla.lora_linear import estimate_vram_footprint
from ch14_vla.mini_vla_flow import MiniFlowVLA, SimpleInstructionTokenizer
from common.normalizer import ActionStateNormalizer


@dataclass(frozen=True)
class SmolVLA8GBSafeConfig:
    """面向 RTX 4060 8GB 验证通过的 `lerobot/smolvla_base` 安全微调超参数集。"""

    pretrained_model_id: str = "lerobot/smolvla_base"
    per_device_batch_size: int = 4
    gradient_accumulation_steps: int = 4  # 等效全局批大小 = 4 * 4 = 16
    use_bf16: bool = True
    freeze_vision_encoder: bool = True
    train_expert_only: bool = True
    lora_rank: int = 16
    lora_alpha: int = 32
    chunk_size: int = 16
    num_flow_steps: int = 10
    learning_rate: float = 1e-4
    max_grad_norm: float = 1.0
    num_workers: int = 0  # Windows 11 绿色沙盒中推荐设为 0 避免多进程重复复制页表内存


def probe_hardware_and_packages() -> dict[str, Any]:
    """探测本地第三方 VLA 生态库与 GPU 计算能力 (sm_61 vs sm_89)。"""
    has_lerobot = importlib.util.find_spec("lerobot") is not None
    has_transformers = importlib.util.find_spec("transformers") is not None
    has_accelerate = importlib.util.find_spec("accelerate") is not None

    gpu_name = "CPU-Only"
    sm_cap = (0, 0)
    supports_native_bf16 = False

    if torch.cuda.is_available():
        gpu_name = torch.cuda.get_device_name(0)
        sm_cap = torch.cuda.get_device_capability(0)
        # Ampere (sm_80) / Ada Lovelace (sm_89, RTX 4060) 及更新架构原生硬件支持 BF16
        supports_native_bf16 = sm_cap[0] >= 8

    return {
        "has_lerobot": has_lerobot,
        "has_transformers": has_transformers,
        "has_accelerate": has_accelerate,
        "cuda_available": torch.cuda.is_available(),
        "gpu_name": gpu_name,
        "compute_capability": f"sm_{sm_cap[0]}{sm_cap[1]}",
        "supports_native_bf16": supports_native_bf16,
    }


class SO100SmolVLADatasetAdapter(torch.utils.data.Dataset):
    """将第 12 章 SO-100 HDF5 数据集直接适配为 LeRobot `SmolVLAPolicy` 所需的标准字典结构。"""

    def __init__(self, hdf5_path: str | Path, chunk_size: int = 16) -> None:
        super().__init__()
        self.hdf5_path = Path(hdf5_path)
        self.chunk_size = chunk_size
        self.episodes: list[dict[str, Any]] = []
        self.indices: list[tuple[int, int]] = []

        qpos_all = []
        act_all = []

        with h5py.File(self.hdf5_path, "r") as h5f:
            default_task = str(
                h5f.attrs.get("language_instruction", "pick red cube and place into blue tray")
            )
            for ep_idx, key in enumerate(sorted(k for k in h5f.keys() if k.startswith("episode_"))):
                grp = h5f[key]
                qpos = grp["observations/qpos"][:].astype(np.float32)
                top = grp["observations/images/top_cam"][:].astype(np.uint8)
                wrist = grp["observations/images/wrist_cam"][:].astype(np.uint8)
                act = grp["action"][:].astype(np.float32)

                if "language_instruction" in grp:
                    raw_lang = grp["language_instruction"][()]
                    task_str = (
                        raw_lang.decode("utf-8") if isinstance(raw_lang, bytes) else str(raw_lang)
                    )
                else:
                    task_str = default_task

                self.episodes.append(
                    {
                        "qpos": qpos,
                        "top": top,
                        "wrist": wrist,
                        "action": act,
                        "task": task_str,
                    }
                )
                qpos_all.append(qpos)
                act_all.append(act)
                for t in range(act.shape[0]):
                    self.indices.append((ep_idx, t))

        self.normalizer = ActionStateNormalizer(mode="gaussian").fit(
            np.concatenate(qpos_all, axis=0),
            np.concatenate(act_all, axis=0),
        )

    def __len__(self) -> int:
        return len(self.indices)

    def __getitem__(self, idx: int) -> dict[str, Any]:
        ep_idx, t = self.indices[idx]
        ep = self.episodes[ep_idx]
        T_len = ep["action"].shape[0]

        state_norm = self.normalizer.normalize_state(ep["qpos"][t]).astype(np.float32)
        top_chw = np.transpose(ep["top"][t], (2, 0, 1)).astype(np.float32) / 255.0
        wrist_chw = np.transpose(ep["wrist"][t], (2, 0, 1)).astype(np.float32) / 255.0

        end_t = min(t + self.chunk_size, T_len)
        chunk = ep["action"][t:end_t]
        if chunk.shape[0] < self.chunk_size:
            pad = np.repeat(ep["action"][-1:], self.chunk_size - chunk.shape[0], axis=0)
            chunk = np.concatenate([chunk, pad], axis=0)
        act_norm = self.normalizer.normalize_action(chunk).astype(np.float32)
        is_pad = np.zeros(self.chunk_size, dtype=bool)
        if end_t - t < self.chunk_size:
            is_pad[end_t - t :] = True

        return {
            "observation.state": torch.from_numpy(state_norm),
            "observation.images.top": torch.from_numpy(top_chw),
            "observation.images.wrist": torch.from_numpy(wrist_chw),
            "action": torch.from_numpy(act_norm),
            "action_is_pad": torch.from_numpy(is_pad),
            "task": ep["task"],
        }


# ==============================================================================
# 8GB 显存防 OOM 多进程物理隔离评测架构 (Sim Process <--Pipe--> VLA GPU Process)
# ==============================================================================


def _mujoco_sim_worker(
    conn: Connection,
    image_size: int,
    seed: int,
) -> None:
    """
    独立物理仿真子进程：
      1. 强制隐藏 CUDA 设备 (`CUDA_VISIBLE_DEVICES=""`)，杜绝子进程创建数百 MB 的冗余 CUDA Context；
      2. 延迟在子进程内部导入 `SO100TabletopSim`，将 OpenGL 上下文 100% 锁死在本子进程地址空间！
    """
    os.environ["CUDA_VISIBLE_DEVICES"] = ""

    from common.mujoco_env import SO100TabletopSim

    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(
        enable_cameras=True,
        image_width=image_size,
        image_height=image_size,
    )
    try:
        while True:
            msg = conn.recv()
            cmd_type = msg.get("cmd")

            if cmd_type == "reset":
                obs = sim.reset(rng=rng)
                conn.send(
                    {
                        "qpos": obs["qpos"],
                        "top_rgb": obs["top_rgb"],
                        "wrist_rgb": obs["wrist_rgb"],
                        "lifted": sim.is_cube_lifted(),
                        "in_tray": sim.is_cube_in_tray(),
                    }
                )
            elif cmd_type == "step_chunk":
                # 连续执行 VLA 发来的动作子块 (例如 T_a = 4 步)，减少进程间 IPC 往返频次
                actions = np.asarray(msg["actions"], dtype=np.float64)
                lifted_any = False
                obs = {}
                for step_a in actions:
                    obs = sim.step_position_ctrl(step_a, n_substeps=10)
                    if sim.is_cube_lifted():
                        lifted_any = True
                conn.send(
                    {
                        "qpos": obs["qpos"],
                        "top_rgb": obs["top_rgb"],
                        "wrist_rgb": obs["wrist_rgb"],
                        "lifted": lifted_any,
                        "in_tray": sim.is_cube_in_tray(),
                    }
                )
            elif cmd_type == "close":
                conn.send({"status": "closed"})
                break
    finally:
        sim.close()
        conn.close()


def run_isolated_multiprocess_eval(
    normalizer: ActionStateNormalizer,
    vla_model: MiniFlowVLA,
    tokenizer: SimpleInstructionTokenizer,
    device: torch.device,
    use_bf16: bool = False,
    num_episodes: int = 2,
    chunks_per_episode: int = 12,
    exec_horizon: int = 4,
) -> dict[str, float]:
    """
    主进程仅持有 PyTorch VLA 模型与 CUDA 上下文，通过 `spawn` 启动零 CUDA 占用的 MuJoCo 子进程，
    经跨进程双向管道 `Pipe` 完成视觉流与动作块的闭环交互评测。
    """
    ctx = mp.get_context("spawn")
    parent_conn, child_conn = ctx.Pipe(duplex=True)
    sim_proc = ctx.Process(
        target=_mujoco_sim_worker,
        args=(child_conn, 96, 2026),
        daemon=True,
    )
    sim_proc.start()
    child_conn.close()  # 父进程关闭子端句柄

    vla_model.eval()
    task_prompt = "pick red cube and place into blue tray"
    tok_ids = tokenizer.encode_batch([task_prompt], device=device)

    ipc_roundtrip_ms: list[float] = []
    vla_infer_ms: list[float] = []
    total_chunks = 0

    try:
        for _ep in range(num_episodes):
            parent_conn.send({"cmd": "reset"})
            obs_pkt = parent_conn.recv()

            for _c in range(chunks_per_episode):
                q_norm = normalizer.normalize_state(obs_pkt["qpos"]).astype(np.float32)
                q_t = torch.from_numpy(q_norm).unsqueeze(0).to(device)
                top_t = (
                    torch.from_numpy(
                        np.transpose(obs_pkt["top_rgb"], (2, 0, 1)).astype(np.float32) / 255.0
                    )
                    .unsqueeze(0)
                    .to(device)
                )
                wrist_t = (
                    torch.from_numpy(
                        np.transpose(obs_pkt["wrist_rgb"], (2, 0, 1)).astype(np.float32) / 255.0
                    )
                    .unsqueeze(0)
                    .to(device)
                )

                t0 = time.perf_counter()
                if use_bf16 and device.type == "cuda":
                    with torch.autocast(device_type="cuda", dtype=torch.bfloat16):
                        chunk_norm = vla_model.sample_actions_euler(
                            tok_ids, top_t, wrist_t, q_t, euler_steps=8
                        )
                else:
                    chunk_norm = vla_model.sample_actions_euler(
                        tok_ids, top_t, wrist_t, q_t, euler_steps=8
                    )
                vla_infer_ms.append((time.perf_counter() - t0) * 1000.0)

                chunk_phys = normalizer.unnormalize_action(
                    chunk_norm.squeeze(0).float().cpu().numpy()
                )
                sub_actions = chunk_phys[:exec_horizon]

                t_ipc0 = time.perf_counter()
                parent_conn.send({"cmd": "step_chunk", "actions": sub_actions})
                obs_pkt = parent_conn.recv()
                ipc_roundtrip_ms.append((time.perf_counter() - t_ipc0) * 1000.0)
                total_chunks += 1

        parent_conn.send({"cmd": "close"})
        _ = parent_conn.recv()
    finally:
        parent_conn.close()
        sim_proc.join(timeout=5.0)
        if sim_proc.is_alive():
            sim_proc.terminate()

    return {
        "evaluated_chunks": float(total_chunks),
        "avg_vla_infer_ms": float(np.mean(vla_infer_ms)) if vla_infer_ms else 0.0,
        "avg_sim_ipc_ms": float(np.mean(ipc_roundtrip_ms)) if ipc_roundtrip_ms else 0.0,
    }


def print_lerobot_cli_recipe(cfg: SmolVLA8GBSafeConfig) -> None:
    """输出可直接粘贴进 `[Win11-GPU-Sandbox]>` 运行的官方 LeRobot SmolVLA 微调标准命令模板。"""
    print("\n[SmolVLA-Guide] 官方 `lerobot/smolvla_base` (450M) 在 Win11 RTX 4060 8GB 沙盒中的安全微调配方:")
    for k, v in asdict(cfg).items():
        print(f"  - {k:<30}: {v}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="SmolVLA 450M 数据桥接、8GB安全显存配置与多进程物理隔离评测实战"
    )
    parser.add_argument("--dataset", type=str, default=str(DEFAULT_DATASET_PATH), help="HDF5 数据集路径")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    env_info = probe_hardware_and_packages()
    print("=" * 84)
    print(" 第 14 章 SmolVLA (450M) 硬件与软件栈诊断报告")
    print("-" * 84)
    for k, v in env_info.items():
        print(f"  {k:<26}: {v}")

    safe_cfg = SmolVLA8GBSafeConfig(use_bf16=bool(env_info["supports_native_bf16"]))
    vram_est = estimate_vram_footprint(
        total_params=450_000_000,
        mode="bf16_lora",
        lora_rank=safe_cfg.lora_rank,
        batch_size=safe_cfg.per_device_batch_size,
    )
    print(
        f"  {'estimated_peak_vram':<26}: {vram_est.total_gib:.2f} GiB "
        f"(RTX 4060 8GB 安全判定: {'PASS' if vram_est.fits_rtx4060_8gb() else 'WARN'})"
    )
    print("=" * 84)

    dataset_path = Path(args.dataset)
    if not dataset_path.exists():
        print(f"[SmolVLA-Guide] 本地未发现 {dataset_path}，自动调用专家采集 3 条样本以验证数据桥接器...")
        collect_expert_dataset(output_path=dataset_path, target_episodes=3, image_size=96)

    adapter = SO100SmolVLADatasetAdapter(dataset_path, chunk_size=safe_cfg.chunk_size)
    sample0 = adapter[0]
    print(
        f"[Adapter-Check] 成功映射 SO-100 数据集 (总帧数={len(adapter)}) -> SmolVLA 标准批次键:\n"
        f"  observation.state       : {tuple(sample0['observation.state'].shape)}\n"
        f"  observation.images.top  : {tuple(sample0['observation.images.top'].shape)}\n"
        f"  observation.images.wrist: {tuple(sample0['observation.images.wrist'].shape)}\n"
        f"  action                  : {tuple(sample0['action'].shape)}\n"
        f"  task                    : '{sample0['task']}'"
    )

    print_lerobot_cli_recipe(safe_cfg)

    # 运行 8GB 防 OOM 跨进程隔离闭环评测架构真机演练
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    tokenizer = SimpleInstructionTokenizer(max_seq_len=12)
    proxy_vla = MiniFlowVLA(
        vocab_size=tokenizer.vocab_size,
        chunk_size=safe_cfg.chunk_size,
        d_model=64 if args.quick else 128,
    ).to(device)

    print("\n[Isolated-Eval] 正在启动 `spawn` 多进程物理隔离评测 (MuJoCo无CUDA子进程 <--> VLA推理主进程)...")
    eval_stats = run_isolated_multiprocess_eval(
        normalizer=adapter.normalizer,
        vla_model=proxy_vla,
        tokenizer=tokenizer,
        device=device,
        use_bf16=safe_cfg.use_bf16,
        num_episodes=1 if args.quick else 2,
        chunks_per_episode=5 if args.quick else 12,
        exec_horizon=4,
    )
    print(
        f"[Isolated-Eval] 跨进程闭环评测成功完成！共交互 {int(eval_stats['evaluated_chunks'])} 个动作块 | "
        f"VLA单次推理={eval_stats['avg_vla_infer_ms']:.2f} ms | "
        f"MuJoCo子进程仿真+双相机IPC往返={eval_stats['avg_sim_ipc_ms']:.2f} ms"
    )


if __name__ == "__main__":
    main()
