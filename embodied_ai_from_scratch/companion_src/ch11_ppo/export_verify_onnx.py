#!/usr/bin/env python3
"""
第 11 章：将 PPO 确定性 Actor 策略导出为工业标准 ONNX 计算图并交叉核验数值精度
================================================================================
部署闭环功能：
  1. 剥离训练期专用的 Critic 价值网络与高斯采样噪声分支，仅保留纯确定性前向 `Actor`；
  2. 若指定路径下已有 `ppo_reach_actor_critic.pt` 预训练权重则直接加载，否则自动固定种子初始化确定性权重；
  3. 导出为 `opset_version=17` 的 `.onnx` 模型，供 RK3568 `onnxruntime-linux-aarch64` C++17 引擎加载；
  4. 生成 16 组随机输入观测张量，严格断言 PyTorch (FP32) 与 ONNX Runtime (CPUExecutionProvider)
     输出的最大绝对误差 `max_abs_err < 1e-5`！
"""

from __future__ import annotations

import argparse
import pathlib
import sys

import numpy as np
import onnx
import onnxruntime as ort
import torch
import torch.nn as nn

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from ppo_agent import ActorCritic

DEFAULT_CKPT_DIR = pathlib.Path(__file__).resolve().parent / "checkpoints"
DEFAULT_PT_PATH = DEFAULT_CKPT_DIR / "ppo_reach_actor_critic.pt"
DEFAULT_ONNX_PATH = DEFAULT_CKPT_DIR / "ppo_reach_actor.onnx"


class DeterministicActorOnnxWrapper(nn.Module):
    """仅导出策略均值分支 mu(s) in [-1, 1]^5，剔除所有随机采样算子以满足硬实时确定性控制要求。"""

    def __init__(self, actor_critic: ActorCritic) -> None:
        super().__init__()
        self.backbone = actor_critic.actor_backbone
        self.mean_head = actor_critic.actor_mean

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return torch.tanh(self.mean_head(self.backbone(obs)))


def export_and_verify_actor_onnx(
    checkpoint_path: str | pathlib.Path = DEFAULT_PT_PATH,
    onnx_output_path: str | pathlib.Path = DEFAULT_ONNX_PATH,
    num_verify_batches: int = 16,
    tolerance: float = 1e-5,
    seed: int = 2026,
) -> tuple[pathlib.Path, float]:
    """导出 PPO Actor 为 ONNX 模型并在 `num_verify_batches` 组随机输入下验证对齐误差。"""
    torch.manual_seed(seed)
    ckpt_p = pathlib.Path(checkpoint_path)
    onnx_p = pathlib.Path(onnx_output_path)
    onnx_p.parent.mkdir(parents=True, exist_ok=True)

    obs_dim = 16
    act_dim = 5
    hidden_dim = 128

    if ckpt_p.is_file():
        payload = torch.load(ckpt_p, map_location="cpu", weights_only=True)
        obs_dim = int(payload.get("obs_dim", obs_dim))
        act_dim = int(payload.get("act_dim", act_dim))
        hidden_dim = int(payload.get("hidden_dim", hidden_dim))
        ac = ActorCritic(obs_dim=obs_dim, act_dim=act_dim, hidden_dim=hidden_dim)
        ac.load_state_dict(payload["state_dict"])
        source_tag = f"已加载预训练权重 ({ckpt_p})"
    else:
        ac = ActorCritic(obs_dim=obs_dim, act_dim=act_dim, hidden_dim=hidden_dim)
        source_tag = f"未检测到现成权重，已使用确定性正交初始化权重 (seed={seed})"

    wrapper = DeterministicActorOnnxWrapper(ac).eval()
    dummy_obs = torch.zeros((1, obs_dim), dtype=torch.float32)

    # 兼容 PyTorch 2.6+ 导出器，优先使用稳定经典的 TorchScript ONNX 导出路径避免额外 onnxscript 依赖
    export_kwargs: dict[str, object] = {
        "input_names": ["obs"],
        "output_names": ["action"],
        "dynamic_axes": {"obs": {0: "batch_size"}, "action": {0: "batch_size"}},
        "opset_version": 17,
        "do_constant_folding": True,
    }
    if "dynamo" in torch.onnx.export.__code__.co_varnames:
        export_kwargs["dynamo"] = False

    torch.onnx.export(wrapper, dummy_obs, str(onnx_p), **export_kwargs)

    # 1. 静态检查 ONNX 计算图拓扑与算子类型合法性
    onnx_model = onnx.load(str(onnx_p))
    onnx.checker.check_model(onnx_model)

    # 2. 启动 ONNX Runtime CPU 会话，使用 16 组随机输入逐组核对数值一致性
    sess_opts = ort.SessionOptions()
    sess_opts.intra_op_num_threads = 1
    ort_sess = ort.InferenceSession(
        str(onnx_p), sess_options=sess_opts, providers=["CPUExecutionProvider"]
    )

    rng = np.random.default_rng(seed)
    max_abs_err = 0.0

    with torch.no_grad():
        for i in range(num_verify_batches):
            test_obs_np = rng.uniform(-2.5, 2.5, size=(1, obs_dim)).astype(np.float32)
            pt_out = wrapper(torch.from_numpy(test_obs_np)).numpy()
            ort_out = ort_sess.run(["action"], {"obs": test_obs_np})[0]
            batch_err = float(np.max(np.abs(pt_out - ort_out)))
            max_abs_err = max(max_abs_err, batch_err)
            if batch_err >= tolerance:
                raise AssertionError(
                    f"第 {i} 组随机输入 ONNX 对齐超差: err={batch_err:.3e} >= {tolerance:.1e}"
                )

    assert max_abs_err < tolerance, f"最大误差 {max_abs_err:.3e} 超过阈值 {tolerance:.1e}"
    print(f"[ONNX Export] {source_tag}")
    print(f"[ONNX Export] 导出路径: {onnx_p} ({onnx_p.stat().st_size} bytes)")
    print(
        f"[ONNX Verify] {num_verify_batches} 组随机输入交叉检验 100% 通过！"
        f"PyTorch vs. ONNX Runtime 最大绝对误差 = {max_abs_err:.3e} (< {tolerance:.0e})"
    )
    return onnx_p, max_abs_err


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="导出 PPO Actor 为 ONNX 并执行 16 组精度对齐校验")
    parser.add_argument("--checkpoint", type=str, default=str(DEFAULT_PT_PATH), help="输入 .pt 权重路径")
    parser.add_argument("--output", type=str, default=str(DEFAULT_ONNX_PATH), help="输出 .onnx 文件路径")
    parser.add_argument("--num-samples", type=int, default=16, help="随机测试样本组数 (默认: 16)")
    parser.add_argument("--seed", type=int, default=2026, help="确定性随机种子")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    export_and_verify_actor_onnx(
        checkpoint_path=args.checkpoint,
        onnx_output_path=args.output,
        num_verify_batches=args.num_samples,
        tolerance=1e-5,
        seed=args.seed,
    )


if __name__ == "__main__":
    main()
