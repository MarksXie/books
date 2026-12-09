"""
第 8 章：工业级跨架构 PyTorch 训练设备与混合精度自适应管理器 (amp_device_manager.py)

面向本书三机硬件拓扑（严格遵循 CONVENTIONS.md）：
  1. Win11 算力沙盒 (RTX 4060, Ada Lovelace sm_89, major=8 >= 8)：
     -> 自动启用 `cuda` + 原生硬件 Tensor Core `torch.bfloat16` `autocast`（指数位与 FP32 同为 8 位，无需 GradScaler）；
  2. 拯救者 Y7000 主力开发机 (GTX 1060 6GB, Pascal sm_61, major=6 < 8)：
     -> 自动选用 `cuda` + **强制锁定 `torch.float32`**（Pascal 架构无 Tensor Core 且不支持原生 BF16，
        强开 AMP 不仅会触发软件模拟降速，FP16 窄指数位还会导致梯度下溢 NaN）；
  3. 无独立 NVIDIA GPU 环境：
     -> 自动优雅回退至 `cpu` + `torch.float32`。
"""

from __future__ import annotations

import argparse
import contextlib
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import ContextManager

import torch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def print_ieee754_precision_table() -> None:
    """打印 FP32 / FP16 / BF16 的 IEEE 二进制位宽、动态范围与架构兼容性诊断对比表。"""
    border = "=" * 96
    sep = "-" * 96
    print(border)
    print("  IEEE 浮点数格式位宽解剖诊断表 (总位宽 = 符号位 Sign + 指数位 Exponent + 尾数有效位 Mantissa)")
    print(sep)
    header = (
        f"  {'格式名称':<10} | {'位宽分解 (S+E+M)':<16} | {'最大正有限值':<14} | "
        f"{'最小正规正数':<14} | {'硬件加速与梯度稳定性特征'}"
    )
    print(header)
    print(sep)
    rows = [
        (
            "FP32",
            "32 = 1 + 8 + 23",
            "~3.40 x 10^38",
            "~1.18 x 10^-38",
            "全架构通用黄金基准；GTX 1060 (sm_61) 唯一满速稳定精度",
        ),
        (
            "FP16",
            "16 = 1 + 5 + 10",
            "65504.0",
            "~6.10 x 10^-5",
            "指数仅 5 位极易溢出/下溢为 0，必须绑定动态 GradScaler",
        ),
        (
            "BF16",
            "16 = 1 + 8 + 7",
            "~3.39 x 10^38",
            "~1.18 x 10^-38",
            "与 FP32 共享 8 位宽指数域！Ampere/Ada (sm_80+) 免 Scaler 首选",
        ),
    ]
    for fmt, bits, max_v, min_v, note in rows:
        print(f"  {fmt:<10} | {bits:<16} | {max_v:<14} | {min_v:<14} | {note}")
    print(border)


@dataclass(frozen=True)
class DevicePrecisionConfig:
    """跨架构设备与混合精度运行时配置描述对象。"""

    device: torch.device
    compute_dtype: torch.dtype
    use_amp: bool
    use_grad_scaler: bool
    device_name: str
    compute_capability: tuple[int, int] | None
    policy_reason: str

    def autocast_context(self) -> ContextManager[None]:
        """返回与当前硬件策略匹配的自动混合精度上下文管理器（FP32 模式下为零开销空上下文）。"""
        if self.use_amp and self.device.type == "cuda":
            return torch.amp.autocast(device_type="cuda", dtype=self.compute_dtype)
        return contextlib.nullcontext()

    @classmethod
    def detect(
        cls,
        force_cpu: bool = False,
        _mock_cuda: tuple[bool, str, int, int] | None = None,
    ) -> "DevicePrecisionConfig":
        """
        自动探测当前主机硬件并返回最安全高效的训练设备与精度策略。
        参数 `_mock_cuda` 格式为 `(has_cuda, gpu_name, major, minor)`，专供跨平台自检模拟三机行为。
        """
        if _mock_cuda is not None:
            has_cuda, gpu_name, major, minor = _mock_cuda
            target_device = torch.device("cuda:0" if (has_cuda and torch.cuda.is_available()) else "cpu")
            logical_type = "cuda" if has_cuda else "cpu"
        elif force_cpu or not torch.cuda.is_available():
            has_cuda = False
            gpu_name = "CPU"
            major, minor = 0, 0
            target_device = torch.device("cpu")
            logical_type = "cpu"
        else:
            has_cuda = True
            target_device = torch.device("cuda:0")
            gpu_name = torch.cuda.get_device_name(0)
            major, minor = torch.cuda.get_device_capability(0)
            logical_type = "cuda"

        if not has_cuda or logical_type == "cpu":
            return cls(
                device=torch.device("cpu"),
                compute_dtype=torch.float32,
                use_amp=False,
                use_grad_scaler=False,
                device_name="Host CPU (Fallback)",
                compute_capability=None,
                policy_reason="未检测到可用 CUDA GPU（或已显式请求 CPU），自动回退至 CPU + FP32 精确模式。",
            )

        if major >= 8:
            return cls(
                device=target_device,
                compute_dtype=torch.bfloat16,
                use_amp=True,
                use_grad_scaler=False,
                device_name=gpu_name,
                compute_capability=(major, minor),
                policy_reason=(
                    f"检测到 Ampere/Ada 或更新架构 ({gpu_name}, sm_{major}{minor}, major={major}>=8)："
                    "自动开启原生硬件 Tensor Core BF16 混合精度 (无需 GradScaler)。"
                ),
            )

        return cls(
            device=target_device,
            compute_dtype=torch.float32,
            use_amp=False,
            use_grad_scaler=False,
            device_name=gpu_name,
            compute_capability=(major, minor),
            policy_reason=(
                f"检测到早期 CUDA 架构 ({gpu_name}, sm_{major}{minor}, major={major}<8)："
                "强制锁定 FP32 全精度计算，规避无 Tensor Core / 无原生 BF16 导致的降速与数值下溢陷阱！"
            ),
        )

    def format_banner(self) -> str:
        cc_str = f"sm_{self.compute_capability[0]}{self.compute_capability[1]}" if self.compute_capability else "N/A"
        return (
            f"[DevicePrecisionConfig] 设备: {self.device} ({self.device_name}, 算力={cc_str})\n"
            f"  -> 计算精度: {self.compute_dtype} | 开启 autocast: {self.use_amp} | 启用 GradScaler: {self.use_grad_scaler}\n"
            f"  -> 决策依据: {self.policy_reason}"
        )


def run_self_check() -> None:
    """运行 IEEE 754 位宽诊断表输出、本机真实探测以及三机拓扑策略分支回归断言。"""
    print_ieee754_precision_table()

    real_cfg = DevicePrecisionConfig.detect()
    print("\n[当前物理机器探测结果]")
    print(real_cfg.format_banner())

    print("\n[全书三机硬件矩阵策略逻辑自检]")
    cfg_4060 = DevicePrecisionConfig.detect(_mock_cuda=(True, "NVIDIA GeForce RTX 4060", 8, 9))
    assert cfg_4060.compute_dtype == torch.bfloat16 and cfg_4060.use_amp and not cfg_4060.use_grad_scaler
    print("  1. Win11 沙盒模拟 ->", cfg_4060.policy_reason)

    cfg_1060 = DevicePrecisionConfig.detect(_mock_cuda=(True, "NVIDIA GeForce GTX 1060 6GB", 6, 1))
    assert cfg_1060.compute_dtype == torch.float32 and not cfg_1060.use_amp and not cfg_1060.use_grad_scaler
    print("  2. Y7000 主机模拟 ->", cfg_1060.policy_reason)

    cfg_cpu = DevicePrecisionConfig.detect(_mock_cuda=(False, "CPU", 0, 0))
    assert cfg_cpu.device.type == "cpu" and cfg_cpu.compute_dtype == torch.float32 and not cfg_cpu.use_amp
    print("  3. 无独显边缘模拟 ->", cfg_cpu.policy_reason)

    # 验证上下文管理器可安全包裹张量运算
    x = torch.randn(4, 4, device=real_cfg.device)
    with real_cfg.autocast_context():
        y = x @ x.T
    assert y.shape == (4, 4)
    print("[PASSED] DevicePrecisionConfig 三机自适应精度策略校验全部通过！")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="跨架构 PyTorch 设备与混合精度自适应管理器诊断工具")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    _ = parser.parse_args()
    run_self_check()
