#!/usr/bin/env python3
"""
第 14 章：从零手写 LoRA (Low-Rank Adaptation) 低秩适配层与 RTX 4060 8GB 显存账本核算器
================================================================================
数学原理 (Hu et al., ICLR 2022)：
  对于预训练 VLM/VLA 中的任意大尺寸线性投影层 h = W_0 x + b_0 (W_0 in R^{d_out x d_in})：
  1. 冻结原始权重 W_0 与 b_0 (不分配梯度缓冲，更不分配 2 倍参数量的 AdamW 一二阶动量缓冲！)；
  2. 旁路并联低秩分解增量：
       h = W_0 x + b_0 + (alpha / r) * B (A x)
     其中 A in R^{r x d_in}, B in R^{d_out x r}, 且秩 r << min(d_in, d_out)。
  3. 严格零初始化不对称打破对称性：
       A ~ N(0, sigma^2),  B = 0
     保证微调第 0 步时 Delta_W = (alpha / r) * B @ A == 0，输出与原始预训练大模型 100% 恒等，
     绝不注入随机初始噪声冲毁脆弱的视觉-语言对齐特征空间！
  4. 推理零延迟权重合并 (`merge_lora_weights`)：
       部署时利用矩阵乘法对加法的分配律，一次性离线计算 W_merged = W_0 + (alpha / r) * (B @ A)，
       写回普通 `nn.Linear`，边缘端或板端推理时 **零额外算子、零额外延迟**！
"""

from __future__ import annotations

import argparse
import copy
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import torch
import torch.nn as nn

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class LoRALinear(nn.Module):
    """白盒手写 LoRA 线性层，支持原位包装现有 `nn.Linear` 与无损权重合并回退。"""

    def __init__(
        self,
        base_linear: nn.Linear,
        rank: int = 16,
        alpha: float = 32.0,
        dropout: float = 0.05,
    ) -> None:
        super().__init__()
        if rank <= 0:
            raise ValueError(f"LoRA rank 必须为正整数，当前收到: {rank}")

        self.in_features = base_linear.in_features
        self.out_features = base_linear.out_features
        self.rank = rank
        self.alpha = alpha
        self.scaling = alpha / float(rank)

        # 冻结原始预训练线性层
        self.base_linear = base_linear
        self.base_linear.weight.requires_grad_(False)
        if self.base_linear.bias is not None:
            self.base_linear.bias.requires_grad_(False)

        dtype = base_linear.weight.dtype
        device = base_linear.weight.device

        # A: (r, d_in) 采用高斯初始化; B: (d_out, r) 严格全零初始化
        self.lora_A = nn.Parameter(
            torch.empty((rank, self.in_features), dtype=dtype, device=device)
        )
        self.lora_B = nn.Parameter(
            torch.zeros((self.out_features, rank), dtype=dtype, device=device)
        )
        nn.init.normal_(self.lora_A, mean=0.0, std=1.0 / math.sqrt(self.in_features))

        self.lora_dropout = nn.Dropout(p=dropout) if dropout > 0.0 else nn.Identity()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        base_out = self.base_linear(x)
        # x: (..., d_in) -> (..., r) -> (..., d_out)
        lora_x = self.lora_dropout(x)
        delta = (lora_x @ self.lora_A.t()) @ self.lora_B.t()
        return base_out + self.scaling * delta

    @torch.no_grad()
    def to_merged_linear(self) -> nn.Linear:
        """将低秩增量 W_0 + (alpha/r) * B @ A 合并回单一标准 `nn.Linear`，实现零推理开销。"""
        merged = nn.Linear(
            self.in_features,
            self.out_features,
            bias=self.base_linear.bias is not None,
            device=self.base_linear.weight.device,
            dtype=self.base_linear.weight.dtype,
        )
        delta_w = self.scaling * (self.lora_B @ self.lora_A)
        merged.weight.data.copy_(self.base_linear.weight.data + delta_w)
        if self.base_linear.bias is not None and merged.bias is not None:
            merged.bias.data.copy_(self.base_linear.bias.data)
        return merged


def _set_submodule_by_path(root: nn.Module, dotted_name: str, new_module: nn.Module) -> None:
    parts = dotted_name.split(".")
    parent = root
    for p in parts[:-1]:
        parent = getattr(parent, p)
    setattr(parent, parts[-1], new_module)


def inject_lora_to_model(
    model: nn.Module,
    target_suffixes: tuple[str, ...] = ("q_proj", "k_proj", "v_proj", "o_proj", "fc1", "fc2"),
    rank: int = 16,
    alpha: float = 32.0,
    dropout: float = 0.05,
    keep_trainable_keywords: tuple[str, ...] = ("action_head", "action_expert"),
) -> dict[str, int]:
    """
    在任意 PyTorch 模型上注入 LoRA：
      1. 先冻结模型全部参数；
      2. 将名称后缀匹配 `target_suffixes` 的 `nn.Linear` 替换为 `LoRALinear`；
      3. 将名称包含 `keep_trainable_keywords` 的任务头恢复为全量可训练。
    返回统计字典：`total_params`, `trainable_params`, `replaced_layers`。
    """
    for param in model.parameters():
        param.requires_grad_(False)

    candidates: list[tuple[str, nn.Linear]] = []
    for name, module in model.named_modules():
        if isinstance(module, nn.Linear) and any(name.endswith(sfx) for sfx in target_suffixes):
            candidates.append((name, module))

    for name, lin_mod in candidates:
        lora_mod = LoRALinear(lin_mod, rank=rank, alpha=alpha, dropout=dropout)
        _set_submodule_by_path(model, name, lora_mod)

    for name, param in model.named_parameters():
        if any(kw in name for kw in keep_trainable_keywords):
            param.requires_grad_(True)

    total_p = sum(p.numel() for p in model.parameters())
    trainable_p = sum(p.numel() for p in model.parameters() if p.requires_grad)
    return {
        "total_params": total_p,
        "trainable_params": trainable_p,
        "replaced_layers": len(candidates),
    }


def merge_lora_weights(model: nn.Module) -> int:
    """将模型内所有 `LoRALinear` 原位合并还原为标准 `nn.Linear`，返回合并层数。"""
    lora_paths: list[tuple[str, LoRALinear]] = []
    for name, module in model.named_modules():
        if isinstance(module, LoRALinear):
            lora_paths.append((name, module))

    for name, lora_mod in lora_paths:
        _set_submodule_by_path(model, name, lora_mod.to_merged_linear())
    return len(lora_paths)


@dataclass(frozen=True)
class VRAMFootprintReport:
    """消费级显卡微调 VLA 大模型显存细目账本 (单位: GiB = 1024^3 Bytes)。"""

    scheme_name: str
    weights_gib: float
    gradients_gib: float
    optimizer_states_gib: float
    activations_gib: float
    cuda_context_gib: float

    @property
    def total_gib(self) -> float:
        return (
            self.weights_gib
            + self.gradients_gib
            + self.optimizer_states_gib
            + self.activations_gib
            + self.cuda_context_gib
        )

    def fits_rtx4060_8gb(self, safe_ceiling_gib: float = 7.30) -> bool:
        return self.total_gib <= safe_ceiling_gib


def estimate_vram_footprint(
    total_params: int = 450_000_000,
    mode: str = "bf16_lora",
    lora_rank: int = 16,
    action_expert_trainable_params: int = 12_000_000,
    batch_size: int = 4,
    seq_tokens: int = 384,
    hidden_dim: int = 960,
    num_layers: int = 16,
) -> VRAMFootprintReport:
    """
    精确核算 450M 级 VLA (如 SmolVLA) 在 RTX 4060 8GB 上的显存账本：
      - 'fp32_full': 全量 FP32 微调 (权重4B + 梯度4B + AdamW 8B = 16 B/param)
      - 'bf16_full': 全量 BF16 混合精度微调 (BF16权重2B + BF16梯度2B + FP32主权重4B + FP32动量8B = 16 B/param)
      - 'bf16_lora': BF16 冻结主干 + LoRA(r) + 动作头微调 (冻结主干仅占 2B/param，仅对 ~4% 可训参数分配梯度与 AdamW!)
    """
    gib = float(1024 ** 3)
    cuda_ctx_gib = 0.65  # PyTorch cuBLAS / cuDNN / FlashAttention 内核基础上下文开销

    if mode == "fp32_full":
        w_bytes = total_params * 4.0
        g_bytes = total_params * 4.0
        opt_bytes = total_params * 8.0
        # 粗算 Transformer 前向保存激活张量 (FP32 4 bytes)
        act_bytes = batch_size * seq_tokens * hidden_dim * num_layers * 10.0 * 4.0
        title = f"全量 FP32 微调 (Batch={batch_size})"
    elif mode == "bf16_full":
        w_bytes = total_params * 2.0
        g_bytes = total_params * 2.0
        # 混合精度 AdamW 必须维护 FP32 主权重副本(4B) + m(4B) + v(4B) = 12B
        opt_bytes = total_params * 12.0
        act_bytes = batch_size * seq_tokens * hidden_dim * num_layers * 10.0 * 2.0
        title = f"全量 BF16 混合精度微调 (Batch={batch_size})"
    elif mode == "bf16_lora":
        # 每层 Q/K/V/O + MLP 注入 LoRA 的参数量精确估计: 6 个投影层 * (2 * d * r) * 层数
        lora_only_params = num_layers * 6 * (2 * hidden_dim * lora_rank)
        trainable_params = lora_only_params + action_expert_trainable_params
        frozen_params = max(total_params - action_expert_trainable_params, 0)

        w_bytes = frozen_params * 2.0 + trainable_params * 2.0
        g_bytes = trainable_params * 2.0
        opt_bytes = trainable_params * 12.0
        # 冻结主干部分无需保留完整中间线性层输入激活，显存大幅下降
        act_bytes = batch_size * seq_tokens * hidden_dim * num_layers * 4.5 * 2.0
        title = f"BF16 + LoRA (r={lora_rank}) + 动作专家头 (Batch={batch_size})"
    else:
        raise ValueError(f"不支持的核算模式: {mode}")

    return VRAMFootprintReport(
        scheme_name=title,
        weights_gib=w_bytes / gib,
        gradients_gib=g_bytes / gib,
        optimizer_states_gib=opt_bytes / gib,
        activations_gib=act_bytes / gib,
        cuda_context_gib=cuda_ctx_gib,
    )


class DummyVLATransformerBlock(nn.Module):
    """用于验证 LoRA 注入、训练更新与零误差合并的模拟 Transformer + 动作头测试网络。"""

    def __init__(self, d_model: int = 128) -> None:
        super().__init__()
        self.q_proj = nn.Linear(d_model, d_model)
        self.k_proj = nn.Linear(d_model, d_model)
        self.v_proj = nn.Linear(d_model, d_model)
        self.o_proj = nn.Linear(d_model, d_model)
        self.fc1 = nn.Linear(d_model, d_model * 2)
        self.fc2 = nn.Linear(d_model * 2, d_model)
        self.action_head = nn.Linear(d_model, 6)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        q = self.q_proj(x)
        k = self.k_proj(x)
        v = self.v_proj(x)
        attn = torch.softmax((q @ k.transpose(-2, -1)) / math.sqrt(x.size(-1)), dim=-1)
        h = x + self.o_proj(attn @ v)
        h = h + self.fc2(torch.relu(self.fc1(h)))
        return self.action_head(h[:, -1, :])


def run_verification_and_vram_audit() -> None:
    torch.manual_seed(2026)
    base_model = DummyVLATransformerBlock(d_model=128).eval()
    x_test = torch.randn(4, 16, 128)

    with torch.no_grad():
        out_before_lora = base_model(x_test).clone()

    lora_model = copy.deepcopy(base_model)
    stats = inject_lora_to_model(lora_model, rank=8, alpha=16.0, dropout=0.0)
    lora_model.eval()

    with torch.no_grad():
        out_init_lora = lora_model(x_test)
    init_diff = float((out_before_lora - out_init_lora).abs().max().item())
    assert init_diff < 1e-7, f"初始 B=0 时 LoRA 必须严格不改变原模型输出，实际误差: {init_diff}"

    # 模拟几步微调使 B 非零，再检验 merge_lora_weights 前后等价性
    lora_model.train()
    opt = torch.optim.AdamW([p for p in lora_model.parameters() if p.requires_grad], lr=1e-2)
    target = torch.randn(4, 6)
    for _ in range(5):
        loss = nn.functional.mse_loss(lora_model(x_test), target)
        opt.zero_grad()
        loss.backward()
        opt.step()

    lora_model.eval()
    with torch.no_grad():
        out_unmerged = lora_model(x_test)

    merged_count = merge_lora_weights(lora_model)
    with torch.no_grad():
        out_merged = lora_model(x_test)
    merge_err = float((out_unmerged - out_merged).abs().max().item())
    assert merge_err < 1e-5, f"权重合并前后数值不一致: {merge_err}"

    ratio_pct = 100.0 * stats["trainable_params"] / stats["total_params"]
    print(
        f"[LoRA-SelfCheck] 通过！替换线性层={stats['replaced_layers']}个 (合并={merged_count}个), "
        f"可训参数占比={ratio_pct:.2f}% | 零初始化偏差={init_diff:.2e}, 权重合并最大偏差={merge_err:.2e}\n"
    )

    reports = [
        estimate_vram_footprint(mode="fp32_full", batch_size=8),
        estimate_vram_footprint(mode="bf16_full", batch_size=8),
        estimate_vram_footprint(mode="bf16_lora", lora_rank=16, batch_size=4),
    ]

    print("=" * 94)
    print(" 第 14 章 450M VLA (SmolVLA 级) 在 Win11 沙盒 RTX 4060 (8GB) 上的显存账本核算表")
    print("-" * 94)
    print(
        f"{'微调配置方案':<36} | {'权重':>6} | {'梯度':>6} | {'AdamW':>6} | {'激活':>6} | {'总显存':>7} | {'4060 8GB 可行性'}"
    )
    print("-" * 94)
    for r in reports:
        verdict = "安全通过 (余量充足)" if r.fits_rtx4060_8gb() else "必然 OOM 爆显存!"
        print(
            f"{r.scheme_name:<36} | {r.weights_gib:5.2f}G | {r.gradients_gib:5.2f}G | "
            f"{r.optimizer_states_gib:5.2f}G | {r.activations_gib:5.2f}G | {r.total_gib:6.2f}G | {verdict}"
        )
    print("=" * 94)


def main() -> None:
    parser = argparse.ArgumentParser(description="手写 LoRALinear 验证与 RTX 4060 8GB 显存账本核算")
    parser.add_argument("--quick", action="store_true", help="快速自检模式")
    _ = parser.parse_args()
    run_verification_and_vram_audit()


if __name__ == "__main__":
    main()
