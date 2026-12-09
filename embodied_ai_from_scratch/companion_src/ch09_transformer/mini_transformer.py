"""
第 9 章：零黑盒纯矩阵乘法白盒手写 Transformer 核心组件与视觉 ViT 编码器 (mini_transformer.py)

严守白盒实现准则：
  - 绝不调用 `torch.nn.MultiheadAttention` 或 `torch.nn.TransformerEncoderLayer` 黑盒封装；
  - 完全使用基础 `nn.Linear`、张量重排与批量矩阵乘法 `@` 从零构建：
    1. `ScaledDotProductAttention`：缩放点积注意力 (含 1/sqrt(d_k) 方差稳定缩放因子与可选下三角因果掩码 Causal Mask)；
    2. `MultiHeadAttention`：显式 Q/K/V 多头投影切分、并行注意力聚合与输出映射；
    3. `SinusoidalPositionalEncoding`：经典正余弦波长几何位置编码；
    4. `TransformerEncoderBlock`：现代大模型主流的 Pre-LayerNorm 残差注意力与前馈网络块；
    5. `PatchEmbedViT`：将相机 RGB 图像显式切分为 `16x16` 像素块 (Patch) 并线性投影为视觉 Token 序列的轻量 ViT 主干。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class ScaledDotProductAttention(nn.Module):
    """
    白盒缩放点积注意力:
      Attention(Q, K, V) = softmax((Q @ K^T) / sqrt(d_k) + M_causal) @ V
    其中 q, k, v 形状均为 (B, H, L, d_k)（或交叉注意力时 k, v 长度为 S）。
    """

    def __init__(self, dropout: float = 0.0) -> None:
        super().__init__()
        self.attn_drop = nn.Dropout(dropout)

    def forward(
        self,
        q: torch.Tensor,
        k: torch.Tensor,
        v: torch.Tensor,
        causal: bool = False,
        key_padding_mask: torch.Tensor | None = None,
    ) -> tuple[torch.Tensor, torch.Tensor]:
        d_k = q.size(-1)
        scale = 1.0 / math.sqrt(float(d_k))
        scores = (q @ k.transpose(-2, -1)) * scale  # (B, H, L_q, L_k)

        if causal:
            l_q, l_k = scores.size(-2), scores.size(-1)
            # 上三角 (j > i) 未来时刻置为 True，填充 -inf 使 softmax 权重严格为 0
            future_mask = torch.triu(
                torch.ones((l_q, l_k), dtype=torch.bool, device=scores.device),
                diagonal=1,
            )
            scores = scores.masked_fill(future_mask, float("-inf"))

        if key_padding_mask is not None:
            # key_padding_mask: (B, L_k), True 代表无效填充位
            scores = scores.masked_fill(key_padding_mask.unsqueeze(1).unsqueeze(2), float("-inf"))

        attn_weights = F.softmax(scores, dim=-1)
        attn_weights = self.attn_drop(attn_weights)
        context = attn_weights @ v  # (B, H, L_q, d_v)
        return context, attn_weights


class MultiHeadAttention(nn.Module):
    """完全基于 4 个独立 nn.Linear (W_q, W_k, W_v, W_o) 构建的白盒多头注意力模块。"""

    def __init__(self, d_model: int, num_heads: int, dropout: float = 0.0) -> None:
        super().__init__()
        if d_model % num_heads != 0:
            raise ValueError(f"d_model ({d_model}) 必须能被 num_heads ({num_heads}) 整除！")
        self.d_model = d_model
        self.num_heads = num_heads
        self.head_dim = d_model // num_heads

        self.w_q = nn.Linear(d_model, d_model, bias=True)
        self.w_k = nn.Linear(d_model, d_model, bias=True)
        self.w_v = nn.Linear(d_model, d_model, bias=True)
        self.w_o = nn.Linear(d_model, d_model, bias=True)
        self.sdpa = ScaledDotProductAttention(dropout=dropout)

    def _split_heads(self, x: torch.Tensor) -> torch.Tensor:
        bsz, seq_len, _ = x.shape
        return x.view(bsz, seq_len, self.num_heads, self.head_dim).transpose(1, 2)

    def _merge_heads(self, x: torch.Tensor) -> torch.Tensor:
        bsz, _, seq_len, _ = x.shape
        return x.transpose(1, 2).contiguous().view(bsz, seq_len, self.d_model)

    def forward(
        self,
        x_q: torch.Tensor,
        x_kv: torch.Tensor | None = None,
        causal: bool = False,
        return_weights: bool = False,
    ) -> torch.Tensor | tuple[torch.Tensor, torch.Tensor]:
        kv_source = x_q if x_kv is None else x_kv
        q = self._split_heads(self.w_q(x_q))
        k = self._split_heads(self.w_k(kv_source))
        v = self._split_heads(self.w_v(kv_source))

        context, weights = self.sdpa(q, k, v, causal=causal)
        out = self.w_o(self._merge_heads(context))
        if return_weights:
            return out, weights
        return out


class SinusoidalPositionalEncoding(nn.Module):
    """
    确定性正余弦位置编码 (Vaswani et al., 2017):
      PE(pos, 2i)   = sin(pos / 10000^(2i / d_model))
      PE(pos, 2i+1) = cos(pos / 10000^(2i / d_model))
    """

    def __init__(self, d_model: int, max_len: int = 1024) -> None:
        super().__init__()
        pe = torch.zeros(max_len, d_model, dtype=torch.float32)
        position = torch.arange(0, max_len, dtype=torch.float32).unsqueeze(1)
        div_term = torch.exp(
            torch.arange(0, d_model, 2, dtype=torch.float32) * (-math.log(10000.0) / d_model)
        )
        pe[:, 0::2] = torch.sin(position * div_term)
        pe[:, 1::2] = torch.cos(position * div_term[: pe[:, 1::2].size(1)])
        self.register_buffer("pe", pe.unsqueeze(0), persistent=False)  # (1, max_len, d_model)

    def forward(self, x: torch.Tensor, start_pos: int = 0) -> torch.Tensor:
        seq_len = x.size(1)
        return x + self.pe[:, start_pos : start_pos + seq_len, :].to(dtype=x.dtype)


class TransformerEncoderBlock(nn.Module):
    """
    Pre-LN 架构 Transformer 编码器/因果解码器通用构建块（ACT / SmolVLA 主干同构组件）：
      h = x + Dropout(MHA(LayerNorm(x), causal=causal))
      y = h + Dropout(FFN(LayerNorm(h)))
    """

    def __init__(
        self,
        d_model: int,
        num_heads: int,
        d_ff: int | None = None,
        dropout: float = 0.0,
    ) -> None:
        super().__init__()
        hidden_ff = (4 * d_model) if d_ff is None else d_ff
        self.ln1 = nn.LayerNorm(d_model)
        self.mha = MultiHeadAttention(d_model=d_model, num_heads=num_heads, dropout=dropout)
        self.drop1 = nn.Dropout(dropout)

        self.ln2 = nn.LayerNorm(d_model)
        self.ffn = nn.Sequential(
            nn.Linear(d_model, hidden_ff),
            nn.GELU(),
            nn.Dropout(dropout),
            nn.Linear(hidden_ff, d_model),
        )
        self.drop2 = nn.Dropout(dropout)

    def forward(self, x: torch.Tensor, causal: bool = False) -> torch.Tensor:
        attn_out = self.mha(self.ln1(x), causal=causal)
        assert isinstance(attn_out, torch.Tensor)
        h = x + self.drop1(attn_out)
        return h + self.drop2(self.ffn(self.ln2(h)))


class PatchEmbedViT(nn.Module):
    """
    白盒 Vision Transformer (ViT) 图像分块嵌入与编码器：
      1. 将输入相机 RGB 帧 (B, C=3, H, W) 显式切分为不重叠的 `16x16` 像素块；
      2. 每个 Patch 展平为 `3 * 16 * 16 = 768` 维原始像素向量，经 `nn.Linear(768, d_model)` 线性投影为视觉 Token；
      3. 在序列首部拼接可学习全局聚合 `[CLS]` Token 并叠加可学习二维空间位置嵌入；
      4. 经多层 `TransformerEncoderBlock` 全局空间自注意力交互后，同时输出全局特征与逐块视觉 Token（可直接喂给 ACT / VLA）。
    """

    def __init__(
        self,
        img_size: int = 128,
        patch_size: int = 16,
        in_channels: int = 3,
        d_model: int = 128,
        num_heads: int = 4,
        num_layers: int = 2,
        dropout: float = 0.0,
    ) -> None:
        super().__init__()
        if img_size % patch_size != 0:
            raise ValueError(f"图像尺寸 {img_size} 必须是 patch_size ({patch_size}) 的整数倍！")

        self.img_size = img_size
        self.patch_size = patch_size
        self.grid_size = img_size // patch_size
        self.num_patches = self.grid_size * self.grid_size
        self.patch_dim = in_channels * patch_size * patch_size

        self.patch_proj = nn.Linear(self.patch_dim, d_model)
        self.cls_token = nn.Parameter(torch.zeros(1, 1, d_model))
        self.pos_embed = nn.Parameter(torch.randn(1, 1 + self.num_patches, d_model) * 0.02)
        self.blocks = nn.ModuleList(
            [
                TransformerEncoderBlock(d_model=d_model, num_heads=num_heads, dropout=dropout)
                for _ in range(num_layers)
            ]
        )
        self.norm = nn.LayerNorm(d_model)

    def extract_raw_patches(self, rgb: torch.Tensor) -> torch.Tensor:
        """显式张量分块算子：(B, C, H, W) -> (B, N_patches, C * P * P)，零黑盒直观展现 ViT 分块本质。"""
        bsz, c, h, w = rgb.shape
        p = self.patch_size
        if h != self.img_size or w != self.img_size:
            raise ValueError(f"期望输入分辨率 ({self.img_size}, {self.img_size})，实际收到 ({h}, {w})")
        gh, gw = h // p, w // p
        patches = rgb.view(bsz, c, gh, p, gw, p).permute(0, 2, 4, 1, 3, 5).contiguous()
        return patches.view(bsz, gh * gw, c * p * p)

    def forward(self, rgb: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        """返回 `(cls_global_feat: [B, d_model], patch_tokens: [B, N_patches, d_model])`。"""
        bsz = rgb.size(0)
        flat_patches = self.extract_raw_patches(rgb)        # (B, N, 768)
        tokens = self.patch_proj(flat_patches)              # (B, N, d_model)
        cls_tok = self.cls_token.expand(bsz, -1, -1)        # (B, 1, d_model)
        seq = torch.cat([cls_tok, tokens], dim=1) + self.pos_embed
        for blk in self.blocks:
            seq = blk(seq, causal=False)
        seq = self.norm(seq)
        return seq[:, 0], seq[:, 1:]


def run_self_diagnostics() -> None:
    """张量形状对齐、缩放因子 1/sqrt(d_k) 方差稳定性以及因果掩码防未来信息泄露严格自检。"""
    torch.manual_seed(2026)
    print("=== [CH09 MiniTransformer & PatchEmbedViT 白盒诊断自检] ===")

    # 1. 验证 1/sqrt(d_k) 缩放因子的方差稳定性定理: 当 Q, K ~ N(0, 1) 时，未缩放点积方差为 d_k，缩放后方差恒约为 1.0
    d_k = 64
    q_rand = torch.randn(32, 4, 50, d_k)
    k_rand = torch.randn(32, 4, 50, d_k)
    raw_logits = q_rand @ k_rand.transpose(-2, -1)
    scaled_logits = raw_logits / math.sqrt(d_k)
    var_raw = float(raw_logits.var().item())
    var_scaled = float(scaled_logits.var().item())
    print(f"  [1] 注意力 Logits 方差验证 (d_k={d_k}): 未缩放方差 = {var_raw:.2f} (极易导致 Softmax 梯度饱和消失), 缩放后方差 = {var_scaled:.4f} ≈ 1.0")
    assert 0.85 < var_scaled < 1.15, "缩放点积方差偏离理论值 1.0！"

    # 2. 验证 Causal Mask 严格阻断未来时刻信息泄露
    pe = SinusoidalPositionalEncoding(d_model=128, max_len=128)
    block = TransformerEncoderBlock(d_model=128, num_heads=8, dropout=0.0).eval()
    seq_a = torch.randn(2, 16, 128)
    seq_b = seq_a.clone()
    seq_b[:, 8:, :] += 100.0  # 剧烈篡改第 8~15 步的未来输入
    with torch.no_grad():
        out_a = block(pe(seq_a), causal=True)
        out_b = block(pe(seq_b), causal=True)
    leak_err = float((out_a[:, :8, :] - out_b[:, :8, :]).abs().max().item())
    print(f"  [2] 因果掩码 (Causal Mask) 防穿越检验: 篡改 t>=8 输入后，t<8 输出最大差异 = {leak_err:.3e}")
    assert leak_err < 1e-6, "检测到因果注意力未来信息泄露！"

    # 3. 验证 128x128 RGB 相机帧 16x16 分块 PatchEmbedViT 视觉 Token 形状
    vit = PatchEmbedViT(img_size=128, patch_size=16, d_model=128, num_heads=4, num_layers=2)
    dummy_cam = torch.rand(4, 3, 128, 128)
    cls_feat, patch_tokens = vit(dummy_cam)
    expected_patches = (128 // 16) * (128 // 16)  # 8 * 8 = 64 个视觉 Token
    print(
        f"  [3] PatchEmbedViT 视觉分块检验: 输入 RGB {tuple(dummy_cam.shape)} -> "
        f"[CLS]={tuple(cls_feat.shape)}, 16x16 视觉 Tokens={tuple(patch_tokens.shape)}"
    )
    assert cls_feat.shape == (4, 128) and patch_tokens.shape == (4, expected_patches, 128)
    print("[PASSED] 第 9 章全部白盒 Transformer 模块形状与数学不变性自检通过！")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="白盒 Transformer 与 16x16 Patch ViT 自检")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    _ = parser.parse_args()
    run_self_diagnostics()
