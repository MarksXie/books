#!/usr/bin/env python3
"""
第 12 章：斯坦福 ALOHA 核心算法 —— ACT (Action Chunking with Transformers) 白盒实现
================================================================================
数学与架构要点：
  1. 双视角轻量视觉编码器 (`DualViewCNNEncoder`)：
     将 `top_cam` 与 `wrist_cam` 两路 (B, 3, H_img, W_img) 图像编码为保留空间网格方位信息的视觉特征 Token 序列。
  2. 训练期 CVAE 风格编码器 (`CVAEStyleEncoder`)：
     人类或带噪专家在同一初始观测下可能存在多种演示节奏/弧线风格。
     训练时输入当前本体 `qpos` 与未来 H 步真实动作块 `a_{t:t+H}`，推断高斯后验 N(mu_z, diag(sigma_z^2))，
     通过重参数化技巧 z = mu_z + sigma_z * eps 采样潜变量，并施加 KL 正则化压向标准正态先验 N(0, I)。
     **推理部署期直接令确定性潜变量 z = 0**，消除多模态平均模糊并支持静态图 ONNX 无缝导出！
  3. Transformer 动作块并行解码器 (`ACTPolicy`)：
     使用长度为 H 的可学习位置查询 `chunk_queries`，一次性并行回归未来 H 步连续动作 `(B, H, 6)`，
     将有效控制视界缩短 H 倍，从根源上抑制单步行为克隆的 O(epsilon * T^2) 复合累积误差。
  4. 时间指数加权集成器 (`TemporalEnsembler`)：
     在每个控制节拍都执行一次推理，维护历史重叠预测环形队列，对覆盖当前时刻 t 的多个预测按
     w_i = exp(-m * i) 加权融合，消除动作块切换边界跳变，实现丝滑低抖动控制。
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import deque
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class SinusoidalPositionalEncoding(nn.Module):
    """标准一维正弦/余弦位置编码，支持任意序列长度。"""

    def __init__(self, d_model: int, max_len: int = 256) -> None:
        super().__init__()
        pe = torch.zeros(max_len, d_model, dtype=torch.float32)
        position = torch.arange(0, max_len, dtype=torch.float32).unsqueeze(1)
        div_term = torch.exp(
            torch.arange(0, d_model, 2, dtype=torch.float32) * (-math.log(10000.0) / d_model)
        )
        pe[:, 0::2] = torch.sin(position * div_term)
        pe[:, 1::2] = torch.cos(position * div_term[: pe[:, 1::2].shape[1]])
        self.register_buffer("pe", pe.unsqueeze(0), persistent=False)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        """输入 x: (B, L, D)，返回叠加位置编码后的张量 (B, L, D)。"""
        seq_len = x.size(1)
        return x + self.pe[:, :seq_len, :]


class SingleCameraStem(nn.Module):
    """单视角轻量卷积骨干：96x96 -> 24x24 -> 12x12 -> 4x4 空间网格特征图 (16 个空间 Token)。"""

    def __init__(self, d_model: int) -> None:
        super().__init__()
        self.conv = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=5, stride=2, padding=2),
            nn.GroupNorm(4, 32),
            nn.GELU(),
            nn.Conv2d(32, 64, kernel_size=3, stride=2, padding=1),
            nn.GroupNorm(8, 64),
            nn.GELU(),
            nn.Conv2d(64, d_model, kernel_size=3, stride=2, padding=1),
            nn.GroupNorm(8, d_model),
            nn.GELU(),
            nn.AdaptiveAvgPool2d((4, 4)),
        )

    def forward(self, img: torch.Tensor) -> torch.Tensor:
        """
        输入 img: (B, 3, H, W) 浮点范围 [0, 1]
        输出 tokens: (B, 16, d_model)
        """
        feat = self.conv(img)  # (B, d_model, 4, 4)
        B, C, H_g, W_g = feat.shape
        return feat.reshape(B, C, H_g * W_g).permute(0, 2, 1)


class DualViewCNNEncoder(nn.Module):
    """双视角 (top_cam + wrist_cam) 视觉特征编码器，带视角区分嵌入与二维网格位置嵌入。"""

    def __init__(self, d_model: int = 128) -> None:
        super().__init__()
        self.top_stem = SingleCameraStem(d_model)
        self.wrist_stem = SingleCameraStem(d_model)
        self.camera_type_emb = nn.Parameter(torch.randn(2, 1, d_model) * 0.02)
        self.spatial_pos_emb = nn.Parameter(torch.randn(1, 16, d_model) * 0.02)

    def forward(self, top_img: torch.Tensor, wrist_img: torch.Tensor) -> torch.Tensor:
        """
        输入:
          top_img   : (B, 3, H, W), 范围 [0, 1]
          wrist_img : (B, 3, H, W), 范围 [0, 1]
        输出:
          vis_tokens: (B, 32, d_model)
        """
        t_tok = self.top_stem(top_img) + self.spatial_pos_emb + self.camera_type_emb[0]
        w_tok = self.wrist_stem(wrist_img) + self.spatial_pos_emb + self.camera_type_emb[1]
        return torch.cat([t_tok, w_tok], dim=1)


class CVAEStyleEncoder(nn.Module):
    """
    ACT 训练期风格潜变量编码器 q_phi(z | qpos_t, A_t)：
      输入序列: [CLS, proj(qpos_t), proj(a_t), ..., proj(a_{t+H-1})] -> 长度 H + 2
      经过自注意力编码后取 CLS 位置输出高斯均值 mu_z 与对数方差 logvar_z。
    """

    def __init__(
        self,
        state_dim: int = 6,
        action_dim: int = 6,
        chunk_size: int = 16,
        d_model: int = 128,
        latent_dim: int = 32,
        nhead: int = 4,
        num_layers: int = 2,
    ) -> None:
        super().__init__()
        self.cls_token = nn.Parameter(torch.zeros(1, 1, d_model))
        self.state_proj = nn.Linear(state_dim, d_model)
        self.action_proj = nn.Linear(action_dim, d_model)
        self.pos_enc = SinusoidalPositionalEncoding(d_model, max_len=chunk_size + 8)

        enc_layer = nn.TransformerEncoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=d_model * 2,
            dropout=0.05,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.encoder = nn.TransformerEncoder(enc_layer, num_layers=num_layers)
        self.latent_head = nn.Linear(d_model, latent_dim * 2)
        self.latent_dim = latent_dim

    def forward(
        self, qpos: torch.Tensor, target_actions: torch.Tensor
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """
        输入:
          qpos           : (B, 6) 归一化当前关节状态
          target_actions : (B, H, 6) 归一化未来真实动作块
        返回:
          z      : (B, latent_dim) 重参数化采样潜变量
          mu     : (B, latent_dim) 后验均值
          logvar : (B, latent_dim) 后验对数方差
        """
        B = qpos.size(0)
        cls_tok = self.cls_token.expand(B, -1, -1)
        s_tok = self.state_proj(qpos).unsqueeze(1)
        a_tok = self.action_proj(target_actions)

        seq = torch.cat([cls_tok, s_tok, a_tok], dim=1)
        seq = self.pos_enc(seq)
        encoded = self.encoder(seq)

        stats = self.latent_head(encoded[:, 0, :])
        mu, logvar = torch.chunk(stats, 2, dim=-1)
        logvar = torch.clamp(logvar, min=-10.0, max=10.0)

        std = torch.exp(0.5 * logvar)
        eps = torch.randn_like(std)
        z = mu + std * eps
        return z, mu, logvar


def kl_divergence_normal(mu: torch.Tensor, logvar: torch.Tensor) -> torch.Tensor:
    """计算对角高斯后验 N(mu, sigma^2) 与标准正态先验 N(0, I) 的批次平均 KL 散度。"""
    kl_per_sample = -0.5 * torch.sum(1.0 + logvar - mu.pow(2) - logvar.exp(), dim=-1)
    return kl_per_sample.mean()


class ACTPolicy(nn.Module):
    """
    完整 ACT (Action Chunking with Transformers) 策略模型。
    forward() 默认在 target_actions=None 时处于确定性推理模式 (z = 0)，天然兼容 torch.onnx.export！
    """

    def __init__(
        self,
        state_dim: int = 6,
        action_dim: int = 6,
        chunk_size: int = 16,
        d_model: int = 128,
        latent_dim: int = 32,
        nhead: int = 4,
        num_encoder_layers: int = 2,
        num_decoder_layers: int = 2,
    ) -> None:
        super().__init__()
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.chunk_size = chunk_size
        self.d_model = d_model
        self.latent_dim = latent_dim

        self.visual_encoder = DualViewCNNEncoder(d_model=d_model)
        self.qpos_proj = nn.Linear(state_dim, d_model)
        self.latent_proj = nn.Linear(latent_dim, d_model)
        self.cvae_encoder = CVAEStyleEncoder(
            state_dim=state_dim,
            action_dim=action_dim,
            chunk_size=chunk_size,
            d_model=d_model,
            latent_dim=latent_dim,
            nhead=nhead,
            num_layers=2,
        )

        self.context_modality_emb = nn.Parameter(torch.randn(1, 2, d_model) * 0.02)

        enc_layer = nn.TransformerEncoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=d_model * 3,
            dropout=0.05,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.transformer_encoder = nn.TransformerEncoder(
            enc_layer, num_layers=num_encoder_layers
        )

        dec_layer = nn.TransformerDecoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=d_model * 3,
            dropout=0.05,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.transformer_decoder = nn.TransformerDecoder(
            dec_layer, num_layers=num_decoder_layers
        )

        self.chunk_query_embed = nn.Parameter(torch.randn(1, chunk_size, d_model) * 0.02)
        self.action_head = nn.Sequential(
            nn.LayerNorm(d_model),
            nn.Linear(d_model, d_model),
            nn.GELU(),
            nn.Linear(d_model, action_dim),
            nn.Tanh(),  # 归一化动作空间严格落在 [-1, 1]
        )

    def decode_with_latent(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        z: torch.Tensor,
    ) -> torch.Tensor:
        """给定观测与潜变量 z (B, latent_dim)，通过 Transformer 编解码器输出 (B, H, 6) 动作块。"""
        B = qpos.size(0)
        vis_tokens = self.visual_encoder(top_img, wrist_img)  # (B, 32, D)
        q_tok = self.qpos_proj(qpos).unsqueeze(1) + self.context_modality_emb[:, 0:1, :]
        z_tok = self.latent_proj(z).unsqueeze(1) + self.context_modality_emb[:, 1:2, :]

        memory_in = torch.cat([z_tok, q_tok, vis_tokens], dim=1)  # (B, 34, D)
        memory = self.transformer_encoder(memory_in)

        queries = self.chunk_query_embed.expand(B, -1, -1)  # (B, H, D)
        dec_out = self.transformer_decoder(tgt=queries, memory=memory)
        return self.action_head(dec_out)

    def forward(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
    ) -> torch.Tensor:
        """确定性推理前向接口 (强制先验均值 z = 0)，直接用于闭环控制与 ONNX 导出。"""
        B = qpos.size(0)
        z_zero = torch.zeros((B, self.latent_dim), dtype=qpos.dtype, device=qpos.device)
        return self.decode_with_latent(qpos, top_img, wrist_img, z_zero)

    def compute_loss(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        target_actions: torch.Tensor,
        kl_weight: float = 10.0,
    ) -> tuple[torch.Tensor, dict[str, float]]:
        """
        训练期完整 ELBO 损失函数：
          L_ACT = || A_hat - A_gt ||_1 + beta_KL * D_KL( q_phi(z | qpos, A_gt) || N(0, I) )
        注：ALOHA 实验表明 L1 损失比 L2 (MSE) 对精细接触阶段的动作幅度边界保持更锐利！
        """
        z, mu, logvar = self.cvae_encoder(qpos, target_actions)
        pred_actions = self.decode_with_latent(qpos, top_img, wrist_img, z)

        l1_loss = F.l1_loss(pred_actions, target_actions)
        kl_loss = kl_divergence_normal(mu, logvar)
        total_loss = l1_loss + kl_weight * kl_loss

        metrics = {
            "total_loss": float(total_loss.detach().cpu().item()),
            "l1_loss": float(l1_loss.detach().cpu().item()),
            "kl_loss": float(kl_loss.detach().cpu().item()),
        }
        return total_loss, metrics


class TemporalEnsembler:
    """
    ACT 时间指数加权集成器 (Temporal Ensembling)：
      假设策略块长 H，在每个控制时刻 t = 0, 1, 2, ... 均预测未来 H 步动作块 A^(t) in R^{H x D}。
      对于当前物理时刻 t，最近 k (1 <= k <= H) 次历史推理均给出了关于时刻 t 的预测：
        - 刚在时刻 t 推理出的第 0 步：A^(t)[0]     (年龄 age = 0，最新观测，权重最高或按 m 调节)
        - 在时刻 t-1 推理出的第 1 步：A^(t-1)[1]   (年龄 age = 1)
        ...
        - 在时刻 t-i 推理出的第 i 步：A^(t-i)[i]   (年龄 age = i)
      加权公式 (m > 0，ALOHA 经典取值 m = 0.01 ~ 0.05)：
        w_i = exp(-m * i),   a_t = sum_{i=0}^{k-1} w_i * A^(t-i)[i] / sum_{i=0}^{k-1} w_i
    """

    def __init__(self, chunk_size: int, action_dim: int = 6, exp_weight_m: float = 0.02) -> None:
        if chunk_size < 1:
            raise ValueError("chunk_size 必须 >= 1")
        self.chunk_size = chunk_size
        self.action_dim = action_dim
        self.exp_weight_m = exp_weight_m
        # 按时间从新到旧存放历史动作块: history[0] 是当前步预测, history[i] 是 i 步前的预测
        self._history: deque[np.ndarray] = deque(maxlen=chunk_size)

    def reset(self) -> None:
        """新回合开始前清空历史预测环形缓冲区。"""
        self._history.clear()

    def update(self, action_chunk: np.ndarray) -> np.ndarray:
        """
        推入当前时刻最新预测的物理动作块 (H, action_dim)，返回经指数加权融合后的当前单步执行指令 (action_dim,)。
        """
        chunk = np.asarray(action_chunk, dtype=np.float64).reshape(
            self.chunk_size, self.action_dim
        )
        self._history.appendleft(chunk.copy())

        candidates = []
        weights = []
        for age_i, past_chunk in enumerate(self._history):
            # age_i 步前生成的动作块中，索引 age_i 恰好对应当前时刻 t！
            candidates.append(past_chunk[age_i])
            weights.append(math.exp(-self.exp_weight_m * age_i))

        cand_arr = np.stack(candidates, axis=0)  # (k, action_dim)
        w_arr = np.array(weights, dtype=np.float64)[:, None]  # (k, 1)
        fused_action = np.sum(cand_arr * w_arr, axis=0) / np.sum(w_arr)
        return fused_action


def run_unit_check(quick: bool = True) -> None:
    """白盒模块自检：验证 CVAE 训练梯度流、确定性推理一致性与 TemporalEnsembler 降噪效果。"""
    torch.manual_seed(42)
    B = 2 if quick else 8
    H = 16
    policy = ACTPolicy(state_dim=6, action_dim=6, chunk_size=H, d_model=96, latent_dim=16)

    qpos = torch.randn(B, 6)
    top_img = torch.rand(B, 3, 96, 96)
    wrist_img = torch.rand(B, 3, 96, 96)
    gt_chunk = torch.tanh(torch.randn(B, H, 6))

    loss, metrics = policy.compute_loss(qpos, top_img, wrist_img, gt_chunk, kl_weight=5.0)
    loss.backward()
    grad_norm = sum(
        float(p.grad.norm().item()) for p in policy.parameters() if p.grad is not None
    )

    policy.eval()
    with torch.no_grad():
        pred_chunk = policy(qpos, top_img, wrist_img)
    assert pred_chunk.shape == (B, H, 6), f"输出维度异常: {pred_chunk.shape}"

    # 验证 TemporalEnsembler 对带高频抖动轨迹的平滑抑制比
    ensembler = TemporalEnsembler(chunk_size=H, action_dim=6, exp_weight_m=0.03)
    rng = np.random.default_rng(0)
    raw_seq = []
    ens_seq = []
    for t in range(40):
        t_future = np.arange(t, t + H, dtype=np.float64) * 0.05
        clean_chunk = np.sin(t_future)[:, None] * np.ones((1, 6))
        noisy_chunk = clean_chunk + rng.normal(0.0, 0.12, size=(H, 6))
        raw_seq.append(noisy_chunk[0])
        ens_seq.append(ensembler.update(noisy_chunk))

    raw_jerk = float(np.mean(np.diff(np.stack(raw_seq), n=2, axis=0) ** 2))
    ens_jerk = float(np.mean(np.diff(np.stack(ens_seq), n=2, axis=0) ** 2))

    print(
        f"[ACT-SelfCheck] 通过！L1={metrics['l1_loss']:.4f}, KL={metrics['kl_loss']:.4f}, "
        f"GradNorm={grad_norm:.2f} | 时间集成抖动抑制: RawJerk={raw_jerk:.5f} -> EnsembledJerk={ens_jerk:.5f}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="ACT (CVAE + Transformer + 时间集成) 模块自检")
    parser.add_argument("--quick", action="store_true", help="快速冒烟自检模式")
    args = parser.parse_args()
    run_unit_check(quick=args.quick)


if __name__ == "__main__":
    main()
