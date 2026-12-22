#!/usr/bin/env python3
"""
第 14 章：100% 本地自包含可秒级跑通的教学版 Flow Matching VLA (`MiniFlowVLA`)
================================================================================
为什么现代开源标杆 VLA (如 Physical Intelligence pi_0 与 HuggingFace SmolVLA) 纷纷转向流匹配 (Flow Matching)？
  1. 离散自回归 Action Token (如 RT-2 / OpenVLA) 将连续弧度量化为 256 个离散桶，丢失高频精细控制分辨率，
     且自回归逐 Token 解码 H*6=96 次极慢，无法跑上 30Hz 闭环；
  2. DDPM/DDIM 扩散路径基于弯曲的方差保持随机微分方程 (VP-SDE)，步数压缩到 <10 步时截断误差增大；
  3. **条件最优传输流匹配 (Conditional Optimal Transport Flow Matching)**：
     直接在先验高斯噪声 x_0 ~ N(0, I) 与真实目标动作块 x_1 之间架设**几何直线桥梁**：
       插值轨迹 : x_t = (1 - t) * x_0 + t * x_1,   t in [0, 1]
       常值速度场: dx_t / dt = x_1 - x_0
     因为真实积分路径是笔直的线段，推理时仅需 **K = 8 步一阶显式欧拉积分**：
       x_{k+1} = x_k + (1 / K) * v_theta(x_k, t_k, multimodal_memory)
     即可极速还原出平滑高精度连续动作块！

本脚本内置四大核心组件：
  ① `ViTPatchEncoder`         : 双视角图像切块 Patchify 视觉编码器
  ② `InstructionEncoder`      : 轻量级词表自然语言指令编码器
  ③ `ProprioStateToken`       : 机械臂本体 6 维状态 Token 投影
  ④ `FlowMatchingActionExpert`: 交叉注意力连续流匹配速度场动作专家头
"""

from __future__ import annotations

import argparse
import math
import re
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class SimpleInstructionTokenizer:
    """零外部依赖的具身操作领域自然语言分词器，固定序列长度并内置常见桌面操作词汇表。"""

    BASE_VOCAB = (
        "<pad>",
        "<unk>",
        "pick",
        "up",
        "grasp",
        "grab",
        "red",
        "blue",
        "green",
        "cube",
        "block",
        "and",
        "place",
        "put",
        "move",
        "into",
        "to",
        "above",
        "hover",
        "over",
        "tray",
        "box",
        "left",
        "right",
        "center",
        "release",
        "open",
        "close",
        "gripper",
        "hold",
        "lift",
        "table",
    )

    def __init__(self, max_seq_len: int = 12) -> None:
        self.max_seq_len = max_seq_len
        self.token_to_id = {w: idx for idx, w in enumerate(self.BASE_VOCAB)}
        self.pad_id = 0
        self.unk_id = 1

    @property
    def vocab_size(self) -> int:
        return len(self.token_to_id)

    def encode(self, text: str) -> list[int]:
        words = re.findall(r"[a-z0-9]+", text.lower())
        ids = [self.token_to_id.get(w, self.unk_id) for w in words[: self.max_seq_len]]
        if len(ids) < self.max_seq_len:
            ids.extend([self.pad_id] * (self.max_seq_len - len(ids)))
        return ids

    def encode_batch(self, texts: list[str], device: torch.device | str = "cpu") -> torch.Tensor:
        batch_ids = [self.encode(t) for t in texts]
        return torch.tensor(batch_ids, dtype=torch.long, device=device)


class ViTPatchEncoder(nn.Module):
    """
    轻量 Vision Transformer 图像切块编码器 (Patchify)：
      将 96x96 RGB 图像按 patch_size=16 切分为 6x6 = 36 个不重叠视觉 Patch Token；
      双视角 (`top_cam` + `wrist_cam`) 合计输出 72 个视觉 Token。
    """

    def __init__(
        self,
        image_size: int = 96,
        patch_size: int = 16,
        d_model: int = 128,
    ) -> None:
        super().__init__()
        if image_size % patch_size != 0:
            raise ValueError(f"image_size={image_size} 必须能被 patch_size={patch_size} 整除")
        self.grid_size = image_size // patch_size
        self.num_patches_per_cam = self.grid_size * self.grid_size

        self.top_patch_proj = nn.Conv2d(
            3, d_model, kernel_size=patch_size, stride=patch_size
        )
        self.wrist_patch_proj = nn.Conv2d(
            3, d_model, kernel_size=patch_size, stride=patch_size
        )
        self.norm = nn.LayerNorm(d_model)
        self.pos_embed = nn.Parameter(
            torch.randn(1, self.num_patches_per_cam, d_model) * 0.02
        )
        self.cam_id_embed = nn.Parameter(torch.randn(2, 1, d_model) * 0.02)

    def forward(self, top_img: torch.Tensor, wrist_img: torch.Tensor) -> torch.Tensor:
        """输入两路 (B, 3, H, W) in [0, 1]，输出 (B, 2 * N_patches, d_model)。"""
        B = top_img.size(0)
        t_feat = self.top_patch_proj(top_img).reshape(B, -1, self.num_patches_per_cam).permute(0, 2, 1)
        w_feat = self.wrist_patch_proj(wrist_img).reshape(B, -1, self.num_patches_per_cam).permute(0, 2, 1)

        t_tok = self.norm(t_feat) + self.pos_embed + self.cam_id_embed[0]
        w_tok = self.norm(w_feat) + self.pos_embed + self.cam_id_embed[1]
        return torch.cat([t_tok, w_tok], dim=1)


class ContinuousFlowTimeEmbed(nn.Module):
    """将连续流匹配时间 t in [0, 1] 映射为傅里叶特征嵌入向量 (B, d_model)。"""

    def __init__(self, d_model: int) -> None:
        super().__init__()
        self.half_dim = d_model // 2
        self.mlp = nn.Sequential(
            nn.Linear(self.half_dim * 2, d_model),
            nn.SiLU(),
            nn.Linear(d_model, d_model),
        )

    def forward(self, t_scalar: torch.Tensor) -> torch.Tensor:
        """输入 t_scalar: (B,) 浮点张量 in [0, 1]。"""
        freqs = torch.exp(
            torch.arange(self.half_dim, device=t_scalar.device, dtype=torch.float32)
            * (-math.log(1000.0) / max(self.half_dim - 1, 1))
        )
        # 乘以 2*pi 放大 [0, 1] 区间相位分辨率
        angles = (t_scalar.float().unsqueeze(-1) * 2.0 * math.pi) * freqs.unsqueeze(0)
        fourier = torch.cat([torch.sin(angles), torch.cos(angles)], dim=-1)
        return self.mlp(fourier)


class MiniFlowVLA(nn.Module):
    """
    教学版视觉-语言-动作流匹配大模型 (VLM Multimodal Prefix + Flow Matching Action Expert)：
      - 多模态前缀上下文 (VLM Backbone) : [Language Tokens | Dual-ViT Patch Tokens | Proprio State Token]
      - 连续动作专家头 (Action Expert)  : 输入当前插值动作序列 x_t (B, H, 6) 与流时间 t in [0, 1]，
        通过 Cross-Attention 读取多模态前缀上下文，输出瞬时向量速度场 v_theta (B, H, 6)！
    """

    def __init__(
        self,
        vocab_size: int = 32,
        max_lang_len: int = 12,
        image_size: int = 96,
        patch_size: int = 16,
        state_dim: int = 6,
        action_dim: int = 6,
        chunk_size: int = 16,
        d_model: int = 128,
        nhead: int = 4,
        num_vlm_layers: int = 2,
        num_expert_layers: int = 2,
    ) -> None:
        super().__init__()
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.chunk_size = chunk_size
        self.d_model = d_model

        # 1. 自然语言指令编码
        self.word_embed = nn.Embedding(vocab_size, d_model, padding_idx=0)
        self.lang_pos_embed = nn.Parameter(torch.randn(1, max_lang_len, d_model) * 0.02)

        # 2. 双视角图像切块编码
        self.vision_encoder = ViTPatchEncoder(
            image_size=image_size, patch_size=patch_size, d_model=d_model
        )

        # 3. 本体状态编码
        self.state_proj = nn.Sequential(
            nn.Linear(state_dim, d_model),
            nn.LayerNorm(d_model),
        )

        # 多模态联合自注意力主干 (模拟 VLM Prefix Encoder)
        vlm_layer = nn.TransformerEncoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=d_model * 3,
            dropout=0.05,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.vlm_backbone = nn.TransformerEncoder(vlm_layer, num_layers=num_vlm_layers)

        # 4. 流匹配连续动作专家头 (Action Expert)
        self.noisy_action_proj = nn.Linear(action_dim, d_model)
        self.flow_time_embed = ContinuousFlowTimeEmbed(d_model)
        self.action_chunk_pos = nn.Parameter(torch.randn(1, chunk_size, d_model) * 0.02)

        expert_layer = nn.TransformerDecoderLayer(
            d_model=d_model,
            nhead=nhead,
            dim_feedforward=d_model * 3,
            dropout=0.05,
            activation="gelu",
            batch_first=True,
            norm_first=True,
        )
        self.action_expert = nn.TransformerDecoder(expert_layer, num_layers=num_expert_layers)
        self.velocity_head = nn.Sequential(
            nn.LayerNorm(d_model),
            nn.Linear(d_model, d_model),
            nn.SiLU(),
            nn.Linear(d_model, action_dim),
        )

    def encode_multimodal_context(
        self,
        token_ids: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        qpos: torch.Tensor,
    ) -> torch.Tensor:
        """
        将语言、双路图像与本体关节角融合编码为统一上下文记忆张量。
        注意：在推理时的 K=8 步欧拉积分循环中，本函数**只执行 1 次**（等价于 KV-Cache 复用）！
        """
        lang_tok = self.word_embed(token_ids) + self.lang_pos_embed[:, : token_ids.size(1), :]
        vis_tok = self.vision_encoder(top_img, wrist_img)
        state_tok = self.state_proj(qpos).unsqueeze(1)

        multimodal_seq = torch.cat([lang_tok, vis_tok, state_tok], dim=1)
        return self.vlm_backbone(multimodal_seq)

    def predict_velocity(
        self,
        x_t: torch.Tensor,
        t_flow: torch.Tensor,
        context_memory: torch.Tensor,
    ) -> torch.Tensor:
        """给定当前流状态 x_t (B, H, 6)、时间 t in [0, 1] 与缓存的多模态记忆，预测速度场 v_theta (B, H, 6)。"""
        t_emb = self.flow_time_embed(t_flow).unsqueeze(1)  # (B, 1, D)
        act_tokens = self.noisy_action_proj(x_t) + self.action_chunk_pos + t_emb
        decoded = self.action_expert(tgt=act_tokens, memory=context_memory)
        return self.velocity_head(decoded)

    def compute_flow_matching_loss(
        self,
        token_ids: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        qpos: torch.Tensor,
        target_actions_x1: torch.Tensor,
    ) -> torch.Tensor:
        """
        条件流匹配训练损失：
          1. 采样 t ~ U(0, 1) 与高斯噪声起点 x_0 ~ N(0, I)
          2. 线性插值点 x_t = (1 - t) * x_0 + t * x_1
          3. 目标恒定速度场 v_target = x_1 - x_0
          4. Loss = MSE(v_theta(x_t, t, cond), v_target)
        """
        B = qpos.size(0)
        memory = self.encode_multimodal_context(token_ids, top_img, wrist_img, qpos)

        t = torch.rand(B, device=qpos.device, dtype=qpos.dtype)
        x_0 = torch.randn_like(target_actions_x1)

        t_view = t.view(B, 1, 1)
        x_t = (1.0 - t_view) * x_0 + t_view * target_actions_x1
        v_target = target_actions_x1 - x_0

        v_pred = self.predict_velocity(x_t, t, memory)
        return F.mse_loss(v_pred, v_target)

    @torch.no_grad()
    def sample_actions_euler(
        self,
        token_ids: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        qpos: torch.Tensor,
        euler_steps: int = 8,
        deterministic_noise: bool = False,
    ) -> torch.Tensor:
        """
        K=8 步一阶显式欧拉常微分方程求解器 (Euler ODE Integrator)：
          x_{k+1} = x_k + (1 / K) * v_theta(x_k, k / K, memory),  k = 0, ..., K-1
        多模态主干仅算 1 次，动作专家头轻量迭代 8 次即可生成平滑归一化动作块 (B, H, 6)。
        """
        B = qpos.size(0)
        memory = self.encode_multimodal_context(token_ids, top_img, wrist_img, qpos)

        shape = (B, self.chunk_size, self.action_dim)
        if deterministic_noise:
            x_k = torch.zeros(shape, device=qpos.device, dtype=qpos.dtype)
        else:
            x_k = torch.randn(shape, device=qpos.device, dtype=qpos.dtype)

        dt = 1.0 / float(euler_steps)
        for step_k in range(euler_steps):
            t_val = step_k * dt
            t_batch = torch.full((B,), t_val, device=qpos.device, dtype=qpos.dtype)
            v_k = self.predict_velocity(x_k, t_batch, memory)
            x_k = x_k + dt * v_k

        return torch.clamp(x_k, -1.0, 1.0)


def run_language_conditioned_flow_demo(quick: bool = False, euler_steps: int = 8) -> None:
    """
    本地秒级验证实验：
      构造完全相同的视觉画面与初始机械臂姿态，但配对两条语义截然不同的自然语言指令：
        - 指令 A: "pick red cube and place into blue tray" -> 目标动作序列转向右侧托盘 (shoulder_pan -> -0.65, 夹爪闭合 0.0 -> -1.0)
        - 指令 B: "hover above red cube and open gripper"  -> 目标动作序列停在左侧红块上方 (shoulder_pan -> +0.35, 夹爪张开 +1.0)
      验证 MiniFlowVLA 能否学会按语言语义调制流匹配速度场，并用 8 步欧拉积分精准复现对应动作分支！
    """
    torch.manual_seed(2026)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

    tokenizer = SimpleInstructionTokenizer(max_seq_len=12)
    model = MiniFlowVLA(
        vocab_size=tokenizer.vocab_size,
        max_lang_len=12,
        image_size=96,
        patch_size=16,
        chunk_size=16,
        d_model=96 if quick else 128,
        num_vlm_layers=2,
        num_expert_layers=2,
    ).to(device)

    cmd_a = "pick red cube and place into blue tray"
    cmd_b = "hover above red cube and open gripper"

    # 构造固定共享的视觉输入与初始本体状态
    shared_top = torch.rand(1, 3, 96, 96, device=device)
    shared_wrist = torch.rand(1, 3, 96, 96, device=device)
    shared_qpos = torch.zeros(1, 6, device=device)

    s = torch.linspace(0.0, 1.0, 16, device=device).unsqueeze(-1)  # (16, 1)
    # 指令 A 对应的平滑目标轨迹 (向托盘旋转并闭爪)
    traj_a = torch.cat(
        [-0.65 * s, 0.40 * s, 0.50 * s, 0.25 * s, torch.zeros_like(s), -0.95 * torch.ones_like(s)],
        dim=-1,
    )
    # 指令 B 对应的平滑目标轨迹 (在红木块正上方悬停并开爪)
    traj_b = torch.cat(
        [+0.35 * s, 0.20 * s, 0.30 * s, 0.15 * s, torch.zeros_like(s), +0.95 * torch.ones_like(s)],
        dim=-1,
    )

    optimizer = torch.optim.AdamW(model.parameters(), lr=1.5e-3, weight_decay=1e-4)
    steps = 80 if quick else 180
    B_half = 8

    t0 = time.perf_counter()
    model.train()
    final_loss = 0.0
    for _ in range(steps):
        texts = [cmd_a] * B_half + [cmd_b] * B_half
        tok_ids = tokenizer.encode_batch(texts, device=device)
        top_b = shared_top.expand(B_half * 2, -1, -1, -1)
        wrist_b = shared_wrist.expand(B_half * 2, -1, -1, -1)
        qpos_b = shared_qpos.expand(B_half * 2, -1)

        gt_a = traj_a.unsqueeze(0).expand(B_half, -1, -1) + 0.01 * torch.randn(
            B_half, 16, 6, device=device
        )
        gt_b = traj_b.unsqueeze(0).expand(B_half, -1, -1) + 0.01 * torch.randn(
            B_half, 16, 6, device=device
        )
        gt_x1 = torch.clamp(torch.cat([gt_a, gt_b], dim=0), -1.0, 1.0)

        loss = model.compute_flow_matching_loss(tok_ids, top_b, wrist_b, qpos_b, gt_x1)
        optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 1.0)
        optimizer.step()
        final_loss = float(loss.detach().cpu().item())

    train_sec = time.perf_counter() - t0

    # 推理测试：相同画面下仅切换自然语言指令，执行 K 步欧拉积分
    model.eval()
    eval_ids = tokenizer.encode_batch([cmd_a, cmd_b], device=device)
    t_inf0 = time.perf_counter()
    pred_chunks = model.sample_actions_euler(
        eval_ids,
        shared_top.expand(2, -1, -1, -1),
        shared_wrist.expand(2, -1, -1, -1),
        shared_qpos.expand(2, -1),
        euler_steps=euler_steps,
    )
    infer_ms = (time.perf_counter() - t_inf0) * 1000.0

    err_a = float(F.l1_loss(pred_chunks[0], traj_a).cpu().item())
    err_b = float(F.l1_loss(pred_chunks[1], traj_b).cpu().item())
    end_a = pred_chunks[0, -1].cpu().numpy()
    end_b = pred_chunks[1, -1].cpu().numpy()

    print("=" * 84)
    print(f" 第 14 章 MiniFlowVLA 流匹配多模态训练与 {euler_steps} 步欧拉积分验证 (设备: {device})")
    print("-" * 84)
    print(
        f"训练步数={steps}, 最终速度场 MSE={final_loss:.5f}, 训练耗时={train_sec:.2f}s, "
        f"K={euler_steps} 步欧拉推理耗时={infer_ms:.2f} ms"
    )
    print(
        f"指令 A ('{cmd_a}')\n"
        f"  -> 生成末帧动作: pan={end_a[0]:+.3f} (真值 -0.650), gripper={end_a[5]:+.3f} (真值 -0.950) | L1误差={err_a:.4f}"
    )
    print(
        f"指令 B ('{cmd_b}')\n"
        f"  -> 生成末帧动作: pan={end_b[0]:+.3f} (真值 +0.350), gripper={end_b[5]:+.3f} (真值 +0.950) | L1误差={err_b:.4f}"
    )
    print("=" * 84)


def main() -> None:
    parser = argparse.ArgumentParser(description="教学版 Flow Matching VLA (MiniFlowVLA) 本地实验")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    parser.add_argument("--euler-steps", type=int, default=8, help="流匹配欧拉积分步数 K (默认: 8)")
    args = parser.parse_args()
    run_language_conditioned_flow_demo(quick=args.quick, euler_steps=args.euler_steps)


if __name__ == "__main__":
    main()
