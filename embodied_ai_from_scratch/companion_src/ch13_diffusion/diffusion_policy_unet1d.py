#!/usr/bin/env python3
"""
第 13 章：Chi et al. (RSS 2023) 条件一维时序卷积 U-Net (`ConditionalUnet1D`) PyTorch 实现
================================================================================
架构解析：
  1. 动作块张量视角转换：
     将输入的带噪未来 H 步 6 维动作块 `(B, H, 6)` 转置为 1D 时序多通道信号 `(B, 6, H)`，
     使一维卷积核 (`Conv1d`, kernel_size=3/5) 沿未来时间轴提取平滑的速度与加速度局部相关性！
  2. 正弦扩散时间步嵌入 (`SinusoidalTimestepEmb`)：
     将离散时间步 `t in {0..99}` 编码为高维傅里叶特征，并与双视角视觉特征 + 本体 `qpos` 拼接为全局条件向量 `cond`。
  3. FiLM (Feature-wise Linear Modulation) 条件残差块 (`ConditionalResidualBlock1D`)：
     由 `cond` 经线性层预测每个卷积通道的缩放因子 `gamma` 与偏置 `beta`：
       FiLM(h, cond) = (1 + gamma) * GroupNorm(Conv1d(h)) + beta
     确保视觉感知与去噪阶段精确调制每一层动作特征图！
  4. 多尺度 U-Net 跳跃连接：
     H=16 -> H=8 -> H=4 (瓶颈全局上下文感受野) -> H=8 -> H=16，输出同维度的预测噪声 `eps_theta (B, H, 6)`。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import torch
import torch.nn as nn

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.act_cvae_policy import DualViewCNNEncoder
from ch13_diffusion.ddpm_ddim_scheduler import NoiseScheduler


class SinusoidalTimestepEmb(nn.Module):
    """扩散时间步 t 的连续正弦位置嵌入层。"""

    def __init__(self, dim: int) -> None:
        super().__init__()
        self.dim = dim

    def forward(self, timesteps: torch.Tensor) -> torch.Tensor:
        """输入 timesteps: (B,) long/float，返回 (B, dim)。"""
        half_dim = self.dim // 2
        emb_scale = math.log(10000.0) / max(half_dim - 1, 1)
        freqs = torch.exp(
            torch.arange(half_dim, device=timesteps.device, dtype=torch.float32) * (-emb_scale)
        )
        args = timesteps.float().unsqueeze(-1) * freqs.unsqueeze(0)
        emb = torch.cat([torch.sin(args), torch.cos(args)], dim=-1)
        if self.dim % 2 == 1:
            emb = torch.cat([emb, torch.zeros_like(emb[:, :1])], dim=-1)
        return emb


class Conv1dBlock(nn.Module):
    """基础 1D 时序卷积块: Conv1d -> GroupNorm -> Mish。"""

    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        kernel_size: int = 3,
        n_groups: int = 8,
    ) -> None:
        super().__init__()
        groups = min(n_groups, out_channels)
        while out_channels % groups != 0 and groups > 1:
            groups -= 1
        self.conv = nn.Conv1d(
            in_channels,
            out_channels,
            kernel_size=kernel_size,
            padding=kernel_size // 2,
        )
        self.norm = nn.GroupNorm(groups, out_channels)
        self.act = nn.Mish()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.act(self.norm(self.conv(x)))


class ConditionalResidualBlock1D(nn.Module):
    """
    带 FiLM (Feature-wise Linear Modulation) 调制的条件 1D 残差卷积块：
      h = Conv1dBlock_1(x)
      (gamma, beta) = Linear(Mish(cond))
      h = (1 + gamma) * h + beta
      out = Conv1dBlock_2(h) + ResidualProj(x)
    """

    def __init__(
        self,
        in_channels: int,
        out_channels: int,
        cond_dim: int,
        kernel_size: int = 3,
        n_groups: int = 8,
    ) -> None:
        super().__init__()
        self.out_channels = out_channels
        self.block1 = Conv1dBlock(in_channels, out_channels, kernel_size, n_groups)
        self.block2 = Conv1dBlock(out_channels, out_channels, kernel_size, n_groups)

        self.cond_encoder = nn.Sequential(
            nn.Mish(),
            nn.Linear(cond_dim, out_channels * 2),
        )
        self.residual_conv = (
            nn.Conv1d(in_channels, out_channels, kernel_size=1)
            if in_channels != out_channels
            else nn.Identity()
        )

    def forward(self, x: torch.Tensor, cond: torch.Tensor) -> torch.Tensor:
        """
        输入:
          x   : (B, C_in, H)
          cond: (B, cond_dim)
        输出:
          out : (B, C_out, H)
        """
        h = self.block1(x)
        film = self.cond_encoder(cond).unsqueeze(-1)  # (B, 2 * C_out, 1)
        gamma, beta = torch.chunk(film, 2, dim=1)
        h = (1.0 + gamma) * h + beta
        h = self.block2(h)
        return h + self.residual_conv(x)


class Downsample1d(nn.Module):
    """沿时间轴步长减半 H -> H // 2。"""

    def __init__(self, channels: int) -> None:
        super().__init__()
        self.conv = nn.Conv1d(channels, channels, kernel_size=3, stride=2, padding=1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.conv(x)


class Upsample1d(nn.Module):
    """沿时间轴步长翻倍 H -> H * 2。"""

    def __init__(self, channels: int) -> None:
        super().__init__()
        self.conv = nn.ConvTranspose1d(
            channels, channels, kernel_size=4, stride=2, padding=1
        )

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.conv(x)


class ConditionalUnet1D(nn.Module):
    """
    面向动作块去噪的条件 1D 时序 U-Net。
    要求输入动作块长度 H 为 4 的整数倍 (例如 H=16 或 H=24)，以确保两次下采样与上采样精确对齐。
    """

    def __init__(
        self,
        action_dim: int = 6,
        global_cond_dim: int = 134,
        diffusion_step_embed_dim: int = 64,
        down_dims: tuple[int, int, int] = (64, 128, 256),
        kernel_size: int = 3,
    ) -> None:
        super().__init__()
        if len(down_dims) != 3:
            raise ValueError("本教学版 U-Net 固定采用 3 级特征通道配置 (如 64, 128, 256)")

        self.action_dim = action_dim
        self.time_mlp = nn.Sequential(
            SinusoidalTimestepEmb(diffusion_step_embed_dim),
            nn.Linear(diffusion_step_embed_dim, diffusion_step_embed_dim * 2),
            nn.Mish(),
            nn.Linear(diffusion_step_embed_dim * 2, diffusion_step_embed_dim),
        )
        cond_dim = diffusion_step_embed_dim + global_cond_dim

        c0, c1, c2 = down_dims

        # 编码下采样路径: H -> H/2 -> H/4
        self.down1_res1 = ConditionalResidualBlock1D(action_dim, c0, cond_dim, kernel_size)
        self.down1_res2 = ConditionalResidualBlock1D(c0, c0, cond_dim, kernel_size)
        self.downsample1 = Downsample1d(c0)

        self.down2_res1 = ConditionalResidualBlock1D(c0, c1, cond_dim, kernel_size)
        self.down2_res2 = ConditionalResidualBlock1D(c1, c1, cond_dim, kernel_size)
        self.downsample2 = Downsample1d(c1)

        self.down3_res1 = ConditionalResidualBlock1D(c1, c2, cond_dim, kernel_size)
        self.down3_res2 = ConditionalResidualBlock1D(c2, c2, cond_dim, kernel_size)

        # 瓶颈层 (H/4)
        self.mid_block1 = ConditionalResidualBlock1D(c2, c2, cond_dim, kernel_size)
        self.mid_block2 = ConditionalResidualBlock1D(c2, c2, cond_dim, kernel_size)

        # 解码跳跃上采样路径: H/4 -> H/2 -> H
        self.up2_res1 = ConditionalResidualBlock1D(c2 + c2, c1, cond_dim, kernel_size)
        self.up2_res2 = ConditionalResidualBlock1D(c1, c1, cond_dim, kernel_size)
        self.upsample2 = Upsample1d(c1)

        self.up1_res1 = ConditionalResidualBlock1D(c1 + c1, c0, cond_dim, kernel_size)
        self.up1_res2 = ConditionalResidualBlock1D(c0, c0, cond_dim, kernel_size)
        self.upsample1 = Upsample1d(c0)

        self.final_res = ConditionalResidualBlock1D(c0 + c0, c0, cond_dim, kernel_size)
        self.final_conv = nn.Sequential(
            Conv1dBlock(c0, c0, kernel_size=kernel_size),
            nn.Conv1d(c0, action_dim, kernel_size=1),
        )

    def forward(
        self,
        noisy_action: torch.Tensor,
        timestep: torch.Tensor,
        global_cond: torch.Tensor,
    ) -> torch.Tensor:
        """
        输入:
          noisy_action : (B, H, action_dim) 带噪动作块 x_t
          timestep     : (B,) 或标量，扩散时间步索引 t
          global_cond  : (B, global_cond_dim) 视觉+本体观测融合条件向量
        输出:
          eps_pred     : (B, H, action_dim) 预测的标准高斯噪声
        """
        B, H, _ = noisy_action.shape
        if H % 4 != 0:
            raise ValueError(f"动作块长度 H={H} 必须为 4 的整数倍！")

        if timestep.ndim == 0:
            timestep = timestep.expand(B)
        elif timestep.size(0) == 1 and B > 1:
            timestep = timestep.expand(B)

        t_emb = self.time_mlp(timestep)
        cond = torch.cat([t_emb, global_cond], dim=-1)

        # (B, H, D_a) -> (B, D_a, H)
        x = noisy_action.permute(0, 2, 1)

        x = self.down1_res1(x, cond)
        skip1 = self.down1_res2(x, cond)  # (B, c0, H)
        x = self.downsample1(skip1)       # (B, c0, H/2)

        x = self.down2_res1(x, cond)
        skip2 = self.down2_res2(x, cond)  # (B, c1, H/2)
        x = self.downsample2(skip2)       # (B, c1, H/4)

        x = self.down3_res1(x, cond)
        skip3 = self.down3_res2(x, cond)  # (B, c2, H/4)

        x = self.mid_block1(skip3, cond)
        x = self.mid_block2(x, cond)      # (B, c2, H/4)

        x = torch.cat([x, skip3], dim=1)  # (B, 2*c2, H/4)
        x = self.up2_res1(x, cond)
        x = self.up2_res2(x, cond)
        x = self.upsample2(x)             # (B, c1, H/2)

        x = torch.cat([x, skip2], dim=1)  # (B, 2*c1, H/2)
        x = self.up1_res1(x, cond)
        x = self.up1_res2(x, cond)
        x = self.upsample1(x)             # (B, c0, H)

        x = torch.cat([x, skip1], dim=1)  # (B, 2*c0, H)
        x = self.final_res(x, cond)
        out = self.final_conv(x)          # (B, D_a, H)
        return out.permute(0, 2, 1)


class DiffusionPolicy(nn.Module):
    """
    完整视觉+本体多模态 Diffusion Policy 封装：
      - `encode_observation`: 提取双视角视觉特征并与 `qpos` 拼接为 `global_cond`（在 DDIM 10 步去噪循环中仅需执行 1 次视觉编码，极致节省算力！）
      - `compute_loss`      : 随机采样时间步 t 与高斯噪声 eps，最小化 ||eps - eps_theta(x_t, t, cond)||^2
      - `sample_action_chunk`: 支持 DDIM 10 步快速确定性去噪生成归一化未来动作块 (B, H, 6)
    """

    def __init__(
        self,
        state_dim: int = 6,
        action_dim: int = 6,
        chunk_size: int = 16,
        vis_dim: int = 128,
        down_dims: tuple[int, int, int] = (64, 128, 256),
        num_train_timesteps: int = 100,
    ) -> None:
        super().__init__()
        self.state_dim = state_dim
        self.action_dim = action_dim
        self.chunk_size = chunk_size

        self.visual_encoder = DualViewCNNEncoder(d_model=vis_dim)
        # 分别池化 top_cam (前16个Token) 与 wrist_cam (后16个Token) 并拼接本体 qpos
        self.obs_proj = nn.Sequential(
            nn.Linear(vis_dim * 2 + state_dim, vis_dim),
            nn.LayerNorm(vis_dim),
            nn.Mish(),
        )
        self.unet = ConditionalUnet1D(
            action_dim=action_dim,
            global_cond_dim=vis_dim,
            diffusion_step_embed_dim=64,
            down_dims=down_dims,
        )
        self.scheduler = NoiseScheduler(
            num_train_timesteps=num_train_timesteps,
            schedule_type="cosine",
            clip_sample=True,
            clip_range=1.0,
        )

    def encode_observation(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
    ) -> torch.Tensor:
        """仅运行 1 次视觉骨干网络，输出供后续 K 步 DDIM 循环复用的条件向量 (B, vis_dim)。"""
        vis_tokens = self.visual_encoder(top_img, wrist_img)  # (B, 32, vis_dim)
        top_feat = vis_tokens[:, :16, :].mean(dim=1)
        wrist_feat = vis_tokens[:, 16:, :].mean(dim=1)
        raw_cond = torch.cat([top_feat, wrist_feat, qpos], dim=-1)
        return self.obs_proj(raw_cond)

    def compute_loss(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        gt_action_chunk: torch.Tensor,
    ) -> torch.Tensor:
        """训练期单次前向扩散噪声预测 MSE 损失。"""
        B = qpos.size(0)
        global_cond = self.encode_observation(qpos, top_img, wrist_img)
        timesteps = torch.randint(
            0, self.scheduler.num_train_timesteps, (B,), device=qpos.device, dtype=torch.long
        )
        noise = torch.randn_like(gt_action_chunk)
        noisy_chunk = self.scheduler.add_noise(gt_action_chunk, noise, timesteps)

        eps_pred = self.unet(noisy_chunk, timesteps, global_cond)
        return nn.functional.mse_loss(eps_pred, noise)

    @torch.no_grad()
    def sample_action_chunk(
        self,
        qpos: torch.Tensor,
        top_img: torch.Tensor,
        wrist_img: torch.Tensor,
        num_inference_steps: int = 10,
        use_ddim: bool = True,
    ) -> torch.Tensor:
        """
        闭环推理接口：视觉编码仅算 1 次，1D U-Net 循环迭代 10 次 (DDIM) 即可还原平滑动作块 (B, H, 6)。
        """
        B = qpos.size(0)
        global_cond = self.encode_observation(qpos, top_img, wrist_img)
        x_t = torch.randn(
            (B, self.chunk_size, self.action_dim), dtype=qpos.dtype, device=qpos.device
        )

        if use_ddim:
            steps = self.scheduler.get_ddim_timesteps(num_inference_steps=num_inference_steps)
            for idx, t_curr in enumerate(steps):
                t_prev = steps[idx + 1] if (idx + 1) < len(steps) else -1
                t_batch = torch.full((B,), t_curr, device=qpos.device, dtype=torch.long)
                eps_pred = self.unet(x_t, t_batch, global_cond)
                x_t = self.scheduler.step_ddim(eps_pred, t_curr, t_prev, x_t, eta=0.0)
        else:
            for t_curr in reversed(range(self.scheduler.num_train_timesteps)):
                t_batch = torch.full((B,), t_curr, device=qpos.device, dtype=torch.long)
                eps_pred = self.unet(x_t, t_batch, global_cond)
                x_t = self.scheduler.step_ddpm(eps_pred, t_curr, x_t)

        return torch.clamp(x_t, -1.0, 1.0)


def run_self_check(quick: bool = True) -> None:
    torch.manual_seed(42)
    B = 2 if quick else 4
    policy = DiffusionPolicy(
        state_dim=6,
        action_dim=6,
        chunk_size=16,
        vis_dim=64,
        down_dims=(32, 64, 128),
        num_train_timesteps=100,
    )
    qpos = torch.randn(B, 6)
    top = torch.rand(B, 3, 96, 96)
    wrist = torch.rand(B, 3, 96, 96)
    gt = torch.tanh(torch.randn(B, 16, 6))

    loss = policy.compute_loss(qpos, top, wrist, gt)
    loss.backward()

    policy.eval()
    sampled = policy.sample_action_chunk(qpos, top, wrist, num_inference_steps=10, use_ddim=True)
    assert sampled.shape == (B, 16, 6)
    n_params = sum(p.numel() for p in policy.parameters())
    print(
        f"[ConditionalUnet1D-SelfCheck] 通过！参数量={n_params / 1e6:.2f}M, "
        f"NoiseMSE={float(loss.item()):.4f}, DDIM-10采样输出形状={tuple(sampled.shape)}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="ConditionalUnet1D 扩散策略网络自检")
    parser.add_argument("--quick", action="store_true", help="快速冒烟自检")
    args = parser.parse_args()
    run_self_check(quick=args.quick)


if __name__ == "__main__":
    main()
