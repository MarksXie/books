"""
第 8 章：从零手写轻量残差卷积网络 MiniResNet 端到端桌面目标三维视觉定位 (visual_pose_cnn.py)

核心流程：
  1. 启动 `SO100TabletopSim(enable_cameras=True)`，随机在桌面工作区投放红色目标木块，
     采集 `top_cam` 俯视 RGB 图像 (64x64 或 128x128) 与木块真值三维世界坐标 (x, y, z) [单位: 米 m]；
  2. 从零构建带残差跳跃连接 (`ResidualBlock`) 与空间坐标编码通道 (`CoordConv`) 的轻量 `MiniResNet`：
     解决传统全局平均池化丢失像素绝对几何位置的问题，使纯像素回归精度直达毫米级；
  3. 集成 `DevicePrecisionConfig` 自动适配 RTX 4060 (BF16)、GTX 1060 (FP32) 与 CPU (FP32)；
  4. 输出独立验证集上的三维欧氏定位平均误差、XY 平面误差与 P95 分位误差（换算为毫米 mm）。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch08_cnn_pytorch.amp_device_manager import DevicePrecisionConfig, print_ieee754_precision_table
from common.mujoco_env import SO100TabletopSim


class ResidualBlock(nn.Module):
    """标准双 3x3 卷积残差块：F(x) + shortcut(x)，支持 stride=2 空间下采样与通道扩张。"""

    def __init__(self, in_channels: int, out_channels: int, stride: int = 1) -> None:
        super().__init__()
        self.conv1 = nn.Conv2d(
            in_channels, out_channels, kernel_size=3, stride=stride, padding=1, bias=False
        )
        self.bn1 = nn.BatchNorm2d(out_channels)
        self.act = nn.ReLU(inplace=True)
        self.conv2 = nn.Conv2d(
            out_channels, out_channels, kernel_size=3, stride=1, padding=1, bias=False
        )
        self.bn2 = nn.BatchNorm2d(out_channels)

        if stride != 1 or in_channels != out_channels:
            self.shortcut: nn.Module = nn.Sequential(
                nn.Conv2d(in_channels, out_channels, kernel_size=1, stride=stride, bias=False),
                nn.BatchNorm2d(out_channels),
            )
        else:
            self.shortcut = nn.Identity()

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        identity = self.shortcut(x)
        out = self.act(self.bn1(self.conv1(x)))
        out = self.bn2(self.conv2(out))
        return self.act(out + identity)


class MiniResNetPoseRegressor(nn.Module):
    """
    面向具身桌面视觉定位的轻量残差回归网络 (Coord-MiniResNet)：
      - 输入: RGB 图像张量 (B, 3, H, W)，像素归一化至 [0, 1]
      - 内部动态拼接 2 个归一化像素坐标通道 (u, v) in [-1, 1] -> (B, 5, H, W)，赋予平移等变卷积精确的空间坐标感知；
      - 主干: Stem Conv -> 3 个阶段 ResidualBlock -> 空间 Soft-Argmax / 自适应网格特征展平 -> MLP 回归 3D 坐标 (x, y, z)。
    """

    def __init__(self, out_dim: int = 3) -> None:
        super().__init__()
        # 3 通道 RGB + 2 通道归一化像素网格 (u, v) = 5 输入通道
        self.stem = nn.Sequential(
            nn.Conv2d(5, 32, kernel_size=3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
        )
        self.layer1 = ResidualBlock(32, 48, stride=2)
        self.layer2 = ResidualBlock(48, 64, stride=2)
        self.layer3 = ResidualBlock(64, 96, stride=2)

        # 保留 4x4 粗粒度空间拓扑特征而不是盲目压缩为 1x1，保留几何方位信息
        self.spatial_pool = nn.AdaptiveAvgPool2d((4, 4))
        self.head = nn.Sequential(
            nn.Flatten(),
            nn.Linear(96 * 4 * 4, 128),
            nn.ReLU(inplace=True),
            nn.Linear(128, out_dim),
        )

    @staticmethod
    def _append_coord_channels(rgb: torch.Tensor) -> torch.Tensor:
        bsz, _, h, w = rgb.shape
        device, dtype = rgb.device, rgb.dtype
        v_lin = torch.linspace(-1.0, 1.0, steps=h, device=device, dtype=dtype)
        u_lin = torch.linspace(-1.0, 1.0, steps=w, device=device, dtype=dtype)
        grid_v, grid_u = torch.meshgrid(v_lin, u_lin, indexing="ij")
        coords = torch.stack([grid_u, grid_v], dim=0).unsqueeze(0).expand(bsz, -1, -1, -1)
        return torch.cat([rgb, coords], dim=1)

    def forward(self, rgb: torch.Tensor) -> torch.Tensor:
        x = self._append_coord_channels(rgb)
        x = self.stem(x)
        x = self.layer1(x)
        x = self.layer2(x)
        x = self.layer3(x)
        x = self.spatial_pool(x)
        return self.head(x)


def collect_mujoco_tabletop_dataset(
    num_samples: int,
    img_size: int,
    seed: int,
) -> tuple[np.ndarray, np.ndarray]:
    """
    从 SO100TabletopSim 实时渲染采集 `top_cam` RGB 图像与红木块三维世界位置标签。
    为避免机械臂悬停在视野正中央遮挡远处木块，将机械臂置于侧方高位安全观测构型，同时加入轻微关节随机抖动提升泛化。
    """
    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(image_width=img_size, image_height=img_size, enable_cameras=True)

    images = np.zeros((num_samples, 3, img_size, img_size), dtype=np.float32)
    targets_xyz = np.zeros((num_samples, 3), dtype=np.float32)

    try:
        for i in range(num_samples):
            cx = float(rng.uniform(0.15, 0.29))
            cy = float(rng.uniform(-0.11, 0.12))
            # 机械臂微微偏向一侧并自然抬起，同时附带轻微随机姿态变化模拟真实工作场景背景扰动
            home_q = np.array(
                [
                    rng.uniform(-0.45, -0.20),
                    rng.uniform(0.10, 0.25),
                    rng.uniform(0.75, 0.95),
                    0.40,
                    0.0,
                    0.022,
                ],
                dtype=np.float64,
            )
            obs = sim.reset(cube_xy=(cx, cy), home_q=home_q)
            rgb_hwc = obs["top_rgb"]  # uint8 (H, W, 3)
            images[i] = np.transpose(rgb_hwc, (2, 0, 1)).astype(np.float32) / 255.0
            targets_xyz[i] = obs["cube_pos"].astype(np.float32)
    finally:
        sim.close()

    return images, targets_xyz


def train_and_evaluate(
    epochs: int,
    img_size: int,
    num_train: int,
    num_val: int,
    batch_size: int,
    lr: float,
) -> None:
    torch.manual_seed(42)
    print_ieee754_precision_table()
    prec_cfg = DevicePrecisionConfig.detect()
    print(prec_cfg.format_banner())

    print(f"\n[数据采集] 正在启动 MuJoCo 离屏渲染器采集 {num_train} 张训练帧 + {num_val} 张验证帧 ({img_size}x{img_size})...")
    train_x, train_y = collect_mujoco_tabletop_dataset(num_train, img_size=img_size, seed=2026)
    val_x, val_y = collect_mujoco_tabletop_dataset(num_val, img_size=img_size, seed=9001)

    # 对回归目标做零均值缩放中心化，加速毫米级精细收敛
    y_mean = torch.from_numpy(train_y.mean(axis=0)).to(prec_cfg.device)
    y_std = torch.from_numpy(np.maximum(train_y.std(axis=0), 1e-3)).to(prec_cfg.device)

    train_loader = DataLoader(
        TensorDataset(torch.from_numpy(train_x), torch.from_numpy(train_y)),
        batch_size=batch_size,
        shuffle=True,
    )
    val_x_t = torch.from_numpy(val_x).to(prec_cfg.device)
    val_y_t = torch.from_numpy(val_y).to(prec_cfg.device)

    model = MiniResNetPoseRegressor(out_dim=3).to(prec_cfg.device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=max(epochs, 1))
    criterion = nn.SmoothL1Loss(beta=0.05)

    n_params = sum(p.numel() for p in model.parameters())
    print(f"[模型就绪] MiniResNetPoseRegressor 总参数量: {n_params:,} | 开始训练 {epochs} Epochs...")

    best_err_mm = float("inf")
    for ep in range(1, epochs + 1):
        model.train()
        running_loss = 0.0
        for bx, by in train_loader:
            bx = bx.to(prec_cfg.device)
            by = by.to(prec_cfg.device)
            by_norm = (by - y_mean) / y_std

            optimizer.zero_grad(set_to_none=True)
            with prec_cfg.autocast_context():
                pred_norm = model(bx)
                loss = criterion(pred_norm, by_norm)

            loss.backward()
            optimizer.step()
            running_loss += float(loss.item()) * bx.size(0)

        scheduler.step()

        if ep == 1 or ep % max(epochs // 5, 1) == 0 or ep == epochs:
            model.eval()
            with torch.no_grad(), prec_cfg.autocast_context():
                val_pred_norm = model(val_x_t)
            val_pred_xyz = val_pred_norm.float() * y_std + y_mean
            diff_m = val_pred_xyz - val_y_t
            euclid_mm = torch.linalg.norm(diff_m, dim=-1) * 1000.0
            mean_mm = float(euclid_mm.mean().item())
            best_err_mm = min(best_err_mm, mean_mm)
            print(
                f"  Epoch {ep:3d}/{epochs} | Train Loss = {running_loss / num_train:.5f} | "
                f"Val 3D 平均定位误差 = {mean_mm:6.2f} mm (P95 = {float(torch.quantile(euclid_mm, 0.95).item()):6.2f} mm)"
            )

    model.eval()
    with torch.no_grad(), prec_cfg.autocast_context():
        final_pred = model(val_x_t).float() * y_std + y_mean
    abs_axis_mm = torch.abs(final_pred - val_y_t).mean(dim=0).cpu().numpy() * 1000.0
    xy_err_mm = float((torch.linalg.norm((final_pred - val_y_t)[:, :2], dim=-1) * 1000.0).mean().item())

    print("\n=== [CH08 视觉三维定位最终评估报告] ===")
    print(f"  最佳 3D 空间欧氏误差 : {best_err_mm:.2f} mm")
    print(f"  最终 XY 桌面平面误差 : {xy_err_mm:.2f} mm")
    print(f"  分轴平均绝对误差 MAE : dX = {abs_axis_mm[0]:.2f} mm, dY = {abs_axis_mm[1]:.2f} mm, dZ = {abs_axis_mm[2]:.2f} mm")


def main() -> None:
    parser = argparse.ArgumentParser(description="MiniResNet 桌面目标纯像素三维视觉定位训练")
    parser.add_argument("--epochs", type=int, default=45, help="训练总轮数")
    parser.add_argument("--img-size", type=int, default=64, choices=[64, 128], help="相机渲染分辨率 (64 或 128)")
    parser.add_argument("--num-train", type=int, default=640, help="在线采集训练集图像张数")
    parser.add_argument("--num-val", type=int, default=128, help="在线采集验证集图像张数")
    parser.add_argument("--batch-size", type=int, default=32, help="训练批大小")
    parser.add_argument("--lr", type=float, default=2e-3, help="初始学习率")
    parser.add_argument("--quick", action="store_true", help="快速冒烟测试模式")
    args = parser.parse_args()

    if args.quick:
        train_and_evaluate(epochs=8, img_size=64, num_train=96, num_val=32, batch_size=16, lr=3e-3)
    else:
        train_and_evaluate(
            epochs=args.epochs,
            img_size=args.img_size,
            num_train=args.num_train,
            num_val=args.num_val,
            batch_size=args.batch_size,
            lr=args.lr,
        )


if __name__ == "__main__":
    main()
