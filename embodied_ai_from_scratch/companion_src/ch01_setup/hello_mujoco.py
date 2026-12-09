#!/usr/bin/env python3
"""
第 1 章：首次驱动 SO-100 物理仿真与无头双视角离屏渲染抓拍示例 (`hello_mujoco.py`)。

用法示例：
  python ch01_setup/hello_mujoco.py --steps 200 --save-snapshot
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

# 确保无论从哪个工作目录运行，都能直接导入 companion_src/common
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def save_rgb_png(path: Path, rgb: np.ndarray) -> None:
    """
    将 (H, W, 3) uint8 RGB 图像保存为 PNG 文件。
    优先使用 Pillow；若在极简无头环境中未安装 Pillow，自动回退至零依赖标准库 PNG 编码器。
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    if arr.ndim != 3 or arr.shape[2] != 3:
        raise ValueError(f"Expected (H, W, 3) RGB uint8 array, got shape={arr.shape}")

    try:
        from PIL import Image

        Image.fromarray(arr, mode="RGB").save(path)
        return
    except ImportError:
        pass

    height, width, _ = arr.shape
    # PNG 每行扫描线前加 1 字节滤波器类型 0 (None)
    raw_rows = b"".join(b"\x00" + arr[row].tobytes() for row in range(height))
    compressed = zlib.compress(raw_rows, level=6)

    def _chunk(tag: bytes, payload: bytes) -> bytes:
        crc = zlib.crc32(tag + payload) & 0xFFFFFFFF
        return struct.pack(">I", len(payload)) + tag + payload + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    png_bytes = b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", compressed) + _chunk(b"IEND", b"")
    path.write_bytes(png_bytes)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="加载 SO100TabletopSim 执行正弦关节轨迹运动并可选抓拍双视角离屏画面。"
    )
    parser.add_argument(
        "--steps",
        type=int,
        default=200,
        help="控制步数 (每步包含 5 个 2ms 物理子步, 默认 200 步即 2.0 秒物理时长)",
    )
    parser.add_argument(
        "--save-snapshot",
        action="store_true",
        help="使用无头离屏渲染器将 top_cam 与 wrist_cam 画面保存为 PNG 图片",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parent / "snapshots",
        help="离屏渲染快照输出目录 (默认: ch01_setup/snapshots/)",
    )
    parser.add_argument("--width", type=int, default=640, help="离屏渲染图像宽度 (默认 640, 不超过 XML offwidth)")
    parser.add_argument("--height", type=int, default=480, help="离屏渲染图像高度 (默认 480, 不超过 XML offheight)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    from common.mujoco_env import SO100TabletopSim

    sim = SO100TabletopSim(
        image_width=args.width,
        image_height=args.height,
        enable_cameras=False,
    )

    try:
        q_base = np.array([0.0, 0.35, 0.90, 0.45, 0.0, 0.022], dtype=np.float64)
        amplitudes = np.array([0.35, 0.18, -0.22, 0.20, 0.40, 0.008], dtype=np.float64)
        freqs_hz = np.array([0.50, 0.75, 0.75, 1.00, 0.60, 1.20], dtype=np.float64)

        obs = sim.reset(home_q=q_base)
        tcp0 = obs["tcp_pos"]
        print("=" * 74)
        print("SO-100 MuJoCo 正弦轨迹物理闭环测试启动")
        print(f"总控制步数: {args.steps} | 初始 TCP 世界坐标: ({tcp0[0]:+.4f}, {tcp0[1]:+.4f}, {tcp0[2]:+.4f}) m")
        print("-" * 74)
        print(f"{'Step':>6s} | {'Time (s)':>8s} | {'TCP X (m)':>10s} | {'TCP Y (m)':>10s} | {'TCP Z (m)':>10s}")
        print("-" * 74)
        print(f"{0:6d} | {obs['time']:8.3f} | {tcp0[0]:+10.4f} | {tcp0[1]:+10.4f} | {tcp0[2]:+10.4f}")

        n_substeps = 5  # 5 * 0.002s = 0.01s (100Hz 控制更新)
        dt_ctrl = n_substeps * float(sim.model.opt.timestep)

        for step in range(1, args.steps + 1):
            t = step * dt_ctrl
            phase = 2.0 * math.pi * freqs_hz * t
            q_target = q_base + amplitudes * np.sin(phase)
            # 限制夹爪目标在 [0.002, 0.024] 安全行程内
            q_target[5] = float(np.clip(q_target[5], 0.002, 0.024))

            obs = sim.step_position_ctrl(q_target, n_substeps=n_substeps)
            if step % 50 == 0 or step == args.steps:
                tcp = obs["tcp_pos"]
                print(f"{step:6d} | {obs['time']:8.3f} | {tcp[0]:+10.4f} | {tcp[1]:+10.4f} | {tcp[2]:+10.4f}")

        print("-" * 74)

        if args.save_snapshot:
            top_rgb = sim.render_camera("top_cam")
            wrist_rgb = sim.render_camera("wrist_cam")

            top_path = args.out_dir / "top_cam.png"
            wrist_path = args.out_dir / "wrist_cam.png"
            save_rgb_png(top_path, top_rgb)
            save_rgb_png(wrist_path, wrist_rgb)

            print(f"[离屏抓拍完成] top_cam   ({top_rgb.shape[1]}x{top_rgb.shape[0]}) -> {top_path}")
            print(f"[离屏抓拍完成] wrist_cam ({wrist_rgb.shape[1]}x{wrist_rgb.shape[0]}) -> {wrist_path}")
    finally:
        sim.close()


if __name__ == "__main__":
    main()
