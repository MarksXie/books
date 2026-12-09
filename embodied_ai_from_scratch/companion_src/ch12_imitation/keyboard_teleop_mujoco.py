#!/usr/bin/env python3
"""
第 12 章：MuJoCo 笛卡尔末端增量 IK 键盘遥操作录制器
================================================================================
功能特性：
  1. 支持终端交互式按键控制或脚本字符串序列 (`--script`) 驱动机械臂末端笛卡尔位移：
       - W / S : 末端沿世界 +X / -X 前进或后退 (默认步长 1.2 cm)
       - A / D : 末端沿世界 +Y / -Y 左移或右移
       - Q / E : 末端沿世界 +Z / -Z 上升或下降
       - 空格键 / G : 切换平行夹爪张开 (0.025 m) 与闭合 (0.000 m)
       - R     : 丢弃当前轨迹并重置桌面环境
       - C     : 将当前轨迹保存写入 HDF5 数据集
       - X     : 结束录制并安全落盘退出
  2. 内部通过 `damped_least_squares_ik` 实时将三维末端增量映射为平滑 5 轴关节角，
     录制生成的 HDF5 数据集与 `scripted_expert_collector.py` 100% 同构，可直接混合训练！
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import h5py
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.scripted_expert_collector import (
    DEFAULT_INSTRUCTION,
    solve_waypoint_ik,
    write_episode_to_hdf5,
)
from common.mujoco_env import SO100TabletopSim

DEFAULT_TELEOP_OUTPUT = (
    Path(__file__).resolve().parent / "data" / "so100_teleop_demos.hdf5"
)

# 桌面安全笛卡尔工作空间包围盒 (单位: 米)
WORKSPACE_MIN = np.array([0.11, -0.22, 0.013], dtype=np.float64)
WORKSPACE_MAX = np.array([0.31, 0.22, 0.340], dtype=np.float64)


def read_single_keypress() -> str:
    """
    跨平台单字符读取：
      - Windows 控制台优先使用标准库 `msvcrt.getwch()` 实现免回车即时响应；
      - POSIX (Linux/macOS) TTY 终端使用 `termios` + `tty.setraw`；
      - 非交互管道环境自动退化为 `sys.stdin.read(1)`。
    """
    if not sys.stdin.isatty():
        ch = sys.stdin.read(1)
        return ch if ch else "x"

    if os.name == "nt":
        import msvcrt

        return msvcrt.getwch()

    import termios
    import tty

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ch = sys.stdin.read(1)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
    return ch


class CartesianKeyboardTeleop:
    """笛卡尔空间增量逆运动学遥操作状态控制器。"""

    def __init__(
        self,
        sim: SO100TabletopSim,
        step_xy: float = 0.012,
        step_z: float = 0.012,
        interp_steps_per_key: int = 3,
    ) -> None:
        self.sim = sim
        self.step_xy = step_xy
        self.step_z = step_z
        self.interp_steps_per_key = interp_steps_per_key

        self.target_xyz = np.array([0.20, 0.00, 0.16], dtype=np.float64)
        self.gripper_open = True
        self.obs: dict[str, np.ndarray] = {}
        self.buffer: dict[str, list[np.ndarray]] = {}
        self.reset_episode()

    def reset_episode(self, seed: int | None = None) -> None:
        rng = np.random.default_rng(seed) if seed is not None else None
        self.obs = self.sim.reset(rng=rng)
        tcp_pos, _ = self.sim.get_tcp_pose()
        self.target_xyz = np.clip(tcp_pos.copy(), WORKSPACE_MIN, WORKSPACE_MAX)
        self.gripper_open = True
        self.buffer = {
            "qpos": [],
            "qvel": [],
            "top_cam": [],
            "wrist_cam": [],
            "action": [],
        }

    def apply_key_command(self, key: str) -> str:
        """
        解析单个按键并推进物理仿真，返回控制状态码：
          'step' -> 已执行一步运动并记录样本
          'reset' -> 已重置当前回合
          'commit' -> 请求保存当前回合
          'exit' -> 请求退出程序
          'noop' -> 未绑定按键
        """
        k = key.lower()
        delta = np.zeros(3, dtype=np.float64)
        toggled_gripper = False

        if k == "w":
            delta[0] = self.step_xy
        elif k == "s":
            delta[0] = -self.step_xy
        elif k == "a":
            delta[1] = self.step_xy
        elif k == "d":
            delta[1] = -self.step_xy
        elif k == "q":
            delta[2] = self.step_z
        elif k == "e":
            delta[2] = -self.step_z
        elif k in (" ", "g"):
            self.gripper_open = not self.gripper_open
            toggled_gripper = True
        elif k == "r":
            self.reset_episode()
            return "reset"
        elif k == "c":
            return "commit"
        elif k in ("x", "\x03", "\x1b"):
            return "exit"
        else:
            return "noop"

        self.target_xyz = np.clip(self.target_xyz + delta, WORKSPACE_MIN, WORKSPACE_MAX)
        q_curr = self.obs["qpos"].copy()
        q_arm = solve_waypoint_ik(self.target_xyz, q_curr)
        grip_val = 0.025 if self.gripper_open else 0.000
        q_goal = np.concatenate([q_arm, [grip_val]])

        n_interp = 6 if toggled_gripper else self.interp_steps_per_key
        for idx in range(1, n_interp + 1):
            alpha = idx / float(n_interp)
            cmd = (1.0 - alpha) * q_curr + alpha * q_goal

            self.buffer["qpos"].append(self.obs["qpos"].astype(np.float32))
            self.buffer["qvel"].append(self.obs["qvel"].astype(np.float32))
            self.buffer["top_cam"].append(self.obs["top_rgb"].astype(np.uint8))
            self.buffer["wrist_cam"].append(self.obs["wrist_rgb"].astype(np.uint8))
            self.buffer["action"].append(cmd.astype(np.float32))

            self.obs = self.sim.step_position_ctrl(cmd, n_substeps=10)

        return "step"

    def export_episode_arrays(self) -> dict[str, np.ndarray]:
        return {
            "qpos": np.stack(self.buffer["qpos"], axis=0),
            "qvel": np.stack(self.buffer["qvel"], axis=0),
            "top_cam": np.stack(self.buffer["top_cam"], axis=0),
            "wrist_cam": np.stack(self.buffer["wrist_cam"], axis=0),
            "action": np.stack(self.buffer["action"], axis=0),
        }


def run_teleop_session(
    output_path: str | Path = DEFAULT_TELEOP_OUTPUT,
    image_size: int = 96,
    scripted_keys: str | None = None,
    instruction: str = DEFAULT_INSTRUCTION,
) -> Path:
    """运行交互式或按键脚本驱动的遥操作录制会话。"""
    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    sim = SO100TabletopSim(
        enable_cameras=True,
        image_width=image_size,
        image_height=image_size,
    )
    teleop = CartesianKeyboardTeleop(sim=sim)
    saved_episodes = 0

    if scripted_keys is None:
        print("=" * 72)
        print(" SO-100 笛卡尔末端增量 IK 键盘遥操作录制器")
        print(" 控制键: [W/S] ±X  [A/D] ±Y  [Q/E] ±Z  [Space/G] 夹爪开合")
        print(" 会话键: [R] 重置当前回合  [C] 保存本回合轨迹  [X] 结束退出")
        print("=" * 72)

    key_iterator = iter(scripted_keys) if scripted_keys is not None else None

    try:
        with h5py.File(out_path, "w") as h5f:
            h5f.attrs["robot_name"] = "SO-100-6DoF"
            h5f.attrs["control_hz"] = 50
            h5f.attrs["image_height"] = image_size
            h5f.attrs["image_width"] = image_size
            h5f.attrs["source"] = "cartesian_keyboard_teleop"

            while True:
                if key_iterator is not None:
                    try:
                        ch = next(key_iterator)
                    except StopIteration:
                        break
                else:
                    ch = read_single_keypress()

                status = teleop.apply_key_command(ch)
                if status == "step" and scripted_keys is None:
                    tcp = teleop.obs["tcp_pos"]
                    cube = teleop.obs["cube_pos"]
                    grip_tag = "OPEN" if teleop.gripper_open else "CLOSED"
                    print(
                        f"\rTCP=({tcp[0]:.3f}, {tcp[1]:.3f}, {tcp[2]:.3f}) "
                        f"| Cube=({cube[0]:.3f}, {cube[1]:.3f}, {cube[2]:.3f}) "
                        f"| Grip={grip_tag} | Frames={len(teleop.buffer['action']):03d}   ",
                        end="",
                        flush=True,
                    )
                elif status == "reset":
                    if scripted_keys is None:
                        print("\n[Teleop] 当前回合已重置。")
                elif status == "commit":
                    if len(teleop.buffer["action"]) > 0:
                        ep_data = teleop.export_episode_arrays()
                        write_episode_to_hdf5(
                            h5f, saved_episodes, ep_data, instruction=instruction
                        )
                        saved_episodes += 1
                        print(
                            f"\n[Teleop] 已保存 episode_{saved_episodes - 1:04d} "
                            f"(共 {ep_data['action'].shape[0]} 帧, 入盘状态={sim.is_cube_in_tray()})"
                        )
                        teleop.reset_episode()
                elif status == "exit":
                    print("\n[Teleop] 收到退出指令，正在关闭 HDF5 文件...")
                    break

            h5f.attrs["num_episodes"] = saved_episodes
    finally:
        sim.close()

    print(f"[Teleop] 遥操作会话结束，累计保存 {saved_episodes} 条轨迹至 {out_path}")
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 MuJoCo 键盘笛卡尔 IK 遥操作采数器")
    parser.add_argument(
        "--output",
        type=str,
        default=str(DEFAULT_TELEOP_OUTPUT),
        help="输出 HDF5 数据集文件路径",
    )
    parser.add_argument("--image-size", type=int, default=96, help="相机渲染分辨率 (默认: 96)")
    parser.add_argument(
        "--script",
        type=str,
        default=None,
        help="非交互模式预设按键序列，例如 'wwaaee gqqddss gc'",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="快速冒烟测试：自动注入一段完整遥操作按键序列并落盘校验",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    script_seq = args.script
    if args.quick and script_seq is None:
        # 前探 -> 左移 -> 下降 -> 闭爪 -> 抬升 -> 右移 -> 开爪 -> 提交保存 -> 退出
        script_seq = "wwaaeeee gqqqqdddd gcx"
    run_teleop_session(
        output_path=args.output,
        image_size=args.image_size,
        scripted_keys=script_seq,
    )


if __name__ == "__main__":
    main()
