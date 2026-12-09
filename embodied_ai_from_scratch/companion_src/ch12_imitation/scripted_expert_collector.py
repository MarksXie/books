#!/usr/bin/env python3
"""
第 12 章：无物理机械臂阶段的核心数据源生成器 —— 6 阶段确定性脚本专家采数器
================================================================================
核心设计思想：
  在购入主从遥操作硬件之前，利用第 3 章阻尼最小二乘数值逆运动学 (DLS-IK) 与 MuJoCo 真值状态，
  构建一个 6 阶段有限状态机 (FSM) 抓取专家：
    阶段 1 (PRE_GRASP)   : 移动到红木块正上方 8cm 预抓取点，并完全张开平行夹爪 (0.025 m)
    阶段 2 (DESCEND)     : 垂直下降对准红木块几何中心，保持夹爪张开
    阶段 3 (GRASP_CLOSE) : 原地闭合夹爪 (0.000 m)，依靠橡胶指垫摩擦力稳固夹紧木块
    阶段 4 (LIFT)        : 垂直抬升至桌面以上 13cm 安全高度，脱离桌面碰撞区
    阶段 5 (MOVE_TO_TRAY): 平移至蓝色收纳托盘中心正上方 9cm 处
    阶段 6 (RELEASE)     : 张开夹爪释放红木块并保持短暂稳定，使木块落入托盘

数据质检闭环：
  每个回合结束后调用 `sim.is_cube_in_tray()` 严格验收，仅将成功的轨迹写入标准 HDF5 文件，
  字段布局与 HuggingFace LeRobot / Stanford ALOHA 生态无缝对齐。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import h5py
import numpy as np

# 确保可直接从任何工作目录 import common
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common.kinematics import damped_least_squares_ik
from common.mujoco_env import SO100TabletopSim
from common.se3 import rot_y, rot_z

DEFAULT_DATASET_PATH = (
    Path(__file__).resolve().parent / "data" / "so100_pick_place.hdf5"
)
DEFAULT_INSTRUCTION = "pick red cube and place into blue tray"


@dataclass(frozen=True)
class WaypointStage:
    """单个状态机阶段的笛卡尔目标与运动插值参数。"""

    name: str
    target_xyz: np.ndarray
    gripper_opening: float
    num_steps: int


def compute_grasp_rotation(target_xy: np.ndarray) -> np.ndarray:
    """
    根据目标点的水平坐标 (x, y) 计算适配 SO-100 5-DoF 运动学流形的抓取目标旋转矩阵：
      1. 偏航角 yaw = atan2(y, x)，使第 1 关节 (shoulder_pan) 精确对准目标所在径向平面；
      2. 俯仰角 pitch 根据水平半径自适应微调：近处接近竖直向下 (pi)，远处略微前倾以扩展可达臂展。
    """
    tx, ty = float(target_xy[0]), float(target_xy[1])
    yaw = math.atan2(ty, tx)
    radius_xy = math.hypot(tx, ty)
    if radius_xy <= 0.21:
        pitch = 3.02
    else:
        # 距离越远略微减小俯仰角，利用腕部+指尖长度弥补大臂+小臂 0.24m 的水平极值
        excess = min(radius_xy - 0.21, 0.08)
        pitch = 3.02 - 4.2 * excess
    return rot_z(yaw) @ rot_y(pitch)


def solve_waypoint_ik(
    target_xyz: np.ndarray,
    q_seed: np.ndarray,
) -> np.ndarray:
    """求解末端三维位置 + 自适应抓取姿态的 5 轴关节角，若带姿态未严格收敛则回退到高权重位置 IK。"""
    r_des = compute_grasp_rotation(target_xyz[:2])
    q_sol, converged, info = damped_least_squares_ik(
        target_pos=target_xyz,
        target_rot=r_des,
        q_init=q_seed[:5],
        damping=0.025,
        pos_weight=1.0,
        rot_weight=0.22,
        tol_pos=8e-4,
        tol_rot=0.12,
        max_iters=140,
    )
    if not converged and float(info["pos_err"]) > 3e-3:
        q_sol, _, _ = damped_least_squares_ik(
            target_pos=target_xyz,
            target_rot=None,
            q_init=q_sol,
            damping=0.02,
            tol_pos=5e-4,
            max_iters=120,
        )
    return q_sol


def cosine_interpolate(q_start: np.ndarray, q_end: np.ndarray, num_steps: int) -> np.ndarray:
    """生成零初末速度冲击的余弦平滑插值关节序列 (num_steps, D)。"""
    alphas = 0.5 * (1.0 - np.cos(np.linspace(0.0, math.pi, num_steps, dtype=np.float64)))
    return q_start[None, :] + alphas[:, None] * (q_end - q_start)[None, :]


def build_six_stage_plan(cube_pos: np.ndarray, tray_pos: np.ndarray) -> list[WaypointStage]:
    """构建 6 阶段确定性抓取与入盘状态机路点列表。"""
    pre_grasp_xyz = np.array([cube_pos[0], cube_pos[1], cube_pos[2] + 0.080], dtype=np.float64)
    grasp_xyz = np.array([cube_pos[0], cube_pos[1], max(cube_pos[2] - 0.001, 0.014)], dtype=np.float64)
    lift_xyz = np.array([cube_pos[0], cube_pos[1], 0.135], dtype=np.float64)
    tray_above_xyz = np.array([tray_pos[0], tray_pos[1], tray_pos[2] + 0.085], dtype=np.float64)

    return [
        WaypointStage("1_pre_grasp", pre_grasp_xyz, gripper_opening=0.025, num_steps=22),
        WaypointStage("2_descend_to_cube", grasp_xyz, gripper_opening=0.025, num_steps=16),
        WaypointStage("3_close_gripper", grasp_xyz, gripper_opening=0.000, num_steps=14),
        WaypointStage("4_vertical_lift", lift_xyz, gripper_opening=0.000, num_steps=18),
        WaypointStage("5_move_above_tray", tray_above_xyz, gripper_opening=0.000, num_steps=26),
        WaypointStage("6_release_into_tray", tray_above_xyz, gripper_opening=0.025, num_steps=16),
    ]


def rollout_scripted_expert_episode(
    sim: SO100TabletopSim,
    rng: np.random.Generator,
    noise_std: float = 0.002,
) -> tuple[bool, dict[str, np.ndarray]]:
    """
    在仿真环境中执行一次完整的 6 阶段专家轨迹采集。
    注入极微小关节动作探索噪声 `noise_std` 以拓宽状态分布支撑集，增强下游 BC/ACT 抗扰性。
    """
    obs = sim.reset(rng=rng)
    cube_pos = obs["cube_pos"].copy()
    tray_pos = obs["tray_pos"].copy()

    stages = build_six_stage_plan(cube_pos, tray_pos)
    q_curr6 = obs["qpos"].copy()

    qpos_list: list[np.ndarray] = []
    qvel_list: list[np.ndarray] = []
    top_img_list: list[np.ndarray] = []
    wrist_img_list: list[np.ndarray] = []
    action_list: list[np.ndarray] = []

    for stage in stages:
        q_arm_target = solve_waypoint_ik(stage.target_xyz, q_curr6)
        q_target6 = np.concatenate([q_arm_target, [stage.gripper_opening]])
        interp_cmds = cosine_interpolate(q_curr6, q_target6, stage.num_steps)

        for step_idx in range(stage.num_steps):
            # 记录当前时刻多模态观测 o_t
            qpos_list.append(obs["qpos"].astype(np.float32))
            qvel_list.append(obs["qvel"].astype(np.float32))
            top_img_list.append(obs["top_rgb"].astype(np.uint8))
            wrist_img_list.append(obs["wrist_rgb"].astype(np.uint8))

            cmd = interp_cmds[step_idx].copy()
            if noise_std > 0.0 and stage.name not in ("3_close_gripper", "6_release_into_tray"):
                cmd[:5] += rng.normal(0.0, noise_std, size=5)

            action_list.append(cmd.astype(np.float32))
            obs = sim.step_position_ctrl(cmd, n_substeps=10)

        q_curr6 = q_target6.copy()

    success = sim.is_cube_in_tray()
    episode_dict = {
        "qpos": np.stack(qpos_list, axis=0),
        "qvel": np.stack(qvel_list, axis=0),
        "top_cam": np.stack(top_img_list, axis=0),
        "wrist_cam": np.stack(wrist_img_list, axis=0),
        "action": np.stack(action_list, axis=0),
    }
    return success, episode_dict


def write_episode_to_hdf5(
    h5_file: h5py.File,
    ep_idx: int,
    episode_data: dict[str, np.ndarray],
    instruction: str = DEFAULT_INSTRUCTION,
) -> None:
    """将单条轨迹按 LeRobot / ALOHA 对齐的层次结构写入 HDF5 文件。"""
    grp = h5_file.create_group(f"episode_{ep_idx:04d}")
    obs_grp = grp.create_group("observations")
    img_grp = obs_grp.create_group("images")

    obs_grp.create_dataset("qpos", data=episode_data["qpos"], dtype="float32")
    obs_grp.create_dataset("qvel", data=episode_data["qvel"], dtype="float32")
    img_grp.create_dataset(
        "top_cam",
        data=episode_data["top_cam"],
        dtype="uint8",
        compression="gzip",
        compression_opts=2,
    )
    img_grp.create_dataset(
        "wrist_cam",
        data=episode_data["wrist_cam"],
        dtype="uint8",
        compression="gzip",
        compression_opts=2,
    )
    grp.create_dataset("action", data=episode_data["action"], dtype="float32")

    dt_str = h5py.string_dtype(encoding="utf-8")
    ds_lang = grp.create_dataset("language_instruction", shape=(), dtype=dt_str)
    ds_lang[()] = instruction


def collect_expert_dataset(
    output_path: str | Path = DEFAULT_DATASET_PATH,
    target_episodes: int = 50,
    image_size: int = 96,
    seed: int = 42,
    instruction: str = DEFAULT_INSTRUCTION,
    verbose: bool = True,
) -> Path:
    """
    批量采集指定数量的成功抓取轨迹并落盘为 HDF5 数据集。
    可供命令行直接运行，也可被第 12/13/14 章训练脚本按需自动调用。
    """
    out_path = Path(output_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(
        enable_cameras=True,
        image_width=image_size,
        image_height=image_size,
    )

    saved_count = 0
    attempt_count = 0
    max_attempts = max(target_episodes * 4, 15)
    t_start = time.perf_counter()

    try:
        with h5py.File(out_path, "w") as h5f:
            h5f.attrs["robot_name"] = "SO-100-6DoF"
            h5f.attrs["control_hz"] = 50
            h5f.attrs["image_height"] = image_size
            h5f.attrs["image_width"] = image_size
            h5f.attrs["language_instruction"] = instruction

            while saved_count < target_episodes and attempt_count < max_attempts:
                attempt_count += 1
                success, ep_data = rollout_scripted_expert_episode(sim, rng=rng)
                if success:
                    write_episode_to_hdf5(h5f, saved_count, ep_data, instruction=instruction)
                    saved_count += 1
                    if verbose:
                        T_len = ep_data["action"].shape[0]
                        print(
                            f"[ExpertCollector] 成功录取 {saved_count:03d}/{target_episodes:03d} "
                            f"(尝试 #{attempt_count:03d}, 步数 T={T_len})"
                        )
                elif verbose:
                    print(f"[ExpertCollector] 回合尝试 #{attempt_count:03d} 未入盘，已自动丢弃。")

            h5f.attrs["num_episodes"] = saved_count
    finally:
        sim.close()

    elapsed = time.perf_counter() - t_start
    if saved_count == 0:
        raise RuntimeError("专家状态机未能采集到任何成功轨迹，请检查运动学限位或仿真步长配置！")

    if verbose:
        accept_rate = 100.0 * saved_count / max(attempt_count, 1)
        size_mb = out_path.stat().st_size / (1024.0 * 1024.0)
        print(
            f"[ExpertCollector] 采集完成！共保存 {saved_count} 条轨迹至 {out_path} "
            f"(一次通过率 {accept_rate:.1f}%, 文件大小 {size_mb:.2f} MB, 耗时 {elapsed:.2f} s)"
        )
    return out_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 6阶段脚本专家轨迹 HDF5 数据集生成器")
    parser.add_argument(
        "--episodes",
        type=int,
        default=50,
        help="期望采集的成功回合总数 (默认: 50)",
    )
    parser.add_argument(
        "--output",
        type=str,
        default=str(DEFAULT_DATASET_PATH),
        help="输出 HDF5 数据集路径",
    )
    parser.add_argument("--image-size", type=int, default=96, help="双视角正方形渲染分辨率 (默认: 96)")
    parser.add_argument("--seed", type=int, default=2026, help="随机数种子")
    parser.add_argument(
        "--instruction",
        type=str,
        default=DEFAULT_INSTRUCTION,
        help="写入每条轨迹的语言指令标签",
    )
    parser.add_argument(
        "--quick",
        action="store_true",
        help="快速冒烟测试模式：仅采集 3 条成功轨迹即退出",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    num_eps = 3 if args.quick else args.episodes
    collect_expert_dataset(
        output_path=args.output,
        target_episodes=num_eps,
        image_size=args.image_size,
        seed=args.seed,
        instruction=args.instruction,
        verbose=True,
    )


if __name__ == "__main__":
    main()
