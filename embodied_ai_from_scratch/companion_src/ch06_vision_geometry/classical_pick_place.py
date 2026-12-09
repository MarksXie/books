#!/usr/bin/env python3
"""
第 6 章第一部分终极大综合基线 (Classical Robotics Full-Stack Baseline)：
不依赖一行神经网络，纯靠第一部分推导的几何与控制白盒公式，在存在中央障碍挡板的桌面上完成：
  1. 针孔相机单目反投影三维视觉定位红木块 ->
  2. 阻尼最小二乘 (DLS-IK) 解算抓取与托盘放置构型 ->
  3. RRT-Connect 在关节空间规划翻越障碍挡板的无碰撞路径 ->
  4. 五次多项式轨迹平滑化 + 500Hz 闭环伺服将红木块稳稳抓起越过挡板放入蓝色收纳托盘！
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from ch05_control.trajectory_planner import quintic_polynomial_trajectory
from ch06_vision_geometry.pinhole_backproject import locate_cube_from_top_cam
from ch06_vision_geometry.rrt_connect_6d import CSpaceCollisionChecker, plan_rrt_connect
from common.kinematics import damped_least_squares_ik
from common.mujoco_env import SO100TabletopSim
from common.se3 import rot_y


def execute_arm_segment(
    sim: SO100TabletopSim,
    q_from: np.ndarray,
    q_to: np.ndarray,
    gripper_val: float,
    duration: float = 0.6,
) -> None:
    """用五次多项式平滑执行一段 5 轴关节运动，保持指定夹爪开度。"""
    _, pos_traj, _, _ = quintic_polynomial_trajectory(q_from, q_to, duration=duration, dt=0.02)
    for q_step in pos_traj:
        sim.step_position_ctrl(np.append(q_step, gripper_val), n_substeps=10)


def run_classical_pick_and_place() -> bool:
    sim = SO100TabletopSim(image_width=256, image_height=256, enable_cameras=True)
    sim.reset(cube_xy=(0.22, 0.06))

    # 升起中央障碍挡板，横亘在红木块 (y=+0.06) 与蓝托盘 (y=-0.16) 之间！
    wall_mocap_id = int(sim.model.body("obstacle_wall").mocapid[0])
    sim.data.mocap_pos[wall_mocap_id] = [0.21, -0.05, 0.055]
    mujoco.mj_forward(sim.model, sim.data)

    # 步骤 1: 传统相机几何反投影定位红木块
    est_cube_xyz, (px_u, px_v) = locate_cube_from_top_cam(sim)
    tray_xyz = sim.get_tray_pos()

    # 期望夹爪垂直朝下俯抓姿态: 绕 +Y 旋转 pi (使 +Z_tcp 竖直朝下指向桌面 -Z_world)
    R_down = rot_y(np.pi)
    q_home = sim.get_joint_pos6()[:5]

    # 步骤 2: DLS-IK 求解四个关键路点构型
    pre_grasp_xyz = np.array([est_cube_xyz[0], est_cube_xyz[1], 0.095])
    grasp_xyz = np.array([est_cube_xyz[0], est_cube_xyz[1], 0.018])
    place_above_xyz = np.array([tray_xyz[0], tray_xyz[1], 0.115])

    q_pre, ok1, _ = damped_least_squares_ik(pre_grasp_xyz, target_rot=R_down, q_init=q_home, rot_weight=0.25)
    q_grasp, ok2, _ = damped_least_squares_ik(grasp_xyz, target_rot=R_down, q_init=q_pre, rot_weight=0.25)
    q_place, ok3, _ = damped_least_squares_ik(place_above_xyz, target_rot=R_down, q_init=q_home, rot_weight=0.25)
    assert ok1 and ok2 and ok3, "关键抓取/放置路点 IK 求解未收敛"

    # 步骤 3: RRT-Connect 规划从预抓取高度翻越中央障碍挡板到达蓝托盘上方的无碰撞路径
    checker = CSpaceCollisionChecker(sim, ignore_cube=True)
    rrt_waypoints = plan_rrt_connect(checker, q_pre, q_place, seed=12)
    assert rrt_waypoints is not None, "RRT-Connect 未能找到避障路径"

    # 步骤 4: 物理闭环依序执行抓取与避障搬运
    OPEN_GRIP, CLOSE_GRIP = 0.024, 0.001
    execute_arm_segment(sim, q_home, q_pre, OPEN_GRIP, duration=0.6)
    execute_arm_segment(sim, q_pre, q_grasp, OPEN_GRIP, duration=0.5)

    # 闭合夹爪稳固夹住红木块
    for _ in range(25):
        sim.step_position_ctrl(np.append(q_grasp, CLOSE_GRIP), n_substeps=10)

    # 垂直抬升至预抓取安全点
    execute_arm_segment(sim, q_grasp, q_pre, CLOSE_GRIP, duration=0.5)

    # 沿 RRT-Connect 避障航点翻越障碍墙前往蓝托盘上方
    for idx in range(len(rrt_waypoints) - 1):
        execute_arm_segment(sim, rrt_waypoints[idx], rrt_waypoints[idx + 1], CLOSE_GRIP, duration=0.55)

    # 松开夹爪让木块落入托盘并静置稳定
    for _ in range(30):
        sim.step_position_ctrl(np.append(q_place, OPEN_GRIP), n_substeps=10)

    success = sim.is_cube_in_tray()
    final_cube = sim.get_cube_pos()
    sim.close()

    print("==================================================================")
    print("  [第 6 章] 传统机器人全栈闭环基线 (视觉反投影 + IK + RRT避障抓取)")
    print("==================================================================")
    print(f"  视觉检测像素 (u, v)        : ({px_u:.1f}, {px_v:.1f}) -> 估计三维点 {np.round(est_cube_xyz, 4)}")
    print(f"  RRT-Connect 翻越挡板航点数 : {len(rrt_waypoints)}")
    print(f"  红木块最终落点坐标 (m)     : {np.round(final_cube, 4)} (托盘中心: {np.round(tray_xyz, 4)})")
    print(f"  抓取入盘任务判定           : {'SUCCESS (成功入盘!)' if success else 'FAILED'}")
    assert success, "传统抓取避障基线未能将木块放入托盘！"
    return success


if __name__ == "__main__":
    run_classical_pick_and_place()
