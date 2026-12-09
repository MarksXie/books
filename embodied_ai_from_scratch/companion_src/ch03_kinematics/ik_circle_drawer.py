#!/usr/bin/env python3
"""
第 3 章实操验证 2：使用阻尼最小二乘数值逆运动学 (DLS-IK) 驱动 SO-100 末端在三维空间精准画圆！
"""

from __future__ import annotations

import argparse
import math
import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import damped_least_squares_ik
from common.mujoco_env import SO100TabletopSim


def run_circle_drawing(num_waypoints: int = 60, radius: float = 0.05) -> None:
    sim = SO100TabletopSim(enable_cameras=False)
    obs = sim.reset()
    q_curr = obs["qpos"][:5].copy()

    # 圆心设在机械臂正前方舒适工作区: x = 0.21 m, y = 0.0 m, z = 0.16 m (YZ 竖直平面圆)
    center = np.array([0.21, 0.00, 0.16], dtype=np.float64)

    ik_errors = []
    phys_tracking_errors = []

    # 先平滑过渡到圆周起点
    first_target = center + np.array([0.0, radius, 0.0])
    q_start, ok, _ = damped_least_squares_ik(first_target, q_init=q_curr)
    assert ok, "圆周起点 IK 求解失败"
    for alpha in np.linspace(0.0, 1.0, 25):
        q_interp = (1.0 - alpha) * q_curr + alpha * q_start
        sim.step_position_ctrl(np.append(q_interp, 0.015), n_substeps=10)
    q_curr = q_start.copy()

    for k in range(num_waypoints + 1):
        angle = 2.0 * math.pi * (k / num_waypoints)
        target_xyz = center + np.array([0.0, radius * math.cos(angle), radius * math.sin(angle)])

        # 更新场景中的绿色可视化目标小球位置
        sim.data.mocap_pos[0] = target_xyz

        # 以当前关节角作为热启动初值 (Warm-Start) 求解下一路点 IK
        q_sol, converged, info = damped_least_squares_ik(
            target_xyz, q_init=q_curr, damping=0.025, tol_pos=1e-5
        )
        ik_errors.append(float(info["pos_err"]))
        q_curr = q_sol

        sim.step_position_ctrl(np.append(q_sol, 0.015), n_substeps=15)
        actual_tcp, _ = sim.get_tcp_pose()
        phys_tracking_errors.append(float(np.linalg.norm(actual_tcp - target_xyz)))

    sim.close()

    print("==================================================================")
    print("  [第 3 章] DLS 数值逆运动学驱动 SO-100 三维空间画圆闭环报告")
    print("==================================================================")
    print(f"  圆心坐标 (m)             : ({center[0]:.3f}, {center[1]:.3f}, {center[2]:.3f}), 半径 = {radius:.3f} m")
    print(f"  圆周离散路点数           : {num_waypoints}")
    print(f"  纯几何 IK 最大残差 (mm)  : {max(ik_errors) * 1000.0:.4f} mm")
    print(f"  物理伺服跟踪平均误差 (mm): {np.mean(phys_tracking_errors) * 1000.0:.2f} mm")
    assert max(ik_errors) < 1e-3, "纯几何 IK 误差超过 1mm"
    print("  [验证通过] 全程避开奇异发散，三维圆轨迹平滑闭合！")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="DLS-IK 空间画圆实验")
    parser.add_argument("--waypoints", type=int, default=60)
    args = parser.parse_args()
    run_circle_drawing(num_waypoints=args.waypoints)
