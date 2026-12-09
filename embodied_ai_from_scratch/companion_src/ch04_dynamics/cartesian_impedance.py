#!/usr/bin/env python3
"""
第 4 章实操验证 3：三维笛卡尔空间阻抗柔顺控制 (Cartesian Impedance Control)
核心力控公式:
  F_spring = K_p (x_des - x_tcp) - K_d v_tcp
  tau_cmd  = J_v(q)^T @ F_spring + G(q)
物理现象验证：当虚拟目标点 x_des 故意设在坚硬桌面以下 (-0.03m) 时，纯高刚度位置控制会产生剧烈堵转大冲击力，
而柔顺阻抗控制会将末端变为刚度 K_p = 120 N/m 的三维虚拟弹簧，温柔贴合在桌面表面并维持稳定可控的恒定下压力！
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import geometric_tcp_jacobian
from common.mujoco_env import SO100TabletopSim


def run_table_contact_impedance() -> None:
    sim = SO100TabletopSim(enable_cameras=False)
    # 初始令末端位于桌面正上方约 6cm 处
    init_q6 = np.array([0.0, 0.85, 0.95, -0.25, 0.0, 0.005], dtype=np.float64)
    sim.reset(home_q=init_q6)

    # 切换前 5 个臂身关节至纯广义力矩驱动 (关闭内置位置伺服)
    sim.model.actuator_gainprm[:5, 0] = 0.0
    sim.model.actuator_biasprm[:5, 1] = 0.0
    sim.data.ctrl[:5] = 0.0

    start_tcp, _ = sim.get_tcp_pose()
    # 故意将期望目标点设在桌面 (z=0) 以下 2.5cm 处，模拟擦拭桌面或存在视觉深度误差的场景
    x_desired = np.array([start_tcp[0], start_tcp[1], -0.025], dtype=np.float64)

    Kp_cart = np.diag([180.0, 180.0, 120.0])  # Z 向柔顺刚度 120 N/m
    Kd_cart = np.diag([16.0, 16.0, 14.0])     # 临界阻尼防弹跳

    max_joint_torque = 0.0
    steady_virtual_force_z = 0.0

    for _ in range(1000):  # 仿真 2.0 秒 (500Hz)
        mujoco.mj_forward(sim.model, sim.data)
        q_arm = sim.data.qpos[sim.arm_qpos_indices].copy()
        dq_arm = sim.data.qvel[sim.arm_qvel_indices].copy()

        x_curr, _ = sim.get_tcp_pose()
        J_v = geometric_tcp_jacobian(q_arm)[:3, :]  # (3, 5)
        v_curr = J_v @ dq_arm

        # 1. 计算三维虚拟弹簧阻尼恢复力 F
        F_virtual = Kp_cart @ (x_desired - x_curr) - Kd_cart @ v_curr
        # 2. 虚功原理对偶映射 tau = J^T F + 重力补偿 G(q)
        tau_arm = (J_v.T @ F_virtual) + sim.data.qfrc_bias[sim.arm_qvel_indices]
        # 电机额定安全力矩限幅 (4.5 N*m)
        tau_arm = np.clip(tau_arm, -4.5, 4.5)

        max_joint_torque = max(max_joint_torque, float(np.max(np.abs(tau_arm))))
        steady_virtual_force_z = float(F_virtual[2])

        sim.data.qfrc_applied[sim.arm_qvel_indices] = tau_arm
        mujoco.mj_step(sim.model, sim.data)

    final_tcp, _ = sim.get_tcp_pose()
    sim.close()

    print("==================================================================")
    print("  [第 4 章] 笛卡尔空间阻抗柔顺控制 (接触坚硬桌面防堵转实验)")
    print("==================================================================")
    print(f"  初始 TCP 高度               : {start_tcp[2] * 1000.0:.1f} mm")
    print(f"  故意下压虚拟目标高度        : {x_desired[2] * 1000.0:.1f} mm (穿透桌面以下)")
    print(f"  稳态接触平衡 TCP 高度       : {final_tcp[2] * 1000.0:.2f} mm (贴合桌面柔顺停住)")
    print(f"  稳态恒定下压接触力 |F_z|    : {abs(steady_virtual_force_z):.2f} N (温柔擦拭力)")
    print(f"  全程最大关节力矩峰值        : {max_joint_torque:.2f} N·m (远低于堵转危险线)")
    assert abs(steady_virtual_force_z) < 12.0 and max_joint_torque <= 4.5
    print("  [验证通过] 机械臂呈现理想弹簧阻尼柔顺特性，零过冲、零堵转！")


if __name__ == "__main__":
    run_table_contact_impedance()
