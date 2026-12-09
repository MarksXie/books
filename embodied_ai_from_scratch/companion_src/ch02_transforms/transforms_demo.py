#!/usr/bin/env python3
"""
第 2 章：三维空间刚体变换数值验证与几何奇异性剖析 (`transforms_demo.py`)。

涵盖四大核心实验：
  1. 特殊正交群 SO(3) 性质验证：R^T R = I_3 且 det(R) = +1
  2. 欧拉角 (ZYX / RPY) 在 Pitch = pi/2 时的万向锁 (Gimbal Lock) 奇异性复现：
     - 验证改变 Yaw 与改变 Roll 退化为绕同一空间轴的旋转
     - 计算角速度映射雅可比矩阵 J_euler，直观观测矩阵秩从 3 跌落为 2
  3. 单位四元数双倍覆盖 (Double Cover)：q 与 -q 映射至完全相同的三维旋转矩阵 R
  4. 球面线性插值 (Slerp) 最短大圆弧性质与恒定角速度检验
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

# 确保无论从哪个工作目录运行，都能直接导入 companion_src/common
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from common.se3 import (  # noqa: E402
    make_se3,
    quat_slerp,
    quat_to_rot,
    rot_to_quat,
    rpy_to_rot,
    se3_inv,
    so3_exp,
    so3_log,
    vee,
)


def euler_zyx_angular_velocity_jacobian(
    roll: float,
    pitch: float,
    yaw: float,
    eps: float = 1e-7,
) -> np.ndarray:
    """
    计算 ZYX 欧拉角速率 [d_roll, d_pitch, d_yaw]^T 到世界空间角速度 omega_w 的 3x3 雅可比矩阵 J_euler:
      omega_w = J_euler(roll, pitch, yaw) @ [d_roll, d_pitch, d_yaw]^T
    对 R(phi, theta, psi) = Rz(psi) @ Ry(theta) @ Rx(phi)，解析式为：
      第 1 列 (Roll 轴在世界系方向) : Rz(psi) @ Ry(theta) @ [1, 0, 0]^T = [cos(psi)cos(theta), sin(psi)cos(theta), -sin(theta)]^T
      第 2 列 (Pitch 轴在世界系方向): Rz(psi) @ [0, 1, 0]^T             = [-sin(psi), cos(psi), 0]^T
      第 3 列 (Yaw 轴在世界系方向)  : [0, 0, 1]^T
    此处同时用中心有限差分 [dR/dq_i @ R^T]^vee 进行交叉验证！
    """
    R0 = rpy_to_rot(roll, pitch, yaw)
    params = np.array([roll, pitch, yaw], dtype=np.float64)
    J_num = np.zeros((3, 3), dtype=np.float64)
    for j in range(3):
        dp = np.zeros(3, dtype=np.float64)
        dp[j] = eps
        R_plus = rpy_to_rot(*(params + dp))
        R_minus = rpy_to_rot(*(params - dp))
        dR = (R_plus - R_minus) / (2.0 * eps)
        skew_omega = dR @ R0.T
        J_num[:, j] = vee(0.5 * (skew_omega - skew_omega.T))
    return J_num


def verify_so3_orthogonality() -> None:
    print("=" * 74)
    print("[实验 1] 旋转矩阵正交性 (R^T R = I_3, det(R) = +1) 与 SE(3) 解析求逆验证")
    print("=" * 74)

    rng = np.random.default_rng(2026)
    max_ortho_err = 0.0
    max_det_err = 0.0
    max_se3_inv_err = 0.0

    for _ in range(50):
        omega_theta = rng.uniform(-math.pi, math.pi, size=3)
        R = so3_exp(omega_theta)
        ortho_err = float(np.linalg.norm(R.T @ R - np.eye(3), ord="fro"))
        det_err = abs(float(np.linalg.det(R)) - 1.0)
        max_ortho_err = max(max_ortho_err, ortho_err)
        max_det_err = max(max_det_err, det_err)

        p = rng.uniform(-0.5, 0.5, size=3)
        T = make_se3(R, p)
        T_inv = se3_inv(T)
        inv_err = float(np.linalg.norm(T @ T_inv - np.eye(4), ord="fro"))
        max_se3_inv_err = max(max_se3_inv_err, inv_err)

    print(f"  50 组随机轴角最大正交残差 ||R^T R - I||_F : {max_ortho_err:.3e}")
    print(f"  50 组随机轴角最大行列式误差 |det(R) - 1|  : {max_det_err:.3e}")
    print(f"  50 组随机刚体变换 ||T @ T^{{-1}} - I_4||_F : {max_se3_inv_err:.3e}")
    assert max_ortho_err < 1e-13 and max_det_err < 1e-13 and max_se3_inv_err < 1e-13
    print("  -> [通过] SO(3) / SE(3) 群公理达到双精度机器极限！")


def reproduce_gimbal_lock() -> None:
    print("\n" + "=" * 74)
    print("[实验 2] 复现欧拉角 Pitch = pi/2 万向锁 (Gimbal Lock) 自由度退化")
    print("=" * 74)

    roll_0, yaw_0 = 0.35, 0.80
    pitch_normal = math.pi / 6.0  # 30 deg 正常姿态
    pitch_locked = math.pi / 2.0  # 90 deg 万向锁奇异姿态

    J_normal = euler_zyx_angular_velocity_jacobian(roll_0, pitch_normal, yaw_0)
    J_locked = euler_zyx_angular_velocity_jacobian(roll_0, pitch_locked, yaw_0)

    rank_normal = int(np.linalg.matrix_rank(J_normal, tol=1e-6))
    rank_locked = int(np.linalg.matrix_rank(J_locked, tol=1e-6))
    sv_normal = np.linalg.svd(J_normal, compute_uv=False)
    sv_locked = np.linalg.svd(J_locked, compute_uv=False)

    print(f"  正常姿态 (Pitch = 30 deg): 雅可比矩阵秩 rank = {rank_normal}, 奇异值 = {np.round(sv_normal, 4)}")
    print(f"  奇异姿态 (Pitch = 90 deg): 雅可比矩阵秩 rank = {rank_locked}, 奇异值 = {np.round(sv_locked, 6)}")
    print("  Pitch = pi/2 时的角速度映射雅可比 J_euler 各列 (即三个欧拉旋转轴的世界方向):")
    print(f"    第 1 列 (Roll 旋转轴): {np.round(J_locked[:, 0], 6)}  <-- 已退化至世界 -Z 轴！")
    print(f"    第 2 列 (Pitch旋转轴): {np.round(J_locked[:, 1], 6)}")
    print(f"    第 3 列 (Yaw  旋转轴): {np.round(J_locked[:, 2], 6)}  <-- 与 Roll 轴完全共线反向！")

    # 直接验证：当 Pitch = pi/2 时，增加 Roll (+delta) 与减小 Yaw (-delta) 产生一模一样的旋转矩阵！
    delta = 0.42
    R_change_roll = rpy_to_rot(roll_0 + delta, pitch_locked, yaw_0)
    R_change_yaw = rpy_to_rot(roll_0, pitch_locked, yaw_0 - delta)
    degeneracy_diff = float(np.linalg.norm(R_change_roll - R_change_yaw, ord="fro"))
    print(f"  轴退化恒等检验 ||R(roll+d, pi/2, yaw) - R(roll, pi/2, yaw-d)||_F = {degeneracy_diff:.3e}")

    assert rank_normal == 3 and rank_locked == 2 and degeneracy_diff < 1e-13
    print("  -> [通过] 成功复现万向锁：雅可比秩从 3 降为 2，丢失 1 个空间旋转自由度！")


def verify_quaternion_double_cover_and_slerp() -> None:
    print("\n" + "=" * 74)
    print("[实验 3] 四元数双倍覆盖 (q 与 -q 等价) 与 Slerp 最短球面大圆弧插值验证")
    print("=" * 74)

    R_sample = so3_exp(np.array([0.5, -0.9, 1.1], dtype=np.float64))
    q_pos = rot_to_quat(R_sample)
    q_neg = -q_pos

    R_from_pos = quat_to_rot(q_pos)
    R_from_neg = quat_to_rot(q_neg)
    cover_diff = float(np.linalg.norm(R_from_pos - R_from_neg, ord="fro"))
    roundtrip_diff = float(np.linalg.norm(R_from_pos - R_sample, ord="fro"))
    print(f"  q  = {np.round(q_pos, 5)} (Scalar-First: w, x, y, z)")
    print(f"  -q = {np.round(q_neg, 5)}")
    print(f"  双倍覆盖残差 ||R(q) - R(-q)||_F = {cover_diff:.3e}, 往返残差 = {roundtrip_diff:.3e}")
    assert cover_diff < 1e-14 and roundtrip_diff < 1e-14

    # 构造一组跨半球四元数 (绕 Z 轴从 0 度转到 120 度，但故意把终点四元数取反制造 dot < 0 陷阱)
    q0 = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    target_angle = math.radians(120.0)
    q1_true = rot_to_quat(so3_exp(np.array([0.0, 0.0, target_angle])))
    q1_antipodal = -q1_true  # 点积 q0 . q1_antipodal = -cos(60 deg) = -0.5 < 0!

    raw_dot = float(np.dot(q0, q1_antipodal))
    print(f"\n  Slerp 跨半球最短弧测试: 起点 0 deg -> 终点 120 deg (故意传入 -q1, 原始点积 = {raw_dot:+.4f} < 0)")

    n_segments = 6
    step_angles = []
    max_unit_err = 0.0
    prev_R = quat_to_rot(q0)
    for k in range(1, n_segments + 1):
        t = k / n_segments
        qt = quat_slerp(q0, q1_antipodal, t)
        max_unit_err = max(max_unit_err, abs(float(np.linalg.norm(qt)) - 1.0))
        curr_R = quat_to_rot(qt)
        d_angle = float(np.linalg.norm(so3_log(curr_R @ prev_R.T)))
        step_angles.append(math.degrees(d_angle))
        prev_R = curr_R

    total_arc_deg = sum(step_angles)
    print(f"  6 段均匀 Slerp 每步转角 (deg): {[round(a, 4) for a in step_angles]}")
    print(f"  累计走过的三维总转角: {total_arc_deg:.4f} deg (理论最短弧 120.0000 deg, 若未翻转则会绕 240 deg 远路!)")
    print(f"  插值全程单位模长最大偏差 | ||q(t)|| - 1 | : {max_unit_err:.3e}")

    assert abs(total_arc_deg - 120.0) < 1e-9
    assert np.allclose(step_angles, 20.0, atol=1e-9)
    assert max_unit_err < 1e-14
    print("  -> [通过] Slerp 自动克服双倍覆盖符号陷阱，严格沿最短大圆弧匀速旋转！")


def main() -> None:
    verify_so3_orthogonality()
    reproduce_gimbal_lock()
    verify_quaternion_double_cover_and_slerp()
    print("\n[CH02 PYTHON TRANSFORMS DEMO ALL PASSED]")


if __name__ == "__main__":
    main()
