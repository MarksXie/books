#!/usr/bin/env python3
"""
第 6 章白盒实现 2：手眼标定 (Hand-Eye Calibration) 经典方程 A_i X = X B_i 线性最小二乘与 SVD 正交化求解器！
适用场景：
  - 眼在手上 (Eye-in-Hand): 相机固连在机械臂腕部，X = T_{gripper}^{cam} 为待求固定手眼变换矩阵。
    当机械臂从姿态 1 移动到姿态 2：
      A = (T_{base}^{gripper,2})^{-1} @ T_{base}^{gripper,1}   (由机械臂正运动学已知)
      B = T_{cam,2}^{board} @ (T_{cam,1}^{board})^{-1}         (由相机观测棋盘格标定板已知)
    恒满足刚体运动闭环方程: A @ X = X @ B！
"""

from __future__ import annotations

import pathlib
import sys

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.se3 import hat, make_se3, rpy_to_rot, se3_inv, so3_log


def solve_hand_eye_ax_xb(A_list: list[np.ndarray], B_list: list[np.ndarray]) -> np.ndarray:
    """
    求解刚体变换方程组 A_i X = X B_i (i = 1..M, M >= 3 且旋转轴不共线):
      第一步 (Park & Martin 李代数线性最小二乘 + SVD 正交投影求解 R_X):
        由 R_{A,i} R_X = R_X R_{B,i} => log(R_{A,i}) = R_X log(R_{B,i})
        构造协方差矩阵 M = sum_i alpha_i * beta_i^T，对 M 做奇异值分解 U S V^T，
        最优正交旋转矩阵即为 R_X = U @ diag(1, 1, det(U V^T)) @ V^T！
      第二步 (最小二乘求解平移向量 p_X):
        (R_{A,i} - I_3) p_X = R_X p_{B,i} - p_{A,i}
    """
    assert len(A_list) == len(B_list) and len(A_list) >= 3

    # 1. 利用李代数旋转向量对应关系 + Kabsch/SVD 严格正交极分解求 R_X
    H_cov = np.zeros((3, 3), dtype=np.float64)
    for A, B in zip(A_list, B_list):
        alpha = so3_log(A[:3, :3])
        beta = so3_log(B[:3, :3])
        H_cov += np.outer(alpha, beta)

    U, _, Vt = np.linalg.svd(H_cov)
    d = 1.0 if np.linalg.det(U @ Vt) > 0.0 else -1.0
    R_x = U @ np.diag([1.0, 1.0, d]) @ Vt

    # 2. 组装超定线性方程组 C * p_X = d_rhs 求解平移向量 p_X
    C_blocks = []
    d_blocks = []
    for A, B in zip(A_list, B_list):
        C_blocks.append(A[:3, :3] - np.eye(3, dtype=np.float64))
        d_blocks.append(R_x @ B[:3, 3] - A[:3, 3])

    C_mat = np.vstack(C_blocks)
    d_vec = np.concatenate(d_blocks)
    p_x, _, _, _ = np.linalg.lstsq(C_mat, d_vec, rcond=None)

    return make_se3(R_x, p_x)


def main() -> None:
    rng = np.random.default_rng(100)

    # 模拟真实的 SO-100 腕部相机手眼安装矩阵真值 X_gt = T_{palm}^{wrist_cam}
    X_gt = make_se3(rpy_to_rot(0.05, -0.26, 1.5708), np.array([-0.038, 0.0, 0.025]))
    # 桌面固定棋盘格在基座系下的位姿 T_{base}^{board}
    T_base_board = make_se3(rpy_to_rot(0.0, 0.0, 0.12), np.array([0.24, 0.02, 0.0]))

    # 采样 12 组不同机械臂手腕观测姿态 T_{base}^{palm, k}
    T_base_palm_samples = []
    T_cam_board_samples = []
    for _ in range(12):
        angles = rng.uniform(-0.6, 0.6, size=3)
        pos = rng.uniform([0.14, -0.10, 0.12], [0.28, 0.10, 0.28])
        T_bp = make_se3(rpy_to_rot(*angles), pos)
        # 闭环真值关系: T_{base}^{board} = T_{base}^{palm} @ X_gt @ T_{cam}^{board}
        T_cb = se3_inv(T_bp @ X_gt) @ T_base_board
        T_base_palm_samples.append(T_bp)
        T_cam_board_samples.append(T_cb)

    A_list, B_list = [], []
    for i in range(len(T_base_palm_samples) - 1):
        A_i = se3_inv(T_base_palm_samples[i + 1]) @ T_base_palm_samples[i]
        B_i = T_cam_board_samples[i + 1] @ se3_inv(T_cam_board_samples[i])
        A_list.append(A_i)
        B_list.append(B_i)

    X_est = solve_hand_eye_ax_xb(A_list, B_list)
    rot_err = float(np.linalg.norm(so3_log(X_est[:3, :3].T @ X_gt[:3, :3])))
    pos_err = float(np.linalg.norm(X_est[:3, 3] - X_gt[:3, 3]))

    print("==================================================================")
    print("  [第 6 章] 手眼标定方程 AX = XB (SVD 李代数 + 线性最小二乘) 验证")
    print("==================================================================")
    print(f"  手眼平移真值 p_X (m)   : {np.round(X_gt[:3, 3], 6)}")
    print(f"  标定恢复平移 p_est (m) : {np.round(X_est[:3, 3], 6)}")
    print(f"  旋转误差 (rad) / 平移误差 (mm) : {rot_err:.3e} rad / {pos_err * 1000.0:.6f} mm")
    assert rot_err < 1e-10 and pos_err < 1e-10
    print("  [验证通过] 手眼变换矩阵 X 达到双精度零误差标定恢复！")


if __name__ == "__main__":
    main()
