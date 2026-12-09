"""
SO-100 机械臂旋量正运动学 (PoE)、几何雅可比矩阵与阻尼最小二乘数值逆运动学 (DLS-IK) 核心实现。
几何参数与 `companion_src/models/so100_tabletop.xml` 保持 IEEE 双精度机器级 100% 一致！
"""

from __future__ import annotations

import numpy as np

from .se3 import hat, make_se3, se3_adjoint, se3_exp, so3_log

# ==============================================================================
# SO-100 5 自由度臂身运动学链精确零位几何常数 (单位: 米 m, 弧度 rad)
# 第 6 自由度为末端平行夹爪开合 (0.0 ~ 0.026 m)
# ==============================================================================

# 零位 (q = [0, 0, 0, 0, 0]) 时末端 TCP 在基座系 {B} 中的齐次变换矩阵 M_home
# 高度累加: 0.060 (底座) + 0.045 (肩偏置) + 0.120 (大臂) + 0.120 (小臂) + 0.045 (腕偏置) + 0.060 (TCP指尖) = 0.450 m
SO100_HOME_M = make_se3(np.eye(3), np.array([0.0, 0.0, 0.450], dtype=np.float64))

# 零位时 5 个转动关节的转轴方向 omega_i 与轴上一点坐标 p_i
_JOINT_OMEGAS = [
    np.array([0.0, 0.0, 1.0]),  # J1: shoulder_pan   (绕 +Z)
    np.array([0.0, 1.0, 0.0]),  # J2: shoulder_lift  (绕 +Y)
    np.array([0.0, 1.0, 0.0]),  # J3: elbow_flex     (绕 +Y)
    np.array([0.0, 1.0, 0.0]),  # J4: wrist_flex     (绕 +Y)
    np.array([0.0, 0.0, 1.0]),  # J5: wrist_roll     (绕 +Z)
]

_JOINT_POINTS = [
    np.array([0.0, 0.0, 0.060]),
    np.array([0.0, 0.0, 0.105]),
    np.array([0.0, 0.0, 0.225]),
    np.array([0.0, 0.0, 0.345]),
    np.array([0.0, 0.0, 0.390]),
]


def _build_screw_axes() -> np.ndarray:
    """由 S_i = [omega_i, -omega_i x p_i]^T 生成 6x5 空间螺旋轴矩阵，每列对应一个关节。"""
    cols = []
    for w, p in zip(_JOINT_OMEGAS, _JOINT_POINTS):
        v = -np.cross(w, p)
        cols.append(np.concatenate([w, v]))
    return np.column_stack(cols).astype(np.float64)


SO100_SCREW_AXES = _build_screw_axes()  # shape: (6, 5)

# 6 轴软限位 (前 5 个为臂身旋转关节 rad，第 6 个为夹爪单侧行程 m)，严格对齐 so100_tabletop.xml
SO100_JOINT_LIMITS = np.array(
    [
        [-2.618, 2.618],   # J1 shoulder_pan
        [-1.920, 1.920],   # J2 shoulder_lift
        [-2.356, 2.356],   # J3 elbow_flex
        [-2.094, 2.094],   # J4 wrist_flex
        [-3.142, 3.142],   # J5 wrist_roll
        [0.000, 0.026],    # J6 gripper slide
    ],
    dtype=np.float64,
)


def forward_kinematics_poe(
    q_arm: np.ndarray,
    screw_axes: np.ndarray = SO100_SCREW_AXES,
    M_home: np.ndarray = SO100_HOME_M,
) -> np.ndarray:
    """
    空间系指数积公式 (Space-Frame PoE):
      T(q) = exp([S_1] q_1) @ exp([S_2] q_2) @ ... @ exp([S_5] q_5) @ M_home
    输入 q_arm 长度为 5 (或取 6 维控制向量的前 5 个关节)，返回 4x4 末端 TCP 齐次位姿矩阵。
    """
    q = np.asarray(q_arm, dtype=np.float64).ravel()[: screw_axes.shape[1]]
    T = np.eye(4, dtype=np.float64)
    for i in range(q.shape[0]):
        T = T @ se3_exp(screw_axes[:, i], float(q[i]))
    return T @ M_home


def space_jacobian(
    q_arm: np.ndarray,
    screw_axes: np.ndarray = SO100_SCREW_AXES,
) -> np.ndarray:
    """
    计算 6xN 空间旋量雅可比矩阵 J_s(q):
      第 i 列 J_{s,i} = Ad_{exp([S_1]q_1)...exp([S_{i-1}]q_{i-1})} @ S_i
    满足空间旋量速度 V_s = [omega_s, v_origin]^T = J_s(q) @ dq。
    """
    q = np.asarray(q_arm, dtype=np.float64).ravel()[: screw_axes.shape[1]]
    n = q.shape[0]
    Js = np.zeros((6, n), dtype=np.float64)
    T_accum = np.eye(4, dtype=np.float64)
    for i in range(n):
        if i == 0:
            Js[:, 0] = screw_axes[:, 0]
        else:
            Js[:, i] = se3_adjoint(T_accum) @ screw_axes[:, i]
        T_accum = T_accum @ se3_exp(screw_axes[:, i], float(q[i]))
    return Js


def geometric_tcp_jacobian(
    q_arm: np.ndarray,
    screw_axes: np.ndarray = SO100_SCREW_AXES,
    M_home: np.ndarray = SO100_HOME_M,
) -> np.ndarray:
    """
    计算世界系下直接作用于 TCP 参考点 p_tcp 的几何雅可比矩阵 J_tcp (shape: 6x5):
      前 3 行为 TCP 世界线速度雅可比 J_v (满足 p_dot_tcp = J_v @ dq)
      后 3 行为 TCP 世界角速度雅可比 J_w (满足 omega_world = J_w @ dq)
    注：该矩阵与 MuJoCo 内置 `mj_jacSite(model, data, jacp, jacr, tcp_site_id)` 输出完全等价！
    推导关系：p_dot_tcp = v_origin + omega_s x p_tcp = v_origin - [p_tcp]_x @ omega_s。
    """
    Js = space_jacobian(q_arm, screw_axes)
    T_tcp = forward_kinematics_poe(q_arm, screw_axes, M_home)
    p_tcp = T_tcp[:3, 3]

    J_w = Js[:3, :]
    J_v = Js[3:, :] - hat(p_tcp) @ J_w
    return np.vstack([J_v, J_w])


def damped_least_squares_ik(
    target_pos: np.ndarray,
    target_rot: np.ndarray | None = None,
    q_init: np.ndarray | None = None,
    damping: float = 0.03,
    pos_weight: float = 1.0,
    rot_weight: float = 0.35,
    tol_pos: float = 1e-4,
    tol_rot: float = 5e-3,
    max_iters: int = 120,
    max_step: float = 0.25,
) -> tuple[np.ndarray, bool, dict[str, float | int]]:
    """
    工业级阻尼最小二乘 (Damped Least Squares / Levenberg-Marquardt) 数值逆运动学求解器。
    支持：
      1. 仅求解三维位置 IK (当 target_rot 为 None 时，充分利用 5 自由度冗余度高成功率到达任意工作空间点)
      2. 同时跟踪三维位置 + 姿态 (当给定 target_rot 3x3 旋转矩阵时，自适应欠驱动 5-DoF 姿态最佳逼近)
      3. 全程自动执行关节软限位投影钳位，拒绝飞出物理可行域。
    返回: (q_sol (5,), converged (bool), info_dict)
    """
    target_pos = np.asarray(target_pos, dtype=np.float64).reshape(3)
    if q_init is None:
        # 选用微弯肘部姿态作为初始猜测，天然避开完全竖直零位的奇异构型！
        q = np.array([0.0, 0.45, 0.75, 0.35, 0.0], dtype=np.float64)
    else:
        q = np.asarray(q_init, dtype=np.float64).ravel()[:5].copy()

    low = SO100_JOINT_LIMITS[:5, 0]
    high = SO100_JOINT_LIMITS[:5, 1]
    q = np.clip(q, low, high)

    pos_err_norm = float("inf")
    rot_err_norm = 0.0
    it = 0

    for it in range(1, max_iters + 1):
        T_curr = forward_kinematics_poe(q)
        p_curr = T_curr[:3, 3]
        R_curr = T_curr[:3, :3]

        e_pos = target_pos - p_curr
        pos_err_norm = float(np.linalg.norm(e_pos))

        J_full = geometric_tcp_jacobian(q)  # [J_v (3x5); J_w (3x5)]

        if target_rot is None:
            if pos_err_norm < tol_pos:
                return q, True, {"iters": it, "pos_err": pos_err_norm, "rot_err": 0.0}
            J = J_full[:3, :]
            err = e_pos
        else:
            # 世界系姿态旋转向量误差: R_err = R_target @ R_curr^T
            e_rot = so3_log(np.asarray(target_rot, dtype=np.float64) @ R_curr.T)
            rot_err_norm = float(np.linalg.norm(e_rot))
            if pos_err_norm < tol_pos and rot_err_norm < tol_rot:
                return q, True, {"iters": it, "pos_err": pos_err_norm, "rot_err": rot_err_norm}
            J = np.vstack([pos_weight * J_full[:3, :], rot_weight * J_full[3:, :]])
            err = np.concatenate([pos_weight * e_pos, rot_weight * e_rot])

        # DLS 核心迭代步: dq = J^T (J J^T + lambda^2 I)^{-1} e
        m = J.shape[0]
        JJT_damped = J @ J.T + (damping * damping) * np.eye(m, dtype=np.float64)
        dq = J.T @ np.linalg.solve(JJT_damped, err)

        step_norm = float(np.linalg.norm(dq))
        if step_norm > max_step:
            dq *= max_step / step_norm

        q = np.clip(q + dq, low, high)

    converged = pos_err_norm < tol_pos and (target_rot is None or rot_err_norm < tol_rot)
    return q, converged, {"iters": it, "pos_err": pos_err_norm, "rot_err": rot_err_norm}
