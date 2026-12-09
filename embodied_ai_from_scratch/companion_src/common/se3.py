"""
三维空间刚体变换白盒核心库 (SO(3), 单位四元数与 SE(3) 旋量指数/对数映射)
严格遵循 CONVENTIONS.md:
  - 长度单位: 米 (m), 角度单位: 弧度 (rad)
  - 四元数顺序: q = [w, x, y, z] (标量在前 Scalar-First, 与 MuJoCo 原生一致)
  - 旋量顺序: S = [omega_x, omega_y, omega_z, v_x, v_y, v_z]^T (角速度在前, 线速度在后)
"""

from __future__ import annotations

import math
import numpy as np

EPS = 1e-9

# OpenGL/MuJoCo 相机系 (+X右, +Y上, -Z前) 与标准计算机视觉针孔系 (+X右, +Y下, +Z前) 的固定翻转矩阵
R_GL_TO_CV = np.diag([1.0, -1.0, -1.0])


def hat(omega: np.ndarray) -> np.ndarray:
    """将三维向量 omega 映射为 3x3 反对称叉乘矩阵 [omega]_x，满足 [omega]_x @ v == cross(omega, v)。"""
    wx, wy, wz = float(omega[0]), float(omega[1]), float(omega[2])
    return np.array(
        [
            [0.0, -wz, wy],
            [wz, 0.0, -wx],
            [-wy, wx, 0.0],
        ],
        dtype=np.float64,
    )


def vee(skew: np.ndarray) -> np.ndarray:
    """hat 的逆运算：从 3x3 反对称矩阵提取三维向量。"""
    return np.array([skew[2, 1], skew[0, 2], skew[1, 0]], dtype=np.float64)


def rot_x(theta: float) -> np.ndarray:
    """绕 +X 轴旋转 theta 弧度的基本旋转矩阵。"""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def rot_y(theta: float) -> np.ndarray:
    """绕 +Y 轴旋转 theta 弧度的基本旋转矩阵。"""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def rot_z(theta: float) -> np.ndarray:
    """绕 +Z 轴旋转 theta 弧度的基本旋转矩阵。"""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ZYX 外旋 (等价于固定世界系 XYZ 依次旋转 Roll, Pitch, Yaw): R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def so3_exp(omega_theta: np.ndarray) -> np.ndarray:
    """
    罗德里格斯公式 (Rodrigues' Formula): 计算矩阵指数 exp([omega * theta]_x) -> R in SO(3)。
    输入 omega_theta 为旋转轴角向量 (模长即为转角 theta)。
    """
    vec = np.asarray(omega_theta, dtype=np.float64).reshape(3)
    theta = float(np.linalg.norm(vec))
    if theta < EPS:
        return np.eye(3, dtype=np.float64) + hat(vec)
    axis = vec / theta
    K = hat(axis)
    return np.eye(3, dtype=np.float64) + math.sin(theta) * K + (1.0 - math.cos(theta)) * (K @ K)


def axis_angle_to_rot(axis: np.ndarray, theta: float) -> np.ndarray:
    """给定任意三维轴向量与转角 theta (rad)，返回 3x3 旋转矩阵。"""
    ax = np.asarray(axis, dtype=np.float64).reshape(3)
    norm = float(np.linalg.norm(ax))
    if norm < EPS or abs(theta) < EPS:
        return np.eye(3, dtype=np.float64)
    return so3_exp((ax / norm) * theta)


def so3_log(R: np.ndarray) -> np.ndarray:
    """
    SO(3) 对数映射：借助 Shepperd 四元数与 atan2 从旋转矩阵 R 恢复旋转向量 omega * theta in R^3。
    在 theta -> 0 与 theta -> pi 全定义域均保持 ~1e-15 双精度机器级数值稳定性。
    """
    q = rot_to_quat(R)
    v = q[1:]
    v_norm = float(np.linalg.norm(v))
    if v_norm < 1e-12:
        return 2.0 * v
    theta = 2.0 * math.atan2(v_norm, float(q[0]))
    return (theta / v_norm) * v


def rot_to_axis_angle(R: np.ndarray) -> tuple[np.ndarray, float]:
    """从旋转矩阵提取单位轴 axis 与转角 theta in [0, pi]。"""
    rotvec = so3_log(R)
    theta = float(np.linalg.norm(rotvec))
    if theta < EPS:
        return np.array([0.0, 0.0, 1.0], dtype=np.float64), 0.0
    return rotvec / theta, theta


def rot_to_quat(R: np.ndarray) -> np.ndarray:
    """Shepperd 数值稳定算法：将 3x3 旋转矩阵转换为单位四元数 (w, x, y, z)，保证 w >= 0。"""
    R = np.asarray(R, dtype=np.float64).reshape(3, 3)
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[0] < 0.0:
        q = -q
    return q


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    """将单位四元数 (w, x, y, z) 转换为 3x3 旋转矩阵。"""
    q = np.asarray(q, dtype=np.float64).reshape(4)
    q = q / np.linalg.norm(q)
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def quat_conjugate(q: np.ndarray) -> np.ndarray:
    """单位四元数共轭 (即逆旋转): q^* = (w, -x, -y, -z)。"""
    q = np.asarray(q, dtype=np.float64).reshape(4)
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=np.float64)


def quat_multiply(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    """哈密顿四元数乘法 q1 * q2 (Scalar-First: w, x, y, z)。"""
    w1, x1, y1, z1 = np.asarray(q1, dtype=np.float64).reshape(4)
    w2, x2, y2, z2 = np.asarray(q2, dtype=np.float64).reshape(4)
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=np.float64,
    )


def quat_slerp(q0: np.ndarray, q1: np.ndarray, t: float) -> np.ndarray:
    """
    球面线性插值 (Slerp): t in [0, 1]。
    自动处理双倍覆盖问题 (若点积 < 0 则翻转 q1，强制走三维球面最短大圆弧！)。
    """
    q0 = np.asarray(q0, dtype=np.float64).reshape(4)
    q1 = np.asarray(q1, dtype=np.float64).reshape(4)
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)

    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot

    if dot > 0.9995:
        res = (1.0 - t) * q0 + t * q1
        return res / np.linalg.norm(res)

    omega = math.acos(min(dot, 1.0))
    sin_omega = math.sin(omega)
    s0 = math.sin((1.0 - t) * omega) / sin_omega
    s1 = math.sin(t * omega) / sin_omega
    return s0 * q0 + s1 * q1


def make_se3(R: np.ndarray, p: np.ndarray) -> np.ndarray:
    """由 3x3 旋转矩阵 R 与 3维平移向量 p 构造 4x4 齐次变换矩阵 T in SE(3)。"""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.asarray(R, dtype=np.float64).reshape(3, 3)
    T[:3, 3] = np.asarray(p, dtype=np.float64).reshape(3)
    return T


def se3_inv(T: np.ndarray) -> np.ndarray:
    """
    利用旋转矩阵正交性的 O(1) 解析分块求逆 (绝不直接调通用 np.linalg.inv 浪费算力且损失正交性):
    T^{-1} = [ R^T, -R^T p ; 0, 1 ]
    """
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    RT = T[:3, :3].T
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = RT
    T_inv[:3, 3] = -RT @ T[:3, 3]
    return T_inv


def se3_exp(screw: np.ndarray, theta: float) -> np.ndarray:
    """
    旋量矩阵指数映射 exp([S] * theta) -> T in SE(3)。
    输入 screw = [omega (3), v (3)] 为单位螺旋轴 (转动关节满足 ||omega|| == 1, 移动关节满足 ||omega|| == 0, ||v|| == 1)。
    """
    s = np.asarray(screw, dtype=np.float64).reshape(6)
    omega = s[:3]
    v = s[3:]
    omega_norm = float(np.linalg.norm(omega))

    T = np.eye(4, dtype=np.float64)
    if omega_norm < EPS:
        # 纯平移移动关节
        T[:3, 3] = v * theta
        return T

    omega_unit = omega / omega_norm
    v_scaled = v / omega_norm
    ang = theta * omega_norm

    K = hat(omega_unit)
    K2 = K @ K
    R = np.eye(3, dtype=np.float64) + math.sin(ang) * K + (1.0 - math.cos(ang)) * K2
    G = (
        np.eye(3, dtype=np.float64) * ang
        + (1.0 - math.cos(ang)) * K
        + (ang - math.sin(ang)) * K2
    )
    T[:3, :3] = R
    T[:3, 3] = G @ v_scaled
    return T


def se3_log(T: np.ndarray) -> np.ndarray:
    """
    SE(3) 对数映射：从刚体齐次变换矩阵 T 恢复六维位姿误差旋量 xi = [omega*theta, v*theta]^T in R^6。
    """
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    R = T[:3, :3]
    p = T[:3, 3]
    rotvec = so3_log(R)
    theta = float(np.linalg.norm(rotvec))
    if theta < 1e-7:
        return np.concatenate([rotvec, p])

    omega = rotvec / theta
    K = hat(omega)
    cot_half = 1.0 / math.tan(0.5 * theta)
    G_inv = (
        (1.0 / theta) * np.eye(3, dtype=np.float64)
        - 0.5 * K
        + (1.0 / theta - 0.5 * cot_half) * (K @ K)
    )
    v = G_inv @ p
    return np.concatenate([rotvec, v * theta])


def se3_adjoint(T: np.ndarray) -> np.ndarray:
    """计算 T in SE(3) 的 6x6 伴随变换矩阵 Ad_T，用于把一个坐标系的运动旋量变换到另一坐标系。"""
    T = np.asarray(T, dtype=np.float64).reshape(4, 4)
    R = T[:3, :3]
    p = T[:3, 3]
    Ad = np.zeros((6, 6), dtype=np.float64)
    Ad[:3, :3] = R
    Ad[3:, :3] = hat(p) @ R
    Ad[3:, 3:] = R
    return Ad
