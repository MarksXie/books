"""
《从零构建具身智能》全书公共基础库 (common)
严格对齐 CONVENTIONS.md 中的右手坐标系、SI 国际单位制与 Scalar-First (w, x, y, z) 四元数规范。
"""

from .se3 import (
    R_GL_TO_CV,
    axis_angle_to_rot,
    hat,
    make_se3,
    quat_conjugate,
    quat_multiply,
    quat_slerp,
    quat_to_rot,
    rot_to_axis_angle,
    rot_to_quat,
    rot_x,
    rot_y,
    rot_z,
    rpy_to_rot,
    se3_exp,
    se3_inv,
    se3_log,
    so3_exp,
    so3_log,
    vee,
)
from .kinematics import (
    SO100_HOME_M,
    SO100_JOINT_LIMITS,
    SO100_SCREW_AXES,
    damped_least_squares_ik,
    forward_kinematics_poe,
    geometric_tcp_jacobian,
    space_jacobian,
)
from .normalizer import ActionStateNormalizer

__all__ = [
    "R_GL_TO_CV",
    "hat",
    "vee",
    "rot_x",
    "rot_y",
    "rot_z",
    "rpy_to_rot",
    "axis_angle_to_rot",
    "rot_to_axis_angle",
    "so3_exp",
    "so3_log",
    "rot_to_quat",
    "quat_to_rot",
    "quat_multiply",
    "quat_conjugate",
    "quat_slerp",
    "make_se3",
    "se3_inv",
    "se3_exp",
    "se3_log",
    "SO100_HOME_M",
    "SO100_SCREW_AXES",
    "SO100_JOINT_LIMITS",
    "forward_kinematics_poe",
    "space_jacobian",
    "geometric_tcp_jacobian",
    "damped_least_squares_ik",
    "ActionStateNormalizer",
]
