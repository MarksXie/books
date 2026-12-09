#!/usr/bin/env python3
"""
第 3 章实操验证 1：指数积 (PoE) 正运动学与几何雅可比矩阵 vs. MuJoCo 物理引擎内置解算器机器精度对拍！
证明手写旋量公式 T(q) = exp([S_1]q_1)...exp([S_5]q_5) M_home 与 MuJoCo 内部广义坐标运动学达到 < 1e-12 误差级完全一致。
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import (
    SO100_JOINT_LIMITS,
    forward_kinematics_poe,
    geometric_tcp_jacobian,
)
from common.mujoco_env import SO100TabletopSim


def run_poe_verification(num_samples: int = 25, seed: int = 42) -> None:
    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(enable_cameras=False)

    low = SO100_JOINT_LIMITS[:5, 0]
    high = SO100_JOINT_LIMITS[:5, 1]

    max_pos_err = 0.0
    max_rot_err = 0.0
    max_jac_err = 0.0

    jacp = np.zeros((3, sim.model.nv), dtype=np.float64)
    jacr = np.zeros((3, sim.model.nv), dtype=np.float64)

    for i in range(num_samples):
        q_test = np.zeros(5, dtype=np.float64) if i == 0 else rng.uniform(low, high)
        sim.data.qpos[sim.arm_qpos_indices] = q_test
        mujoco.mj_forward(sim.model, sim.data)

        # 1. 手写 PoE 正运动学结果
        T_poe = forward_kinematics_poe(q_test)
        p_poe = T_poe[:3, 3]
        R_poe = T_poe[:3, :3]

        # 2. MuJoCo 内置正运动学真值
        p_mj, R_mj = sim.get_tcp_pose()

        # 3. 手写几何雅可比 vs MuJoCo mj_jacSite
        J_poe = geometric_tcp_jacobian(q_test)
        jacp.fill(0.0)
        jacr.fill(0.0)
        mujoco.mj_jacSite(sim.model, sim.data, jacp, jacr, sim.tcp_site_id)
        J_mj = np.vstack([jacp[:, sim.arm_qvel_indices], jacr[:, sim.arm_qvel_indices]])

        pos_err = float(np.linalg.norm(p_poe - p_mj))
        rot_err = float(np.linalg.norm(R_poe - R_mj, ord="fro"))
        jac_err = float(np.linalg.norm(J_poe - J_mj, ord="fro"))

        max_pos_err = max(max_pos_err, pos_err)
        max_rot_err = max(max_rot_err, rot_err)
        max_jac_err = max(max_jac_err, jac_err)

    sim.close()

    print("==================================================================")
    print("  [第 3 章] SO-100 旋量指数积 (PoE) vs. MuJoCo 引擎机器精度对拍报告")
    print("==================================================================")
    print(f"  随机关节构型测试组数       : {num_samples}")
    print(f"  最大 TCP 位置绝对误差 (m)  : {max_pos_err:.3e}")
    print(f"  最大 TCP 旋转矩阵范数误差  : {max_rot_err:.3e}")
    print(f"  最大 6x5 雅可比矩阵误差    : {max_jac_err:.3e}")
    assert max_pos_err < 1e-10, f"位置误差超限: {max_pos_err}"
    assert max_rot_err < 1e-10, f"旋转误差超限: {max_rot_err}"
    assert max_jac_err < 1e-10, f"雅可比误差超限: {max_jac_err}"
    print("  [验证通过] 手推 PoE 公式与物理引擎真值达到双精度浮点机器极限一致！")


if __name__ == "__main__":
    run_poe_verification()
