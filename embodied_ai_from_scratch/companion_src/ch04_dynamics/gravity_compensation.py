#!/usr/bin/env python3
"""
第 4 章实操验证 2：SO-100 机械臂重力补偿 (Gravity Compensation) —— 实现主从遥操作主臂“零重力失重悬浮”手感！
对比：
  - 无重力补偿纯弱阻尼模式：机械臂在自身重力矩作用下迅速下坠砸向桌面；
  - 开启 qfrc_bias 精确重力前馈补偿：机械臂在任意半空姿态松手后稳稳失重悬浮，漂移 < 0.1 毫米！
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.mujoco_env import SO100TabletopSim


def simulate_hover_drift(enable_gravity_comp: bool, duration_s: float = 1.5) -> float:
    sim = SO100TabletopSim(enable_cameras=False)
    # 设定一个前伸悬臂高重力负载测试姿态
    test_q6 = np.array([0.3, 0.85, 0.55, 0.30, -0.2, 0.015], dtype=np.float64)
    sim.reset(home_q=test_q6)

    # 关闭内置位置伺服 kp 增益，模拟纯力矩直接控制模式 (主臂拖动示教状态)
    saved_kp = sim.model.actuator_gainprm[:6, 0].copy()
    sim.model.actuator_gainprm[:6, 0] = 0.0
    sim.model.actuator_biasprm[:6, 1] = 0.0
    sim.data.ctrl[:6] = 0.0

    initial_tcp, _ = sim.get_tcp_pose()
    steps = int(duration_s / sim.model.opt.timestep)

    for _ in range(steps):
        mujoco.mj_forward(sim.model, sim.data)
        if enable_gravity_comp:
            # data.qfrc_bias 精确包含当前构型与速度下的重力矩 + 科氏力矩 G(q) + C(q, dq)dq
            sim.data.qfrc_applied[sim.arm_qvel_indices] = sim.data.qfrc_bias[sim.arm_qvel_indices]
        else:
            sim.data.qfrc_applied[:] = 0.0
        mujoco.mj_step(sim.model, sim.data)

    final_tcp, _ = sim.get_tcp_pose()
    sim.model.actuator_gainprm[:6, 0] = saved_kp
    sim.close()
    return float(initial_tcp[2] - final_tcp[2])


def main() -> None:
    drop_without_comp = simulate_hover_drift(enable_gravity_comp=False)
    drop_with_comp = simulate_hover_drift(enable_gravity_comp=True)

    print("==================================================================")
    print("  [第 4 章] SO-100 机械臂零重力悬浮 (重力前馈补偿) 对比实验")
    print("==================================================================")
    print(f"  关闭重力补偿 1.5s 末端下坠距离 : {drop_without_comp * 1000.0:8.2f} mm (直接砸向桌面!)")
    print(f"  开启重力补偿 1.5s 末端下坠距离 : {abs(drop_with_comp) * 1000.0:8.5f} mm (太空失重级悬浮!)")
    assert drop_without_comp > 0.08 and abs(drop_with_comp) < 1e-4
    print("  [验证通过] 重力前馈力矩 tau_ff = G(q) 完美抵消地球引力！")


if __name__ == "__main__":
    main()
