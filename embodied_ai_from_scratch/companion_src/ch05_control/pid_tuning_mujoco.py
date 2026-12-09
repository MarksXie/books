#!/usr/bin/env python3
"""
第 5 章实操验证 3：在 MuJoCo 物理引擎中对比 PID 抗积分饱和 (Anti-Windup) 与控制频率 (50Hz vs 500Hz) 对稳定性的决定性影响！
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.mujoco_env import SO100TabletopSim


def run_pid_experiment(ctrl_hz: int, enable_anti_windup: bool) -> dict[str, float]:
    sim = SO100TabletopSim(enable_cameras=False)
    sim.reset(home_q=np.zeros(6))

    # 关闭第 2 关节 (shoulder_lift, 受最大重力负载) 内置位置伺服，改由我们手写的离散 PID 直接输出力矩
    j_idx = 1
    qpos_adr = sim.arm_qpos_indices[j_idx]
    qvel_adr = sim.arm_qvel_indices[j_idx]
    sim.model.actuator_gainprm[j_idx, 0] = 0.0
    sim.model.actuator_biasprm[j_idx, 1] = 0.0

    kp, ki, kd = 42.0, 35.0, 2.6
    integral = 0.0
    target_q = 0.80  # 目标俯仰角 0.80 rad

    phys_dt = sim.model.opt.timestep  # 0.002s (500Hz)
    substeps = max(1, int(round((1.0 / ctrl_hz) / phys_dt)))
    ctrl_dt = substeps * phys_dt

    total_ctrl_steps = int(round(2.2 / ctrl_dt))
    block_steps = int(round(0.6 / ctrl_dt))  # 前 0.6s 模拟机械臂被异物卡死在 q=0 处以诱发积分饱和！

    history_q = []
    tau_cmd = 0.0

    for step_k in range(total_ctrl_steps):
        q_curr = float(sim.data.qpos[qpos_adr])
        dq_curr = float(sim.data.qvel[qvel_adr])
        err = target_q - q_curr

        integral += ki * err * ctrl_dt
        if enable_anti_windup:
            integral = float(np.clip(integral, -1.8, 1.8))

        tau_cmd = float(np.clip(kp * err + integral - kd * dq_curr, -5.5, 5.5))

        for _ in range(substeps):
            if step_k < block_steps:
                # 模拟前 0.6 秒关节被障碍物死死挡住动弹不得
                sim.data.qpos[qpos_adr] = 0.0
                sim.data.qvel[qvel_adr] = 0.0
                sim.data.qfrc_applied[qvel_adr] = 0.0
            else:
                sim.data.qfrc_applied[qvel_adr] = tau_cmd
            mujoco.mj_step(sim.model, sim.data)

        history_q.append(float(sim.data.qpos[qpos_adr]))

    sim.close()
    arr = np.array(history_q)
    overshoot = max(0.0, float(np.max(arr) - target_q))
    steady_err = abs(float(arr[-1] - target_q))
    return {"overshoot_rad": overshoot, "steady_err_rad": steady_err}


def main() -> None:
    res_no_aw = run_pid_experiment(ctrl_hz=500, enable_anti_windup=False)
    res_with_aw = run_pid_experiment(ctrl_hz=500, enable_anti_windup=True)
    res_low_hz = run_pid_experiment(ctrl_hz=35, enable_anti_windup=True)

    print("==================================================================")
    print("  [第 5 章] 离散 PID 抗积分饱和与控制频率稳定性对比报告")
    print("==================================================================")
    print(
        f"  1. 500Hz 无抗饱和 (卡住0.6s后释放) : 过冲量 = {res_no_aw['overshoot_rad']*57.3:6.2f} deg, "
        f"稳态误差 = {res_no_aw['steady_err_rad']*57.3:.3f} deg"
    )
    print(
        f"  2. 500Hz 开启抗饱和钳位            : 过冲量 = {res_with_aw['overshoot_rad']*57.3:6.2f} deg, "
        f"稳态误差 = {res_with_aw['steady_err_rad']*57.3:.3f} deg"
    )
    print(
        f"  3. 35Hz  低频控制环                : 过冲量 = {res_low_hz['overshoot_rad']*57.3:6.2f} deg, "
        f"稳态误差 = {res_low_hz['steady_err_rad']*57.3:.3f} deg"
    )
    assert res_with_aw["overshoot_rad"] < res_no_aw["overshoot_rad"]
    print("  [验证通过] 500Hz 高频环 + Anti-Windup 显著消除堵转释放后的暴力过冲！")


if __name__ == "__main__":
    main()
