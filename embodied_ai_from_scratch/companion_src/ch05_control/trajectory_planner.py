#!/usr/bin/env python3
"""
第 5 章白盒实现 1：平滑关节轨迹规划器 —— 梯形速度曲线 (Trapezoidal Velocity) 与五次多项式 (Quintic Polynomial)
为什么不能把目标关节角一步直接扔给电机？因为阶跃信号在 t=0 处一阶导数（速度）和二阶导数（加速度）为狄拉克无穷大脉冲，
会直接激发机械臂连杆柔性谐振并打坏舵机减速齿轮！
五次多项式 q(t) = a0 + a1*t + a2*t^2 + a3*t^3 + a4*t^4 + a5*t^5 利用 6 个边界条件严格保证起点与终点的
位置、速度、加速度全部连续归零！
"""

from __future__ import annotations

import math
import numpy as np


def quintic_polynomial_trajectory(
    q_start: np.ndarray,
    q_end: np.ndarray,
    duration: float,
    dt: float = 0.002,
    v_start: np.ndarray | None = None,
    v_end: np.ndarray | None = None,
    a_start: np.ndarray | None = None,
    a_end: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    生成多维关节空间五次多项式轨迹。
    返回: (times (T,), pos (T, D), vel (T, D), acc (T, D))
    闭式系数推导 (令归一化时间 s = t / T in [0, 1]，静止起停 v=0, a=0 时即为经典的 10*s^3 - 15*s^4 + 6*s^5):
      通用边界线性方程组解析解如下。
    """
    q0 = np.atleast_1d(np.asarray(q_start, dtype=np.float64))
    q1 = np.atleast_1d(np.asarray(q_end, dtype=np.float64))
    dim = q0.shape[0]
    v0 = np.zeros(dim) if v_start is None else np.asarray(v_start, dtype=np.float64)
    v1 = np.zeros(dim) if v_end is None else np.asarray(v_end, dtype=np.float64)
    ac0 = np.zeros(dim) if a_start is None else np.asarray(a_start, dtype=np.float64)
    ac1 = np.zeros(dim) if a_end is None else np.asarray(a_end, dtype=np.float64)

    T = max(float(duration), 1e-4)
    T2, T3, T4, T5 = T**2, T**3, T**4, T**5

    a0 = q0
    a1 = v0
    a2 = 0.5 * ac0
    dq = q1 - q0 - v0 * T - 0.5 * ac0 * T2
    dv = v1 - v0 - ac0 * T
    da = ac1 - ac0

    a3 = (10.0 * dq - 4.0 * dv * T + 0.5 * da * T2) / T3
    a4 = (-15.0 * dq + 7.0 * dv * T - 1.0 * da * T2) / T4
    a5 = (6.0 * dq - 3.0 * dv * T + 0.5 * da * T2) / T5

    num_steps = int(round(T / dt)) + 1
    times = np.linspace(0.0, T, num_steps, dtype=np.float64)
    t = times[:, None]

    pos = a0 + a1 * t + a2 * (t**2) + a3 * (t**3) + a4 * (t**4) + a5 * (t**5)
    vel = a1 + 2.0 * a2 * t + 3.0 * a3 * (t**2) + 4.0 * a4 * (t**3) + 5.0 * a5 * (t**4)
    acc = 2.0 * a2 + 6.0 * a3 * t + 12.0 * a4 * (t**2) + 20.0 * a5 * (t**3)
    return times, pos, vel, acc


def trapezoidal_velocity_profile(
    q_start: float,
    q_end: float,
    v_max: float,
    a_max: float,
    dt: float = 0.002,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    一维梯形速度曲线生成器（当总位移不足以加速到 v_max 时自动退化为对称三角形速度曲线）。
    返回: (times, pos, vel, acc)
    """
    dist = abs(q_end - q_start)
    sign = 1.0 if q_end >= q_start else -1.0
    if dist < 1e-9:
        return np.zeros(1), np.array([q_start]), np.zeros(1), np.zeros(1)

    t_acc = v_max / a_max
    d_acc = 0.5 * a_max * (t_acc**2)

    if 2.0 * d_acc >= dist:
        # 三角形速度剖面 (未达最大速度即开始减速)
        t_acc = math.sqrt(dist / a_max)
        t_flat = 0.0
        v_peak = a_max * t_acc
    else:
        d_flat = dist - 2.0 * d_acc
        t_flat = d_flat / v_max
        v_peak = v_max

    total_t = 2.0 * t_acc + t_flat
    times = np.linspace(0.0, total_t, int(round(total_t / dt)) + 1)
    pos = np.zeros_like(times)
    vel = np.zeros_like(times)
    acc = np.zeros_like(times)

    for i, ti in enumerate(times):
        if ti <= t_acc:
            s = 0.5 * a_max * (ti**2)
            v = a_max * ti
            a = a_max
        elif ti <= t_acc + t_flat:
            dt_f = ti - t_acc
            s = 0.5 * a_max * (t_acc**2) + v_peak * dt_f
            v = v_peak
            a = 0.0
        else:
            dt_rem = total_t - ti
            s = dist - 0.5 * a_max * (dt_rem**2)
            v = a_max * dt_rem
            a = -a_max
        pos[i] = q_start + sign * s
        vel[i] = sign * v
        acc[i] = sign * a
    return times, pos, vel, acc


def main() -> None:
    q0 = np.array([0.0, 0.2, -0.5, 0.1, 0.0])
    q1 = np.array([1.2, 0.9, 0.6, -0.4, 1.5])
    times, pos, vel, acc = quintic_polynomial_trajectory(q0, q1, duration=1.5, dt=0.002)

    t_trap, p_trap, v_trap, _ = trapezoidal_velocity_profile(0.0, 1.2, v_max=1.0, a_max=2.5)

    print("==================================================================")
    print("  [第 5 章] 五次多项式与梯形速度曲线边界连续性检验")
    print("==================================================================")
    print(f"  五次多项式采样点数 (500Hz, 1.5s) : {len(times)}")
    print(f"  起点位置/速度/加速度最大残差     : {max(np.max(np.abs(pos[0]-q0)), np.max(np.abs(vel[0])), np.max(np.abs(acc[0]))):.2e}")
    print(f"  终点位置/速度/加速度最大残差     : {max(np.max(np.abs(pos[-1]-q1)), np.max(np.abs(vel[-1])), np.max(np.abs(acc[-1]))):.2e}")
    print(f"  梯形剖面总耗时 / 峰值速度        : {t_trap[-1]:.3f} s / {np.max(v_trap):.3f} rad/s (终点误差={abs(p_trap[-1]-1.2):.2e})")
    assert np.allclose(pos[-1], q1, atol=1e-12) and np.allclose(vel[-1], 0.0, atol=1e-12)
    print("  [验证通过] 边界零冲击平滑条件 100% 满足！")


if __name__ == "__main__":
    main()
