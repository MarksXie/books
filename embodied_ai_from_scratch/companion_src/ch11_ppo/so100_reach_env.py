#!/usr/bin/env python3
"""
第 11 章：含 Sim2Real 域随机化的 SO-100 三维空间触达强化学习环境 (SO100ReachEnv)
================================================================================
核心特性：
  1. 标准 `gymnasium.Env` 接口：
     - 观测空间 (16 维 float32)：5 轴关节角 q (rad) + 5 轴角速度 dq (rad/s)
       + 当前末端 TCP 世界坐标 (3, m) + 目标相对误差向量 target - tcp (3, m)
     - 动作空间 (5 维 float32, [-1, 1]^5)：5 轴关节角增量控制 delta_q = action * action_scale
  2. 内置 `enable_domain_rand=True` Sim2Real 域随机化：
     - 每次 `reset()` 随机扰动机械臂各连杆质量 ±15%，关节阻尼 ±25%，并同步更新 MuJoCo 派生惯量常数
     - 观测层注入符合真实磁编码器与运动学标定残差的高斯传感器噪声
     - 控制层引入 1 步动作延迟队列 (1-step Action Delay Queue)，模拟串口/总线通信与伺服机电滞后
  3. 稠密势能引导距离奖励 + 二阶动作平滑惩罚，抑制高频抖振 (Chattering)，保护真机减速器齿轮。
"""

from __future__ import annotations

from collections import deque
import pathlib
import sys
from typing import Any

import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

# 确保可直接从任意工作目录导入 common 公共库
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import SO100_JOINT_LIMITS
from common.mujoco_env import DEFAULT_XML_PATH, SO100TabletopSim


class SO100ReachEnv(gym.Env):
    """SO-100 5 轴臂身末端 TCP 三维目标点触达强化学习环境。"""

    metadata = {"render_modes": ["rgb_array"], "render_fps": 50}

    OBS_DIM = 16
    ACT_DIM = 5

    def __init__(
        self,
        xml_path: str | pathlib.Path = DEFAULT_XML_PATH,
        enable_domain_rand: bool = True,
        action_scale: float = 0.055,
        max_episode_steps: int = 120,
        success_threshold: float = 0.020,
        n_substeps: int = 10,
        render_mode: str | None = None,
    ) -> None:
        super().__init__()
        self.enable_domain_rand = bool(enable_domain_rand)
        self.action_scale = float(action_scale)
        self.max_episode_steps = int(max_episode_steps)
        self.success_threshold = float(success_threshold)
        self.n_substeps = int(n_substeps)
        self.render_mode = render_mode

        self.sim = SO100TabletopSim(
            xml_path=xml_path,
            image_width=128,
            image_height=128,
            enable_cameras=(render_mode == "rgb_array"),
        )

        # 备份标称物理模型参数，用于每次 reset 在标称值附近无漂移地重新采样域随机化扰动
        self._nominal_body_mass = self.sim.model.body_mass.copy()
        self._nominal_dof_damping = self.sim.model.dof_damping.copy()

        # 识别机械臂所属刚体 ID (排除 world=0 以及桌面自由木块/托盘刚体)
        self._arm_body_ids: list[int] = []
        for bid in range(1, self.sim.model.nbody):
            bname = mujoco.mj_id2name(self.sim.model, mujoco.mjtObj.mjOBJ_BODY, bid) or ""
            if "cube" not in bname and "tray" not in bname and "table" not in bname:
                if self._nominal_body_mass[bid] > 1e-6:
                    self._arm_body_ids.append(bid)

        self._arm_low = SO100_JOINT_LIMITS[:5, 0].copy()
        self._arm_high = SO100_JOINT_LIMITS[:5, 1].copy()
        self._fixed_gripper = 0.010

        obs_bound = np.full(self.OBS_DIM, 20.0, dtype=np.float32)
        self.observation_space = spaces.Box(
            low=-obs_bound,
            high=obs_bound,
            shape=(self.OBS_DIM,),
            dtype=np.float32,
        )
        self.action_space = spaces.Box(
            low=-1.0,
            high=1.0,
            shape=(self.ACT_DIM,),
            dtype=np.float32,
        )

        self._rng = np.random.default_rng(42)
        self._target_pos = np.array([0.20, 0.0, 0.14], dtype=np.float64)
        self._cmd_q5 = np.zeros(5, dtype=np.float64)
        self._prev_action = np.zeros(self.ACT_DIM, dtype=np.float64)
        self._action_delay_queue: deque[np.ndarray] = deque(maxlen=2)
        self._prev_dist = 0.0
        self._step_count = 0
        self._last_rand_summary: dict[str, float] = {
            "mass_scale_mean": 1.0,
            "damping_scale_mean": 1.0,
        }

    def _apply_domain_randomization(self) -> None:
        """在每个回合重置时对连杆质量 (±15%) 与关节阻尼 (±25%) 施加有界随机扰动。"""
        self.sim.model.body_mass[:] = self._nominal_body_mass
        self.sim.model.dof_damping[:] = self._nominal_dof_damping

        if not self.enable_domain_rand:
            self._last_rand_summary = {"mass_scale_mean": 1.0, "damping_scale_mean": 1.0}
            return

        if self._arm_body_ids:
            mass_scales = self._rng.uniform(0.85, 1.15, size=len(self._arm_body_ids))
            for idx, bid in enumerate(self._arm_body_ids):
                self.sim.model.body_mass[bid] = self._nominal_body_mass[bid] * mass_scales[idx]
            mass_mean = float(np.mean(mass_scales))
        else:
            mass_mean = 1.0

        damping_scales = self._rng.uniform(0.75, 1.25, size=len(self.sim.arm_qvel_indices))
        for idx, dof_id in enumerate(self.sim.arm_qvel_indices):
            base_damp = max(float(self._nominal_dof_damping[dof_id]), 0.02)
            self.sim.model.dof_damping[dof_id] = base_damp * damping_scales[idx]

        # 重新计算依赖于质量的质心与子树惯量常量
        mujoco.mj_setConst(self.sim.model, self.sim.data)
        self._last_rand_summary = {
            "mass_scale_mean": mass_mean,
            "damping_scale_mean": float(np.mean(damping_scales)),
        }

    def _sample_reachable_target(self) -> np.ndarray:
        """在机械臂前上方无碰撞扇形工作空间内均匀采样三维目标点 (单位: m)。"""
        radius = float(self._rng.uniform(0.14, 0.25))
        azimuth = float(self._rng.uniform(-0.55, 0.55))
        z_height = float(self._rng.uniform(0.07, 0.22))
        tx = radius * np.cos(azimuth)
        ty = radius * np.sin(azimuth)
        return np.array([tx, ty, z_height], dtype=np.float64)

    def _build_obs(self, inject_noise: bool) -> np.ndarray:
        """组装 16 维观测向量：[q(5), dq(5), tcp_pos(3), target_pos - tcp_pos(3)]。"""
        q5 = self.sim.get_joint_pos6()[:5].copy()
        dq5 = self.sim.get_joint_vel6()[:5].copy()
        tcp_pos, _ = self.sim.get_tcp_pose()

        if inject_noise and self.enable_domain_rand:
            q5 += self._rng.normal(0.0, 0.0025, size=5)
            dq5 += self._rng.normal(0.0, 0.015, size=5)
            tcp_pos = tcp_pos + self._rng.normal(0.0, 0.0012, size=3)

        rel_err = self._target_pos - tcp_pos
        obs = np.concatenate([q5, dq5, tcp_pos, rel_err]).astype(np.float32)
        return obs

    def reset(
        self,
        *,
        seed: int | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[np.ndarray, dict[str, Any]]:
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng(seed)

        self._apply_domain_randomization()

        # 初始姿态加入微小随机扰动，避免策略过拟合单一固定起点
        base_home = np.array([0.0, 0.35, 0.90, 0.45, 0.0, self._fixed_gripper], dtype=np.float64)
        if self.enable_domain_rand:
            base_home[:5] += self._rng.uniform(-0.06, 0.06, size=5)
            base_home[:5] = np.clip(base_home[:5], self._arm_low, self._arm_high)

        # 将桌面红木块移到角落不干扰纯空间触达训练
        self.sim.reset(rng=self._rng, cube_xy=(0.25, -0.14), home_q=base_home)

        if options is not None and "target_pos" in options:
            self._target_pos = np.asarray(options["target_pos"], dtype=np.float64).reshape(3).copy()
        else:
            self._target_pos = self._sample_reachable_target()

        self._cmd_q5 = base_home[:5].copy()
        self._prev_action = np.zeros(self.ACT_DIM, dtype=np.float64)
        self._action_delay_queue.clear()
        self._action_delay_queue.append(np.zeros(self.ACT_DIM, dtype=np.float64))
        self._step_count = 0

        tcp_pos, _ = self.sim.get_tcp_pose()
        self._prev_dist = float(np.linalg.norm(self._target_pos - tcp_pos))

        obs = self._build_obs(inject_noise=True)
        info: dict[str, Any] = {
            "target_pos": self._target_pos.copy(),
            "tcp_pos": tcp_pos.copy(),
            "distance": self._prev_dist,
            "is_success": bool(self._prev_dist < self.success_threshold),
            **self._last_rand_summary,
        }
        return obs, info

    def step(
        self, action: np.ndarray
    ) -> tuple[np.ndarray, float, bool, bool, dict[str, Any]]:
        raw_act = np.asarray(action, dtype=np.float64).reshape(self.ACT_DIM)
        clipped_act = np.clip(raw_act, -1.0, 1.0)

        # 1 步动作延迟队列：模拟嵌入式串口下发与执行器机电响应滞后
        if self.enable_domain_rand:
            exec_act = self._action_delay_queue[0].copy()
            self._action_delay_queue.append(clipped_act.copy())
        else:
            exec_act = clipped_act.copy()

        delta_q = exec_act * self.action_scale
        self._cmd_q5 = np.clip(self._cmd_q5 + delta_q, self._arm_low, self._arm_high)
        target_q6 = np.concatenate([self._cmd_q5, [self._fixed_gripper]])

        self.sim.step_position_ctrl(target_q6, n_substeps=self.n_substeps)
        self._step_count += 1

        tcp_pos, _ = self.sim.get_tcp_pose()
        dist = float(np.linalg.norm(self._target_pos - tcp_pos))
        is_success = bool(dist < self.success_threshold)

        # 奖励设计：势能差分推进项 + 稠密欧氏距离惩罚 + 毫米级精细吸附奖励 - 动作幅值与抖动惩罚
        progress_reward = 18.0 * (self._prev_dist - dist)
        dist_penalty = -2.5 * dist
        precision_bonus = 0.6 * float(np.exp(-25.0 * dist))
        ctrl_cost = -0.015 * float(np.sum(np.square(clipped_act)))
        jerk_cost = -0.035 * float(np.sum(np.square(clipped_act - self._prev_action)))
        success_bonus = 2.0 if is_success else 0.0

        reward = float(
            progress_reward + dist_penalty + precision_bonus + ctrl_cost + jerk_cost + success_bonus
        )

        self._prev_dist = dist
        self._prev_action = clipped_act.copy()

        terminated = False
        truncated = bool(self._step_count >= self.max_episode_steps)

        obs = self._build_obs(inject_noise=True)
        info: dict[str, Any] = {
            "target_pos": self._target_pos.copy(),
            "tcp_pos": tcp_pos.copy(),
            "distance": dist,
            "is_success": is_success,
            "executed_delta_q": delta_q.copy(),
            "target_q5": self._cmd_q5.copy(),
        }
        return obs, reward, terminated, truncated, info

    def render(self) -> np.ndarray | None:
        if self.render_mode == "rgb_array":
            return self.sim.render_camera("top_cam")
        return None

    def close(self) -> None:
        self.sim.close()


def _smoke_test() -> None:
    env = SO100ReachEnv(enable_domain_rand=True, max_episode_steps=40)
    obs, info = env.reset(seed=2026)
    assert obs.shape == (SO100ReachEnv.OBS_DIM,), f"观测维度异常: {obs.shape}"
    total_reward = 0.0
    for _ in range(25):
        # 使用简单的比例反馈朝目标近似微调验证环境步进闭环
        act = env.action_space.sample()
        obs, rew, term, trunc, info = env.step(act)
        total_reward += rew
        if term or trunc:
            break
    env.close()
    print(
        f"[SO100ReachEnv 自检通过] obs_dim={obs.shape[0]}, "
        f"mass_scale={info.get('mass_scale_mean', 1.0):.3f}, "
        f"final_dist={info['distance']*1000:.1f} mm, accum_reward={total_reward:.2f}"
    )


if __name__ == "__main__":
    _smoke_test()
