#!/usr/bin/env python3
"""
第 14 章：System 2 (慢思考高层语义规划与异常监控) + System 1 (快思考底层高频执行) 双系统架构实战
================================================================================
灵感源自 Kahneman《思考，快与慢》以及 Figure Helix / Gemini Robotics / Physical Intelligence 分层架构：
  - **System 2 (`SlowSemanticPlanner`, 5Hz 低频运行)**：
      1. 自然语言任务拆解：将用户复合自然语言指令解析为原子技能序列 (Skill Primitive DAG)；
      2. 视觉+本体异常监控器：在持物抬升与跨桌面搬运阶段，实时监测红木块高度 `cube_z` 以及夹爪与木块的包络距离
         （同时结合 `top_cam` RGB 图像红色像素质心检验）。一旦监测到外力干扰导致木块滑落 (`cube_z < 0.040m`)，
         立刻触发**失败自动回退重规划 (Failure Recovery Re-planning)**！
  - **System 1 (`FastSkillExecutor`, 50Hz 高频运行)**：
      专注于低延迟平滑关节伺服与阻尼最小二乘逆运动学跟踪，接收 System 2 下发的当前原子技能参数并实时输出 6 轴电机指令。

内置高光压力测试：
  在第 1 次抓起红木块升空并移向蓝色托盘的半途中，**仿真器强行模拟外部人为拍落干扰**（瞬间撑开夹爪并给红木块施加向下扰动使其跌落至桌面新位置）！
  观察 System 2 如何毫秒级捕获跌落异常、打印重规划决策日志、指挥 System 1 重新前往新掉落点完成二次抓取并最终入盘！
"""

from __future__ import annotations

import argparse
from enum import Enum
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch12_imitation.scripted_expert_collector import solve_waypoint_ik
from common.mujoco_env import SO100TabletopSim


class SkillType(Enum):
    """System 1 支持的底层高频原子技能原语集。"""

    APPROACH_PREGRASP = "APPROACH_PREGRASP"
    DESCEND_TO_TARGET = "DESCEND_TO_TARGET"
    CLOSE_GRIPPER = "CLOSE_GRIPPER"
    LIFT_TO_SAFE_Z = "LIFT_TO_SAFE_Z"
    MOVE_ABOVE_TRAY = "MOVE_ABOVE_TRAY"
    RELEASE_OBJECT = "RELEASE_OBJECT"
    DONE = "DONE"


@dataclass
class SkillCommand:
    """System 2 下发给 System 1 的结构化技能控制包。"""

    skill: SkillType
    target_xyz: np.ndarray
    gripper_opening: float
    min_hold_steps: int
    pos_tolerance: float = 0.012


def detect_red_pixel_ratio(rgb_image: np.ndarray) -> float:
    """
    轻量纯视觉辅助校验器：统计相机画面中显著偏红像素 (R > 150 且 R > 1.6*G 且 R > 1.6*B) 的占比，
    用于向读者展示视觉模态在 System 2 监控器中的协同作用。
    """
    r = rgb_image[:, :, 0].astype(np.float32)
    g = rgb_image[:, :, 1].astype(np.float32)
    b = rgb_image[:, :, 2].astype(np.float32)
    mask = (r > 150.0) & (r > 1.6 * g) & (r > 1.6 * b)
    return float(np.mean(mask))


class SlowSemanticPlanner:
    """
    System 2 慢思考高层规划器：
      1. 解析自然语言指令生成有序原子技能队列；
      2. 监控每个技能的完成判据 (Post-condition) 推进状态机；
      3. 在搬运途中监控持物丢失异常 (Object Drop Anomaly) 并执行自动回退重规划！
    """

    STANDARD_PICK_PLACE_FLOW = (
        SkillType.APPROACH_PREGRASP,
        SkillType.DESCEND_TO_TARGET,
        SkillType.CLOSE_GRIPPER,
        SkillType.LIFT_TO_SAFE_Z,
        SkillType.MOVE_ABOVE_TRAY,
        SkillType.RELEASE_OBJECT,
        SkillType.DONE,
    )

    def __init__(self, max_replans: int = 3) -> None:
        self.max_replans = max_replans
        self.replan_count = 0
        self.stage_idx = 0
        self.skill_sequence: list[SkillType] = []
        self.event_logs: list[str] = []

    def parse_natural_language_task(self, instruction: str) -> list[SkillType]:
        """解析高层自然语言任务描述，构建原子技能状态图。"""
        text = instruction.lower()
        if ("pick" in text or "grasp" in text) and ("tray" in text or "place" in text):
            self.skill_sequence = list(self.STANDARD_PICK_PLACE_FLOW)
        elif "hover" in text or "approach" in text:
            self.skill_sequence = [SkillType.APPROACH_PREGRASP, SkillType.DONE]
        else:
            self.skill_sequence = list(self.STANDARD_PICK_PLACE_FLOW)

        self.stage_idx = 0
        self.replan_count = 0
        plan_names = " -> ".join(s.value for s in self.skill_sequence)
        msg = f"[System-2 语义解析] 指令: '{instruction}' => 拆解技能链: {plan_names}"
        self.event_logs.append(msg)
        print(msg)
        return self.skill_sequence

    def make_skill_command(self, obs: dict[str, Any]) -> SkillCommand:
        """根据当前激活的技能枚举与实时环境观测，实例化三维目标路点与夹爪动作。"""
        curr_skill = self.skill_sequence[self.stage_idx]
        cube_pos = obs["cube_pos"]
        tray_pos = obs["tray_pos"]

        if curr_skill == SkillType.APPROACH_PREGRASP:
            tgt = np.array([cube_pos[0], cube_pos[1], cube_pos[2] + 0.080], dtype=np.float64)
            return SkillCommand(curr_skill, tgt, gripper_opening=0.025, min_hold_steps=18)

        if curr_skill == SkillType.DESCEND_TO_TARGET:
            tgt = np.array([cube_pos[0], cube_pos[1], max(cube_pos[2] - 0.001, 0.014)], dtype=np.float64)
            return SkillCommand(curr_skill, tgt, gripper_opening=0.025, min_hold_steps=15)

        if curr_skill == SkillType.CLOSE_GRIPPER:
            tcp = obs["tcp_pos"]
            return SkillCommand(curr_skill, tcp.copy(), gripper_opening=0.000, min_hold_steps=14)

        if curr_skill == SkillType.LIFT_TO_SAFE_Z:
            tcp = obs["tcp_pos"]
            tgt = np.array([tcp[0], tcp[1], 0.140], dtype=np.float64)
            return SkillCommand(curr_skill, tgt, gripper_opening=0.000, min_hold_steps=18)

        if curr_skill == SkillType.MOVE_ABOVE_TRAY:
            tgt = np.array([tray_pos[0], tray_pos[1], tray_pos[2] + 0.090], dtype=np.float64)
            return SkillCommand(curr_skill, tgt, gripper_opening=0.000, min_hold_steps=26)

        if curr_skill == SkillType.RELEASE_OBJECT:
            tgt = np.array([tray_pos[0], tray_pos[1], tray_pos[2] + 0.090], dtype=np.float64)
            return SkillCommand(curr_skill, tgt, gripper_opening=0.025, min_hold_steps=16)

        return SkillCommand(SkillType.DONE, obs["tcp_pos"].copy(), gripper_opening=0.025, min_hold_steps=1)

    def monitor_and_advance(
        self,
        obs: dict[str, Any],
        active_cmd: SkillCommand,
        steps_in_current_skill: int,
        global_step: int,
    ) -> tuple[bool, SkillCommand]:
        """
        System 2 核心闭环监控与重规划大脑：
          返回 (changed, next_or_current_command)。
        """
        curr_skill = active_cmd.skill
        if curr_skill == SkillType.DONE:
            return False, active_cmd

        cube_pos = obs["cube_pos"]
        tcp_pos = obs["tcp_pos"]
        cube_tcp_dist = float(np.linalg.norm(cube_pos - tcp_pos))
        wrist_red_ratio = (
            detect_red_pixel_ratio(obs["wrist_rgb"]) if "wrist_rgb" in obs else 0.0
        )

        # ------------------------------------------------------------------
        # 1. 异常检测：在 MOVE_ABOVE_TRAY 搬运途中或 LIFT 末期检查红木块是否意外脱落！
        # ------------------------------------------------------------------
        is_carrying_phase = curr_skill == SkillType.MOVE_ABOVE_TRAY or (
            curr_skill == SkillType.LIFT_TO_SAFE_Z and steps_in_current_skill >= active_cmd.min_hold_steps
        )
        if is_carrying_phase:
            object_dropped = (float(cube_pos[2]) < 0.042) or (cube_tcp_dist > 0.055)
            if object_dropped:
                if self.replan_count >= self.max_replans:
                    err_msg = f"[System-2 告警 @ Step {global_step:03d}] 重规划次数已达上限 ({self.max_replans})！"
                    self.event_logs.append(err_msg)
                    print(err_msg)
                    return False, active_cmd

                self.replan_count += 1
                # 回退状态机指针至第 0 阶段 APPROACH_PREGRASP，对木块掉落后的新坐标重新抓取！
                self.stage_idx = 0
                replan_msg = (
                    f"[System-2 异常捕获与重规划 #{self.replan_count} @ Step {global_step:03d}] "
                    f"检测到持物跌落！(cube_z={cube_pos[2]:.3f}m < 0.042m, TCP间距={cube_tcp_dist:.3f}m, "
                    f"腕部相机红色占比={wrist_red_ratio:.4f}) -> 立即中断 {curr_skill.value}，"
                    f"重新定位木块新坐标 ({cube_pos[0]:.3f}, {cube_pos[1]:.3f}) 并回退至 APPROACH_PREGRASP！"
                )
                self.event_logs.append(replan_msg)
                print(replan_msg)
                return True, self.make_skill_command(obs)

        # ------------------------------------------------------------------
        # 2. 常规子技能后置完成条件检验 (Post-condition Check)
        # ------------------------------------------------------------------
        dist_to_goal = float(np.linalg.norm(tcp_pos - active_cmd.target_xyz))
        if steps_in_current_skill >= active_cmd.min_hold_steps and (
            dist_to_goal <= active_cmd.pos_tolerance
            or curr_skill in (SkillType.CLOSE_GRIPPER, SkillType.RELEASE_OBJECT)
        ):
            prev_name = curr_skill.value
            self.stage_idx = min(self.stage_idx + 1, len(self.skill_sequence) - 1)
            next_cmd = self.make_skill_command(obs)
            trans_msg = (
                f"[System-2 阶段推进 @ Step {global_step:03d}] {prev_name} 完成 -> 切换至 {next_cmd.skill.value}"
            )
            self.event_logs.append(trans_msg)
            print(trans_msg)
            return True, next_cmd

        return False, active_cmd


class FastSkillExecutor:
    """
    System 1 快思考底层 50Hz 执行器：
      将 System 2 下发的目标笛卡尔路点实时解算为 5 轴关节角，并通过一阶指数低通滤波 / 斜率限幅
      生成平滑无跳变的 6 轴伺服控制量（严格遵循 CONVENTIONS.md 防鞭击限速原则！）。
    """

    def __init__(self, max_joint_delta_per_step: float = 0.09) -> None:
        self.max_joint_delta_per_step = max_joint_delta_per_step
        self._cached_goal_q5: np.ndarray | None = None
        self._last_target_xyz: np.ndarray | None = None

    def reset_target_cache(self) -> None:
        self._cached_goal_q5 = None
        self._last_target_xyz = None

    def compute_50hz_action(
        self,
        obs: dict[str, Any],
        cmd: SkillCommand,
    ) -> np.ndarray:
        q_curr = obs["qpos"].copy()
        if (
            self._cached_goal_q5 is None
            or self._last_target_xyz is None
            or float(np.linalg.norm(cmd.target_xyz - self._last_target_xyz)) > 1e-4
        ):
            self._cached_goal_q5 = solve_waypoint_ik(cmd.target_xyz, q_curr)
            self._last_target_xyz = cmd.target_xyz.copy()

        delta_arm = self._cached_goal_q5 - q_curr[:5]
        delta_norm = float(np.linalg.norm(delta_arm, ord=np.inf))
        if delta_norm > self.max_joint_delta_per_step:
            delta_arm = delta_arm * (self.max_joint_delta_per_step / delta_norm)

        q_next_arm = q_curr[:5] + delta_arm
        return np.concatenate([q_next_arm, [cmd.gripper_opening]])


def inject_external_knock_off_perturbation(
    sim: SO100TabletopSim,
    new_offset_xy: tuple[float, float] = (-0.025, 0.030),
) -> np.ndarray:
    """
    模拟半途人为拍落红木块的强外部扰动：
      将刚抬升至半空的红木块打落回桌面附近的偏移新坐标 `(cx + dx, cy + dy, 0.016)`，清零木块动量。
      考验 System 2 是否能实时侦测脱手并指挥机械臂前往新位置重抓！
    """
    curr_cube = sim.get_cube_pos()
    new_x = float(np.clip(curr_cube[0] + new_offset_xy[0], 0.17, 0.25))
    new_y = float(np.clip(curr_cube[1] + new_offset_xy[1], 0.01, 0.10))

    adr = sim.cube_qpos_adr
    sim.data.qpos[adr : adr + 7] = [new_x, new_y, 0.016, 1.0, 0.0, 0.0, 0.0]
    dof_adr = int(sim.model.jnt_dofadr[sim.model.joint("red_cube_joint").id])
    sim.data.qvel[dof_adr : dof_adr + 6] = 0.0
    import mujoco

    mujoco.mj_forward(sim.model, sim.data)
    return sim.get_cube_pos()


def run_dual_system_closed_loop_experiment(
    enable_perturbation: bool = True,
    max_total_steps: int = 260,
    seed: int = 42,
) -> bool:
    """运行完整快慢双系统协同抗扰抓取与重规划实验。"""
    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(enable_cameras=True, image_width=96, image_height=96)

    planner_sys2 = SlowSemanticPlanner(max_replans=2)
    executor_sys1 = FastSkillExecutor(max_joint_delta_per_step=0.085)

    try:
        obs = sim.reset(rng=rng)
        print("=" * 86)
        print(
            f" 第 14 章 System 2 + System 1 快慢双系统闭环实验 (初始红木块位置: "
            f"x={obs['cube_pos'][0]:.3f}, y={obs['cube_pos'][1]:.3f})"
        )
        print("-" * 86)

        planner_sys2.parse_natural_language_task(
            "Pick up the red cube, monitor grasp stability, and place it into the blue tray"
        )
        active_cmd = planner_sys2.make_skill_command(obs)
        steps_in_skill = 0
        perturbation_triggered = False

        # System 2 以 10Hz (每 5 个 System 1 50Hz 步) 唤醒一次执行语义状态监控
        sys2_wakeup_interval = 5

        for step in range(1, max_total_steps + 1):
            # 在第一次进入 MOVE_ABOVE_TRAY 搬运第 6 步时，故意施加外力打落红木块！
            if (
                enable_perturbation
                and (not perturbation_triggered)
                and active_cmd.skill == SkillType.MOVE_ABOVE_TRAY
                and steps_in_skill == 6
            ):
                dropped_pos = inject_external_knock_off_perturbation(sim)
                obs = sim.get_observation()
                perturbation_triggered = True
                print(
                    f"\n>>> [外部强扰动注入 @ Step {step:03d}] 人为将半空中的红木块打落至桌面新位置 "
                    f"({dropped_pos[0]:.3f}, {dropped_pos[1]:.3f}, {dropped_pos[2]:.3f})！ <<<\n"
                )

            # System 1 (50Hz): 每个控制周期高频输出平滑关节伺服指令
            action_q6 = executor_sys1.compute_50hz_action(obs, active_cmd)
            obs = sim.step_position_ctrl(action_q6, n_substeps=10)
            steps_in_skill += 1

            # System 2 (10Hz): 低频慢思考检查阶段完成度与异常重规划
            if step % sys2_wakeup_interval == 0 or steps_in_skill >= active_cmd.min_hold_steps:
                changed, active_cmd = planner_sys2.monitor_and_advance(
                    obs=obs,
                    active_cmd=active_cmd,
                    steps_in_current_skill=steps_in_skill,
                    global_step=step,
                )
                if changed:
                    steps_in_skill = 0
                    executor_sys1.reset_target_cache()
                    if active_cmd.skill == SkillType.DONE:
                        # 额外运行 10 步让释放的木块在重力作用下平稳落入托盘底部
                        for _ in range(10):
                            obs = sim.step_position_ctrl(action_q6, n_substeps=10)
                        break

        final_success = sim.is_cube_in_tray()
        final_cube = sim.get_cube_pos()
        print("-" * 86)
        print(
            f"[实验总结] 总执行步数={step}, 触发异常重规划次数={planner_sys2.replan_count}, "
            f"木块终态坐标=({final_cube[0]:.3f}, {final_cube[1]:.3f}, {final_cube[2]:.3f}), "
            f"最终入盘成功={final_success}"
        )
        print("=" * 86)
        return final_success
    finally:
        sim.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="System 2 + System 1 快慢双系统闭环抗扰重规划实验")
    parser.add_argument("--no-perturb", action="store_true", help="关闭半途打落木块的外部扰动")
    parser.add_argument("--quick", action="store_true", help="快速冒烟运行完整一次打落重抓实验")
    args = parser.parse_args()

    ok = run_dual_system_closed_loop_experiment(
        enable_perturbation=not args.no_perturb,
        max_total_steps=250 if args.quick else 280,
        seed=42,
    )
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
