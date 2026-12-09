#!/usr/bin/env python3
"""
全书工具箱：多随机种子具身策略定量基准评测器 (benchmark_evaluator.py)
================================================================================
为什么不能只看训练 Loss？
  在具身操作中，验证集 MSE Loss 下降 50% 完全可能对应真机抓取成功率 0%（共变量偏移与高频抖振撞飞物体）！
  本工具在多组独立随机种子 (Multi-Seed) 下对任意控制策略做标准闭环评测，统一输出三大工业核心指标：
    1. 操作成功率：
       - `Lift Success (%)`  : 成功将桌面红木块抓起抬离桌面 > 5.5cm 的比例
       - `Place Success (%)` : 成功将红木块平稳放入蓝色收纳托盘内部的比例
    2. 关节轨迹平滑度 (`Mean Squared Jerk`, rad^2/s^6)：
       - 对实际执行的臂身 5 轴关节轨迹 q(t) 计算三阶时间导数均方值 E[||d^3 q / dt^3||^2]，
         定量刻画策略是否存在损伤减速器齿轮的“高频神经质抽搐”！
    3. 实时性 (`Inference Latency`, ms)：
       - 统计策略单次决策平均耗时与 P95 尾部延迟，评估是否满足 30Hz (33.3ms) / 50Hz (20.0ms) 实时预算。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
import json
import pathlib
import sys
import time
from typing import Callable

import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from ch12_imitation.scripted_expert_collector import (
    build_six_stage_plan,
    cosine_interpolate,
    solve_waypoint_ik,
)
from common.mujoco_env import SO100TabletopSim


@dataclass
class SeedBenchmarkResult:
    """单个随机种子下的聚合评测结果。"""

    seed: int
    episodes: int
    lift_success_pct: float
    place_success_pct: float
    mean_squared_jerk: float
    mean_latency_ms: float
    p95_latency_ms: float


class ScriptedExpertPolicyAdapter:
    """将第 12 章 6 阶段余弦插值 DLS-IK 专家封装为逐步在线推理接口 `act(obs_dict) -> q6`。"""

    def __init__(self, action_noise_std: float = 0.0, seed: int = 0) -> None:
        self.action_noise_std = float(action_noise_std)
        self._rng = np.random.default_rng(seed)
        self._plan_queue: list[np.ndarray] = []

    def reset(self, init_obs: dict[str, np.ndarray]) -> None:
        self._plan_queue.clear()
        cube_pos = init_obs["cube_pos"].copy()
        tray_pos = init_obs["tray_pos"].copy()
        q_curr6 = init_obs["qpos"].copy()

        for stage in build_six_stage_plan(cube_pos, tray_pos):
            q_arm_sol = solve_waypoint_ik(stage.target_xyz, q_curr6)
            q_target6 = np.concatenate([q_arm_sol, [stage.gripper_opening]])
            segment = cosine_interpolate(q_curr6, q_target6, stage.num_steps)
            for row in segment:
                cmd = row.copy()
                if self.action_noise_std > 0.0:
                    cmd[:5] += self._rng.normal(0.0, self.action_noise_std, size=5)
                self._plan_queue.append(cmd)
            q_curr6 = q_target6

    def __call__(self, obs: dict[str, np.ndarray]) -> np.ndarray:
        if self._plan_queue:
            return self._plan_queue.pop(0)
        return obs["qpos"].copy()


class OnnxReachOrGraspPolicyAdapter:
    """使用 ONNX Runtime 评估导出的 `.onnx` 策略网络实时延迟与轨迹平滑度。"""

    def __init__(self, onnx_path: pathlib.Path) -> None:
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
        self.input_name = self.sess.get_inputs()[0].name
        self.input_dim = int(self.sess.get_inputs()[0].shape[-1])
        self._cmd_q6 = np.zeros(6, dtype=np.float64)

    def reset(self, init_obs: dict[str, np.ndarray]) -> None:
        self._cmd_q6 = init_obs["qpos"].copy()

    def __call__(self, obs: dict[str, np.ndarray]) -> np.ndarray:
        q5 = obs["qpos"][:5]
        dq5 = obs["qvel"][:5]
        tcp = obs["tcp_pos"]
        err = obs["cube_pos"] - tcp
        raw_feat = np.concatenate([q5, dq5, tcp, err]).astype(np.float32)
        if raw_feat.shape[0] < self.input_dim:
            raw_feat = np.pad(raw_feat, (0, self.input_dim - raw_feat.shape[0]))
        else:
            raw_feat = raw_feat[: self.input_dim]

        out = self.sess.run(None, {self.input_name: raw_feat[None, :]})[0].ravel()
        if out.shape[0] == 5:
            self._cmd_q6[:5] += 0.045 * np.clip(out, -1.0, 1.0)
        else:
            self._cmd_q6[:6] = out[:6]
        return self._cmd_q6.copy()


def compute_mean_squared_jerk(q_traj: np.ndarray, dt: float = 0.02) -> float:
    """
    计算关节角轨迹 (T, 5) 的均方加加速度 (Mean Squared Jerk, 单位: rad^2 / s^6)：
      jerk_t = (q_{t+3} - 3*q_{t+2} + 3*q_{t+1} - q_t) / dt^3
    """
    if q_traj.shape[0] < 4:
        return 0.0
    third_diff = (
        q_traj[3:] - 3.0 * q_traj[2:-1] + 3.0 * q_traj[1:-2] - q_traj[:-3]
    ) / (dt ** 3)
    squared_norms = np.sum(np.square(third_diff), axis=-1)
    return float(np.mean(squared_norms))


def evaluate_single_seed(
    policy_factory: Callable[[int], ScriptedExpertPolicyAdapter | OnnxReachOrGraspPolicyAdapter],
    seed: int,
    episodes_per_seed: int,
    max_steps: int = 115,
    control_dt: float = 0.02,
) -> SeedBenchmarkResult:
    """在固定随机种子下连续运行 `episodes_per_seed` 个独立桌面抓取回合。"""
    rng = np.random.default_rng(seed)
    sim = SO100TabletopSim(enable_cameras=False)
    policy = policy_factory(seed)

    lift_flags: list[float] = []
    place_flags: list[float] = []
    ep_jerks: list[float] = []
    latencies_ms: list[float] = []

    try:
        for _ in range(episodes_per_seed):
            obs = sim.reset(rng=rng)
            policy.reset(obs)

            ever_lifted = False
            arm_q_history: list[np.ndarray] = [obs["qpos"][:5].copy()]

            for _ in range(max_steps):
                t0 = time.perf_counter()
                action_q6 = policy(obs)
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)

                obs = sim.step_position_ctrl(action_q6, n_substeps=10)
                arm_q_history.append(obs["qpos"][:5].copy())
                if sim.is_cube_lifted():
                    ever_lifted = True

            placed = sim.is_cube_in_tray()
            lift_flags.append(1.0 if ever_lifted else 0.0)
            place_flags.append(1.0 if placed else 0.0)
            ep_jerks.append(compute_mean_squared_jerk(np.stack(arm_q_history, axis=0), dt=control_dt))
    finally:
        sim.close()

    return SeedBenchmarkResult(
        seed=seed,
        episodes=episodes_per_seed,
        lift_success_pct=float(np.mean(lift_flags) * 100.0),
        place_success_pct=float(np.mean(place_flags) * 100.0),
        mean_squared_jerk=float(np.mean(ep_jerks)),
        mean_latency_ms=float(np.mean(latencies_ms)),
        p95_latency_ms=float(np.percentile(latencies_ms, 95)),
    )


def run_multi_seed_benchmark(
    policy_name: str,
    seeds: list[int],
    episodes_per_seed: int,
    onnx_path: str | None = None,
    output_json: str | None = None,
) -> dict[str, object]:
    if policy_name == "scripted_expert":
        factory = lambda s: ScriptedExpertPolicyAdapter(action_noise_std=0.0, seed=s)
    elif policy_name == "noisy_unfiltered":
        factory = lambda s: ScriptedExpertPolicyAdapter(action_noise_std=0.018, seed=s)
    elif policy_name == "onnx":
        if not onnx_path or not pathlib.Path(onnx_path).is_file():
            raise FileNotFoundError(f"使用 --policy onnx 时必须提供有效的 --onnx-path: {onnx_path}")
        factory = lambda _s: OnnxReachOrGraspPolicyAdapter(pathlib.Path(onnx_path))
    else:
        raise ValueError(f"未知的评测策略类型: {policy_name}")

    seed_results: list[SeedBenchmarkResult] = []
    for s in seeds:
        res = evaluate_single_seed(factory, seed=s, episodes_per_seed=episodes_per_seed)
        seed_results.append(res)

    lifts = [r.lift_success_pct for r in seed_results]
    places = [r.place_success_pct for r in seed_results]
    jerks = [r.mean_squared_jerk for r in seed_results]
    lats = [r.mean_latency_ms for r in seed_results]

    summary = {
        "policy": policy_name,
        "num_seeds": len(seeds),
        "episodes_per_seed": episodes_per_seed,
        "lift_success_mean_pct": float(np.mean(lifts)),
        "lift_success_std_pct": float(np.std(lifts)),
        "place_success_mean_pct": float(np.mean(places)),
        "place_success_std_pct": float(np.std(places)),
        "mean_squared_jerk": float(np.mean(jerks)),
        "inference_latency_mean_ms": float(np.mean(lats)),
        "inference_latency_p95_ms": float(np.mean([r.p95_latency_ms for r in seed_results])),
        "per_seed": [asdict(r) for r in seed_results],
    }

    print(f"\n=== SO-100 多随机种子定量基准评测报告 (Policy: {policy_name}) ===")
    print("| Seed | Episodes | Lift Success (%) | Place Success (%) | Mean Sq. Jerk (rad²/s⁶) | Latency Mean / P95 (ms) |")
    print("| :---: | :---: | :---: | :---: | :---: | :---: |")
    for r in seed_results:
        print(
            f"| {r.seed} | {r.episodes} | {r.lift_success_pct:6.1f}% | {r.place_success_pct:6.1f}% | "
            f"{r.mean_squared_jerk:12.2f} | {r.mean_latency_ms:.3f} / {r.p95_latency_ms:.3f} |"
        )
    print(
        f"| **Mean±Std** | **{len(seeds)*episodes_per_seed}** | "
        f"**{summary['lift_success_mean_pct']:.1f}±{summary['lift_success_std_pct']:.1f}%** | "
        f"**{summary['place_success_mean_pct']:.1f}±{summary['place_success_std_pct']:.1f}%** | "
        f"**{summary['mean_squared_jerk']:.2f}** | "
        f"**{summary['inference_latency_mean_ms']:.3f} / {summary['inference_latency_p95_ms']:.3f}** |\n"
    )

    if output_json:
        out_p = pathlib.Path(output_json)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"[Benchmark] JSON 报告已保存至: {out_p}")

    return summary


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 多随机种子成功率、平滑度 (Jerk) 与推理耗时定量评测器")
    parser.add_argument(
        "--policy",
        type=str,
        default="scripted_expert",
        choices=["scripted_expert", "noisy_unfiltered", "onnx"],
        help="待评测策略类型 (默认: scripted_expert)",
    )
    parser.add_argument("--seeds", type=int, nargs="+", default=[101, 202, 303], help="随机种子列表")
    parser.add_argument("--episodes", type=int, default=5, help="每个随机种子运行的评测回合数")
    parser.add_argument("--onnx-path", type=str, default=None, help="当 --policy onnx 时指定 .onnx 模型路径")
    parser.add_argument("--output-json", type=str, default=None, help="可选：导出评测 JSON 摘要路径")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式 (2 个种子 x 2 回合)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    seeds = [101, 202] if args.quick else list(args.seeds)
    eps = 2 if args.quick else args.episodes
    run_multi_seed_benchmark(
        policy_name=args.policy,
        seeds=seeds,
        episodes_per_seed=eps,
        onnx_path=args.onnx_path,
        output_json=args.output_json,
    )


if __name__ == "__main__":
    main()
