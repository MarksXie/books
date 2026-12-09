"""
第 9 章：基于白盒 Transformer 的机械臂动作块 (Action Chunking) 序列轨迹预测 (seq_trajectory_pred.py)

核心教学目标（直通第 12 章 ACT 与第 14 章 VLA 动作块预测骨架原理）：
  - 任务定义：输入机械臂过去 T_obs = 8 步带传感器高斯噪声的 5 轴关节观测序列 q_{t-7:t}
    以及目标特征 Token (期望到达的目标关节构型 q_goal)，预测未来 T_pred = 16 步无噪平滑五次多项式关节轨迹！
  - 同时实现并对比两种主流序列生成范式：
    1. 并行动作块预测 (`ActionChunkTransformer`, ACT / VLA 核心范式)：引入 T_pred = 16 个可学习的未来时间步
       查询嵌入 (`action_query_tokens`)，与历史观测 Token + 目标 Token 一并送入双向自注意力编码器，
       **单次前向推理一次性并行解码未来 16 步完整轨迹**，彻底根除单步复合累积误差且推理速度极快！
    2. 自回归逐步预测 (`AutoregressiveTrajectoryTransformer`, GPT 因果范式)：开启 `causal=True` 下三角掩码，
       测试时每预测一步将输出回喂到输入序列末尾滚动 16 次。
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch09_transformer.mini_transformer import SinusoidalPositionalEncoding, TransformerEncoderBlock
from common.kinematics import SO100_JOINT_LIMITS


def generate_quintic_trajectory_dataset(
    num_trajs: int,
    t_obs: int = 8,
    t_pred: int = 16,
    obs_noise_std: float = 0.025,
    seed: int = 42,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    生成 5 轴机械臂最小急动度五次多项式 (Minimum-Jerk Quintic Polynomial) 轨迹数据集：
      s(tau) = 10 * tau^3 - 15 * tau^4 + 6 * tau^5,  tau in [0, 1]
    满足起点与终点的角速度、角加速度均为 0，模拟真实灵巧平滑运动曲线。
    为了考验模型从过去观测推断当前运动相位与初始起点的能力，每条样本在总长 32 步的完整运动曲线上
    随机截取一段连续的 (T_obs + T_pred = 24) 步窗口，并在前 T_obs=8 步历史观测上叠加编码器噪声。

    返回:
      - noisy_obs_seq : (N, T_obs=8, 5)   带噪历史关节角序列 (rad)
      - goal_token_raw: (N, 5)            该条运动的最终目标构型 q_goal (rad)
      - clean_pred_seq: (N, T_pred=16, 5) 待预测的未来 16 步平滑真值轨迹 (rad)
    """
    rng = np.random.default_rng(seed)
    low = SO100_JOINT_LIMITS[:5, 0] * 0.65
    high = SO100_JOINT_LIMITS[:5, 1] * 0.65

    full_steps = t_obs + t_pred + 8  # 32 步总轨迹，允许随机起始相位偏移 0..8
    tau = np.linspace(0.0, 1.0, full_steps, dtype=np.float64)[:, None]  # (32, 1)
    s_curve = 10.0 * (tau**3) - 15.0 * (tau**4) + 6.0 * (tau**5)

    noisy_obs = np.zeros((num_trajs, t_obs, 5), dtype=np.float32)
    goals = np.zeros((num_trajs, 5), dtype=np.float32)
    target_future = np.zeros((num_trajs, t_pred, 5), dtype=np.float32)

    for i in range(num_trajs):
        q_start = rng.uniform(low, high)
        q_goal = rng.uniform(low, high)
        # 叠加轻微正弦协同耦合扰动，使轨迹不止是直线缩放而是真正的弯曲关节空间流形
        via_wave = 0.12 * np.sin(np.pi * tau) * rng.uniform(-1.0, 1.0, size=(1, 5))
        full_q = q_start[None, :] + s_curve * (q_goal - q_start)[None, :] + via_wave

        t0 = int(rng.integers(0, full_steps - (t_obs + t_pred) + 1))
        hist_clean = full_q[t0 : t0 + t_obs]
        fut_clean = full_q[t0 + t_obs : t0 + t_obs + t_pred]

        noisy_obs[i] = (hist_clean + rng.normal(0.0, obs_noise_std, size=hist_clean.shape)).astype(np.float32)
        goals[i] = q_goal.astype(np.float32)
        target_future[i] = fut_clean.astype(np.float32)

    return noisy_obs, goals, target_future


class ActionChunkTransformer(nn.Module):
    """
    并行动作块预测 Transformer (ACT / SmolVLA 动作头微缩原型)：
      输入序列拼接: [8 个历史关节观测 Token] + [1 个目标特征 Token] + [16 个可学习未来动作查询 Token] = 25 个 Token
      经过多层双向自注意力交互后，截取末尾 16 个 Query 位置输出一次性投影为 (B, 16, 5) 关节轨迹块！
    """

    def __init__(
        self,
        joint_dim: int = 5,
        t_obs: int = 8,
        t_pred: int = 16,
        d_model: int = 128,
        num_heads: int = 4,
        num_layers: int = 3,
    ) -> None:
        super().__init__()
        self.t_obs = t_obs
        self.t_pred = t_pred

        self.obs_embed = nn.Linear(joint_dim, d_model)
        self.goal_embed = nn.Linear(joint_dim, d_model)
        self.pos_enc = SinusoidalPositionalEncoding(d_model=d_model, max_len=t_obs + t_pred + 16)

        # 模态类型嵌入：区分 [历史观测 Token]、[目标指令 Token] 与 [未来动作查询 Token]
        self.modality_embed = nn.Embedding(3, d_model)
        self.action_queries = nn.Parameter(torch.randn(1, t_pred, d_model) * 0.02)

        self.blocks = nn.ModuleList(
            [TransformerEncoderBlock(d_model=d_model, num_heads=num_heads) for _ in range(num_layers)]
        )
        self.norm = nn.LayerNorm(d_model)
        self.action_head = nn.Linear(d_model, joint_dim)

    def forward(self, obs_seq: torch.Tensor, goal_q: torch.Tensor) -> torch.Tensor:
        bsz = obs_seq.size(0)
        dev = obs_seq.device

        # 1. 历史观测序列编码: (B, 8, d_model)
        obs_tok = self.pos_enc(self.obs_embed(obs_seq), start_pos=0)
        obs_tok = obs_tok + self.modality_embed(torch.zeros((bsz, self.t_obs), dtype=torch.long, device=dev))

        # 2. 目标特征 Token: (B, 1, d_model)
        goal_tok = self.goal_embed(goal_q).unsqueeze(1)
        goal_tok = goal_tok + self.modality_embed(torch.ones((bsz, 1), dtype=torch.long, device=dev))

        # 3. 未来 T_pred=16 步动作查询 Token: (B, 16, d_model)
        query_tok = self.pos_enc(self.action_queries.expand(bsz, -1, -1), start_pos=self.t_obs)
        query_tok = query_tok + self.modality_embed(torch.full((bsz, self.t_pred), 2, dtype=torch.long, device=dev))

        full_seq = torch.cat([obs_tok, goal_tok, query_tok], dim=1)  # (B, 25, d_model)
        for blk in self.blocks:
            full_seq = blk(full_seq, causal=False)

        decoded_queries = self.norm(full_seq[:, -self.t_pred :, :])
        return self.action_head(decoded_queries)  # (B, 16, 5)


class AutoregressiveTrajectoryTransformer(nn.Module):
    """
    因果自回归轨迹预测器：使用 `causal=True` 下三角掩码，每个位置预测下一时刻关节角。
    训练时采用 Teacher-Forcing 并行计算，推理时逐步循环 16 次自回归生成完整未来序列。
    """

    def __init__(
        self,
        joint_dim: int = 5,
        t_obs: int = 8,
        t_pred: int = 16,
        d_model: int = 128,
        num_heads: int = 4,
        num_layers: int = 3,
    ) -> None:
        super().__init__()
        self.t_obs = t_obs
        self.t_pred = t_pred
        self.goal_embed = nn.Linear(joint_dim, d_model)
        self.joint_embed = nn.Linear(joint_dim, d_model)
        self.pos_enc = SinusoidalPositionalEncoding(d_model=d_model, max_len=t_obs + t_pred + 16)
        self.blocks = nn.ModuleList(
            [TransformerEncoderBlock(d_model=d_model, num_heads=num_heads) for _ in range(num_layers)]
        )
        self.norm = nn.LayerNorm(d_model)
        self.head = nn.Linear(d_model, joint_dim)

    def _forward_tokens(self, goal_q: torch.Tensor, joint_seq: torch.Tensor) -> torch.Tensor:
        # 序列排列: [Goal_Token, q_1, q_2, ..., q_L]，开启因果掩码使任意时刻都能看见首位的 Goal_Token 及历史关节角
        g_tok = self.goal_embed(goal_q).unsqueeze(1)
        j_tok = self.joint_embed(joint_seq)
        seq = self.pos_enc(torch.cat([g_tok, j_tok], dim=1))
        for blk in self.blocks:
            seq = blk(seq, causal=True)
        return self.head(self.norm(seq))

    def forward_teacher_forcing(
        self, obs_seq: torch.Tensor, goal_q: torch.Tensor, target_future: torch.Tensor
    ) -> torch.Tensor:
        # 输入 [q_{1..8}, q^*_{9..23}] 预测下一步 [q_9..q_24]
        inp_joints = torch.cat([obs_seq, target_future[:, :-1, :]], dim=1)  # 长度 8 + 15 = 23
        all_preds = self._forward_tokens(goal_q, inp_joints)  # 长度 1 + 23 = 24
        # 对应 obs_seq 最后一个位置 (索引 t_obs) 开始输出的未来 16 步预测
        return all_preds[:, self.t_obs :, :]

    @torch.no_grad()
    def rollout_autoregressive(self, obs_seq: torch.Tensor, goal_q: torch.Tensor) -> torch.Tensor:
        curr_seq = obs_seq
        preds: list[torch.Tensor] = []
        for _ in range(self.t_pred):
            out = self._forward_tokens(goal_q, curr_seq)
            next_q = out[:, -1:, :]
            preds.append(next_q)
            curr_seq = torch.cat([curr_seq, next_q], dim=1)
        return torch.cat(preds, dim=1)


def compute_smoothness_jerk(traj: torch.Tensor) -> float:
    """计算预测轨迹的三阶差分均方根 (离散急动度 Jerk)，数值越小且越贴近真值说明动作块越丝滑无抖动。"""
    if traj.size(1) < 4:
        return 0.0
    d1 = traj[:, 1:, :] - traj[:, :-1, :]
    d2 = d1[:, 1:, :] - d1[:, :-1, :]
    d3 = d2[:, 1:, :] - d2[:, :-1, :]
    return float(torch.sqrt(torch.mean(d3 * d3)).item())


def main() -> None:
    parser = argparse.ArgumentParser(description="白盒 Transformer 机械臂动作块 (T_obs=8 -> T_pred=16) 序列轨迹预测")
    parser.add_argument("--epochs", type=int, default=40, help="训练轮数")
    parser.add_argument("--num-train", type=int, default=2048, help="训练轨迹条数")
    parser.add_argument("--batch-size", type=int, default=64, help="批大小")
    parser.add_argument("--lr", type=float, default=2e-3, help="学习率")
    parser.add_argument("--quick", action="store_true", help="快速冒烟测试模式")
    args = parser.parse_args()

    epochs = 10 if args.quick else args.epochs
    num_train = 384 if args.quick else args.num_train
    num_val = 96 if args.quick else 256

    torch.manual_seed(42)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

    t_obs, t_pred = 8, 16
    print(f"=== [CH09 机械臂动作块轨迹预测] 设备: {device} | T_obs={t_obs} -> T_pred={t_pred} (5-DoF) ===")
    train_obs, train_goal, train_fut = generate_quintic_trajectory_dataset(num_train, t_obs, t_pred, seed=100)
    val_obs, val_goal, val_fut = generate_quintic_trajectory_dataset(num_val, t_obs, t_pred, seed=200)

    loader = DataLoader(
        TensorDataset(
            torch.from_numpy(train_obs),
            torch.from_numpy(train_goal),
            torch.from_numpy(train_fut),
        ),
        batch_size=args.batch_size,
        shuffle=True,
    )
    v_obs = torch.from_numpy(val_obs).to(device)
    v_goal = torch.from_numpy(val_goal).to(device)
    v_fut = torch.from_numpy(val_fut).to(device)

    parallel_model = ActionChunkTransformer(joint_dim=5, t_obs=t_obs, t_pred=t_pred, d_model=128).to(device)
    ar_model = AutoregressiveTrajectoryTransformer(joint_dim=5, t_obs=t_obs, t_pred=t_pred, d_model=128).to(device)

    opt_par = torch.optim.AdamW(parallel_model.parameters(), lr=args.lr, weight_decay=1e-4)
    opt_ar = torch.optim.AdamW(ar_model.parameters(), lr=args.lr, weight_decay=1e-4)
    mse = nn.MSELoss()

    for ep in range(1, epochs + 1):
        parallel_model.train()
        ar_model.train()
        loss_par_sum, loss_ar_sum = 0.0, 0.0
        for b_obs, b_goal, b_fut in loader:
            b_obs, b_goal, b_fut = b_obs.to(device), b_goal.to(device), b_fut.to(device)

            opt_par.zero_grad(set_to_none=True)
            pred_chunk = parallel_model(b_obs, b_goal)
            # 附加相邻步速度一致性平滑辅助损失，体现动作块整体联合优化的平滑优势
            vel_pred = pred_chunk[:, 1:, :] - pred_chunk[:, :-1, :]
            vel_true = b_fut[:, 1:, :] - b_fut[:, :-1, :]
            loss_p = mse(pred_chunk, b_fut) + 0.25 * mse(vel_pred, vel_true)
            loss_p.backward()
            opt_par.step()

            opt_ar.zero_grad(set_to_none=True)
            pred_tf = ar_model.forward_teacher_forcing(b_obs, b_goal, b_fut)
            loss_a = mse(pred_tf, b_fut)
            loss_a.backward()
            opt_ar.step()

            loss_par_sum += float(loss_p.item()) * b_obs.size(0)
            loss_ar_sum += float(loss_a.item()) * b_obs.size(0)

        if ep == 1 or ep % max(epochs // 4, 1) == 0 or ep == epochs:
            parallel_model.eval()
            with torch.no_grad():
                val_chunk = parallel_model(v_obs, v_goal)
                rmse_deg = float(torch.sqrt(mse(val_chunk, v_fut)).item() * (180.0 / np.pi))
            print(
                f"  Epoch {ep:3d}/{epochs} | 并行动作块 Loss = {loss_par_sum / num_train:.6f} "
                f"(Val RMSE = {rmse_deg:5.2f} deg) | 自回归 TF Loss = {loss_ar_sum / num_train:.6f}"
            )

    # 最终评估：对比并行动作块单次前向 vs. 16 步自回归滚动生成的精度、平滑度与推理耗时
    parallel_model.eval()
    ar_model.eval()
    with torch.no_grad():
        t0 = time.perf_counter()
        pred_par = parallel_model(v_obs, v_goal)
        dt_par_ms = (time.perf_counter() - t0) * 1000.0

        t1 = time.perf_counter()
        pred_ar = ar_model.rollout_autoregressive(v_obs, v_goal)
        dt_ar_ms = (time.perf_counter() - t1) * 1000.0

    rmse_par_rad = float(torch.sqrt(mse(pred_par, v_fut)).item())
    rmse_ar_rad = float(torch.sqrt(mse(pred_ar, v_fut)).item())
    end_err_par_deg = float(torch.linalg.norm(pred_par[:, -1, :] - v_fut[:, -1, :], dim=-1).mean().item() * 180.0 / np.pi)
    end_err_ar_deg = float(torch.linalg.norm(pred_ar[:, -1, :] - v_fut[:, -1, :], dim=-1).mean().item() * 180.0 / np.pi)

    print("\n=== [并行 Action Chunking vs. 逐步自回归 (Autoregressive) 评估对比] ===")
    print(f"  真值五次多项式轨迹离散急动度 (Jerk) : {compute_smoothness_jerk(v_fut):.5f} rad/step^3")
    print(
        f"  1. 并行动作块 (ACT/VLA 范式, 1 次前向) : 整体 RMSE = {rmse_par_rad:.4f} rad ({rmse_par_rad*180/np.pi:.2f} deg) | "
        f"第16步终点误差 = {end_err_par_deg:.2f} deg | Jerk = {compute_smoothness_jerk(pred_par):.5f} | 批量耗时 = {dt_par_ms:.2f} ms"
    )
    print(
        f"  2. 因果自回归 (滚动 16 次自回归生成)   : 整体 RMSE = {rmse_ar_rad:.4f} rad ({rmse_ar_rad*180/np.pi:.2f} deg) | "
        f"第16步终点误差 = {end_err_ar_deg:.2f} deg | Jerk = {compute_smoothness_jerk(pred_ar):.5f} | 批量耗时 = {dt_ar_ms:.2f} ms"
    )


if __name__ == "__main__":
    main()
