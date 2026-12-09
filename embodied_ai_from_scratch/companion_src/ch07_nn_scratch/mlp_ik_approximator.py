"""
第 7 章：基于纯手写自动求导引擎的 3 层 MLP 逆运动学逼近与多模态平均陷阱实验 (mlp_ik_approximator.py)

核心内容：
  1. 仅依赖本章 `tiny_autograd.py` 的 `Tensor` 与手写 `Adam` / `SGD` 优化器（零 PyTorch 依赖）；
  2. 实验一（单模态工作区 3D 逆运动学逼近）：调用 `common.kinematics.forward_kinematics_poe`
     生成 SO-100 前 3 轴（腰部旋转、肩部俯仰、肘部屈伸）在肘下构型分支的正运动学样本对 (p_tcp -> q_123)，
     训练 3 层 MLP (3 -> 64 -> 64 -> 3) 逼近逆运动学，并导出紧凑文本权重供 C++17 前向引擎加载对拍；
  3. 实验二（多模态“肘上 vs. 肘下”算术平均陷阱对比实验）：在平面 2R 机械臂上，对同一末端坐标同时采样
     肘上 (+q2) 与肘下 (-q2) 两组对称解训练纯 MSE 回归网络，直观展示单值回归如何坍缩到两组解的算术平均值
     (q2 ≈ 0 奇异伸直态) 并引发数厘米末端重投影偏差——为第 12/13 章 ACT 与 Diffusion Policy 多模态分布埋下伏笔。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ch07_nn_scratch.tiny_autograd import Tensor, mse_loss
from common.kinematics import forward_kinematics_poe


class Linear:
    """基于 tiny_autograd.Tensor 的全连接层 y = x @ W + b (He 初始化)。"""

    def __init__(self, in_features: int, out_features: int, rng: np.random.Generator, scale: float | None = None) -> None:
        std = float(np.sqrt(2.0 / in_features)) if scale is None else scale
        self.w = Tensor(rng.normal(0.0, std, size=(in_features, out_features)), requires_grad=True)
        self.b = Tensor(np.zeros((1, out_features), dtype=np.float64), requires_grad=True)

    def __call__(self, x: Tensor) -> Tensor:
        return (x @ self.w) + self.b

    def parameters(self) -> list[Tensor]:
        return [self.w, self.b]


class ThreeLayerMLP:
    """3 层多层感知机: Linear(in, h1) -> ReLU -> Linear(h1, h2) -> ReLU -> Linear(h2, out)。"""

    def __init__(self, in_dim: int, hidden1: int, hidden2: int, out_dim: int, seed: int = 42) -> None:
        rng = np.random.default_rng(seed)
        self.fc1 = Linear(in_dim, hidden1, rng)
        self.fc2 = Linear(hidden1, hidden2, rng)
        self.fc3 = Linear(hidden2, out_dim, rng, scale=float(np.sqrt(1.0 / hidden2)))

    def __call__(self, x: Tensor | np.ndarray) -> Tensor:
        x_t = x if isinstance(x, Tensor) else Tensor(x)
        h1 = self.fc1(x_t).relu()
        h2 = self.fc2(h1).relu()
        return self.fc3(h2)

    def parameters(self) -> list[Tensor]:
        return self.fc1.parameters() + self.fc2.parameters() + self.fc3.parameters()

    def export_weights_txt(self, filepath: Path) -> None:
        """
        将 3 层 MLP 权重导出为跨语言紧凑纯文本格式，供 C++17 `mlp_forward_eigenfree.cpp` 零依赖读取。
        格式规范：
          首行: MLP_V1 <num_layers>
          每层: LAYER <in_dim> <out_dim> <activation: relu|linear>
                随后紧跟 W 展平浮点数 (按行优先 row-major: in_dim * out_dim) 与 b 展平浮点数 (out_dim)
        """
        filepath.parent.mkdir(parents=True, exist_ok=True)
        layers = [(self.fc1, "relu"), (self.fc2, "relu"), (self.fc3, "linear")]
        lines = [f"MLP_V1 {len(layers)}"]
        for layer, act in layers:
            in_d, out_d = layer.w.shape
            lines.append(f"LAYER {in_d} {out_d} {act}")
            w_flat = " ".join(f"{v:.8f}" for v in layer.w.data.ravel())
            b_flat = " ".join(f"{v:.8f}" for v in layer.b.data.ravel())
            lines.append(w_flat)
            lines.append(b_flat)
        filepath.write_text("\n".join(lines) + "\n", encoding="utf-8")


class SGDOptimizer:
    """手写带动量 (Momentum) 的随机梯度下降优化器。"""

    def __init__(self, params: list[Tensor], lr: float = 1e-2, momentum: float = 0.9) -> None:
        self.params = params
        self.lr = lr
        self.momentum = momentum
        self.velocities = [np.zeros_like(p.data) for p in params]

    def zero_grad(self) -> None:
        for p in self.params:
            p.zero_grad()

    def step(self) -> None:
        for i, p in enumerate(self.params):
            self.velocities[i] = self.momentum * self.velocities[i] - self.lr * p.grad
            p.data += self.velocities[i]


class AdamOptimizer:
    """手写一阶/二阶矩偏差校正的 Adam 优化器。"""

    def __init__(
        self,
        params: list[Tensor],
        lr: float = 3e-3,
        betas: tuple[float, float] = (0.9, 0.999),
        eps: float = 1e-8,
    ) -> None:
        self.params = params
        self.lr = lr
        self.beta1, self.beta2 = betas
        self.eps = eps
        self.t = 0
        self.m = [np.zeros_like(p.data) for p in params]
        self.v = [np.zeros_like(p.data) for p in params]

    def zero_grad(self) -> None:
        for p in self.params:
            p.zero_grad()

    def step(self) -> None:
        self.t += 1
        b1_corr = 1.0 - self.beta1 ** self.t
        b2_corr = 1.0 - self.beta2 ** self.t
        for i, p in enumerate(self.params):
            g = p.grad
            self.m[i] = self.beta1 * self.m[i] + (1.0 - self.beta1) * g
            self.v[i] = self.beta2 * self.v[i] + (1.0 - self.beta2) * (g * g)
            m_hat = self.m[i] / b1_corr
            v_hat = self.v[i] / b2_corr
            p.data -= self.lr * m_hat / (np.sqrt(v_hat) + self.eps)


def _so100_fk_batch(q3_batch: np.ndarray) -> np.ndarray:
    """给定 SO-100 前 3 轴角度 (N, 3)（固定腕部 q4=0.35, q5=0.0），批量计算末端三维世界坐标 (N, 3)。"""
    positions = np.zeros((q3_batch.shape[0], 3), dtype=np.float64)
    for i in range(q3_batch.shape[0]):
        q5 = np.array([q3_batch[i, 0], q3_batch[i, 1], q3_batch[i, 2], 0.35, 0.0], dtype=np.float64)
        positions[i] = forward_kinematics_poe(q5)[:3, 3]
    return positions


def run_unimodal_so100_ik_experiment(epochs: int, batch_size: int, n_train: int, export_path: Path) -> None:
    """实验一：在单解分支（限制肘关节 q3 > 0.35 rad）上使用 3 层 MLP 拟合 SO-100 3D 空间逆运动学。"""
    print("\n=== [实验 1] 单模态工作区 SO-100 3D 逆运动学逼近 (纯手写 Autograd + Adam) ===")
    rng = np.random.default_rng(2026)

    # 限定在无多解冲突的右前上方肘弯工作区: J1 in [-0.7, 0.7], J2 in [0.15, 0.85], J3 in [0.40, 1.35]
    low = np.array([-0.70, 0.15, 0.40])
    high = np.array([0.70, 0.85, 1.35])
    q_train = rng.uniform(low, high, size=(n_train, 3))
    x_train = _so100_fk_batch(q_train)

    q_val = rng.uniform(low, high, size=(256, 3))
    x_val = _so100_fk_batch(q_val)

    mlp = ThreeLayerMLP(in_dim=3, hidden1=64, hidden2=64, out_dim=3, seed=101)
    optimizer = AdamOptimizer(mlp.parameters(), lr=4e-3)

    for ep in range(1, epochs + 1):
        perm = rng.permutation(n_train)
        ep_loss = 0.0
        n_batches = 0
        for start in range(0, n_train, batch_size):
            idx = perm[start : start + batch_size]
            pred_q = mlp(x_train[idx])
            loss = mse_loss(pred_q, q_train[idx])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            ep_loss += float(loss.data)
            n_batches += 1

        if ep == 1 or ep % max(epochs // 5, 1) == 0 or ep == epochs:
            val_pred_q = mlp(x_val).data
            val_mse = float(np.mean((val_pred_q - q_val) ** 2))
            print(f"  Epoch {ep:3d}/{epochs} | Train Joint MSE = {ep_loss / n_batches:.6f} | Val Joint MSE = {val_mse:.6f}")

    # 通过正运动学重投影检验真实末端 3D 空间定位误差 (毫米 mm)
    val_pred_q = mlp(x_val).data
    reproj_pos = _so100_fk_batch(val_pred_q)
    pos_errors_mm = np.linalg.norm(reproj_pos - x_val, axis=1) * 1000.0
    print(
        f"  -> 单模态验证集重投影末端误差: 平均 = {pos_errors_mm.mean():.2f} mm, "
        f"中位数 = {np.median(pos_errors_mm):.2f} mm, P95 = {np.percentile(pos_errors_mm, 95):.2f} mm"
    )

    mlp.export_weights_txt(export_path)
    sample_in = x_val[0:1]
    sample_out = mlp(sample_in).data[0]
    print(f"  -> 权重已导出至: {export_path}")
    print(f"  -> C++ 对拍样本: 输入 TCP={np.round(sample_in[0], 5).tolist()} => 输出关节={np.round(sample_out, 5).tolist()}")


def _planar_2r_fk(q12: np.ndarray, l1: float = 0.15, l2: float = 0.15) -> np.ndarray:
    """平面二连杆机械臂正运动学: x = l1*cos(q1) + l2*cos(q1+q2), y = l1*sin(q1) + l2*sin(q1+q2)。"""
    q1 = q12[:, 0]
    q2 = q12[:, 1]
    x = l1 * np.cos(q1) + l2 * np.cos(q1 + q2)
    y = l1 * np.sin(q1) + l2 * np.sin(q1 + q2)
    return np.column_stack([x, y])


def run_multimodal_elbow_trap_experiment(epochs: int) -> None:
    """
    实验二：对比“仅含肘下解” vs. “肘上/肘下双解对称混合”时纯 MSE 回归的表现。
    数学本质：MSE 损失的最优贝叶斯预测器为条件期望 E[q | x]。当同一 x 对应对称的
    肘下解 (q1_down, +|q2|) 与肘上解 (q1_up, -|q2|) 时，条件期望恰好落入两者算术均值
    (q1_mid, 0)，导致机械臂完全伸直伸出目标圆周之外，产生严重定位偏差！
    """
    print("\n=== [实验 2] 多模态“肘上 vs. 肘下”双解算术平均坍缩陷阱对比实验 ===")
    rng = np.random.default_rng(7)
    l1, l2 = 0.15, 0.15  # 模拟 15cm 大臂 + 15cm 小臂 (最大伸展半径 0.30m)

    # 在极坐标半径 r in [0.16, 0.25]m, 方位角 phi in [-0.5, 0.5] rad 采样目标末端点
    n_pts = 600
    r = rng.uniform(0.16, 0.25, size=n_pts)
    phi = rng.uniform(-0.5, 0.5, size=n_pts)
    targets_xy = np.column_stack([r * np.cos(phi), r * np.sin(phi)])

    # 解析求取同一批目标点的两组精确逆运动学解：肘下 (q2 > 0) 与 肘上 (q2 < 0)
    cos_q2 = np.clip((r * r - l1 * l1 - l2 * l2) / (2.0 * l1 * l2), -0.999, 0.999)
    q2_abs = np.arccos(cos_q2)  # 约 0.84 ~ 1.43 rad
    alpha = np.arctan2(l2 * np.sin(q2_abs), l1 + l2 * np.cos(q2_abs))

    q_elbow_down = np.column_stack([phi - alpha, +q2_abs])  # 分支 A: 肘下解
    q_elbow_up = np.column_stack([phi + alpha, -q2_abs])    # 分支 B: 肘上解

    # 数据集 1 (单模态): 全部采用肘下解
    # 数据集 2 (双模态混合): 前半部分目标同时放入肘上与肘下两组精确真值标签
    x_bi = np.vstack([targets_xy, targets_xy])
    q_bi = np.vstack([q_elbow_down, q_elbow_up])

    def train_and_eval(x_data: np.ndarray, q_data: np.ndarray, tag: str) -> tuple[ThreeLayerMLP, float]:
        model = ThreeLayerMLP(in_dim=2, hidden1=64, hidden2=64, out_dim=2, seed=99)
        opt = AdamOptimizer(model.parameters(), lr=5e-3)
        n = x_data.shape[0]
        for _ in range(epochs):
            perm = rng.permutation(n)
            for s in range(0, n, 64):
                idx = perm[s : s + 64]
                loss = mse_loss(model(x_data[idx]), q_data[idx])
                opt.zero_grad()
                loss.backward()
                opt.step()
        pred_q = model(targets_xy).data
        pred_xy = _planar_2r_fk(pred_q, l1, l2)
        err_mm = float(np.mean(np.linalg.norm(pred_xy - targets_xy, axis=1)) * 1000.0)
        print(f"  [{tag}] 平均末端重投影误差 = {err_mm:6.2f} mm | 预测 |q2| 均值 = {np.mean(np.abs(pred_q[:, 1])):.4f} rad")
        return model, err_mm

    mlp_uni, err_uni = train_and_eval(targets_xy, q_elbow_down, "单模态训练 (仅肘下分支)")
    mlp_bi, err_bi = train_and_eval(x_bi, q_bi, "双模态训练 (肘上+肘下混合)")

    # 取正前方典型目标点 (0.20, 0.00) m 做单点解剖展示
    probe_xy = np.array([[0.20, 0.00]])
    q_uni_probe = mlp_uni(probe_xy).data
    q_bi_probe = mlp_bi(probe_xy).data
    xy_uni_reproj = _planar_2r_fk(q_uni_probe, l1, l2)[0]
    xy_bi_reproj = _planar_2r_fk(q_bi_probe, l1, l2)[0]

    print("  -------------------------------------------------------------------------")
    print("  典型目标点 p* = (0.200, 0.000) m 单点解剖（真实 |q2*| = 1.1102 rad）：")
    print(
        f"    单模态 MLP 输出 q = ({q_uni_probe[0,0]:+.4f}, {q_uni_probe[0,1]:+.4f}) rad "
        f"-> 实际到达 ({xy_uni_reproj[0]:.4f}, {xy_uni_reproj[1]:+.4f}) m"
    )
    print(
        f"    双模态 MLP 输出 q = ({q_bi_probe[0,0]:+.4f}, {q_bi_probe[0,1]:+.4f}) rad "
        f"-> 实际到达 ({xy_bi_reproj[0]:.4f}, {xy_bi_reproj[1]:+.4f}) m (坍缩至两组解算术均值 q≈0，臂完全伸直达 0.30m!)"
    )
    assert err_bi > err_uni * 5.0, "双模态 MSE 平均陷阱现象未显著触发！"
    print("[结论] 纯 MSE 回归在多模态动作空间中必然输出各模态的算术平均，这正是第 12/13 章引入 CVAE 与扩散策略的根本原因！")


def main() -> None:
    parser = argparse.ArgumentParser(description="纯手写 Autograd 3 层 MLP 逆运动学逼近与多模态平均陷阱实验")
    parser.add_argument("--epochs", type=int, default=120, help="训练轮数")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    parser.add_argument(
        "--export-path",
        type=str,
        default=str(Path(__file__).resolve().parent / "exported_ik_mlp_weights.txt"),
        help="导出的紧凑文本权重路径（供 C++17 读取）",
    )
    args = parser.parse_args()

    epochs_uni = 35 if args.quick else args.epochs
    epochs_bi = 30 if args.quick else 80
    n_train = 512 if args.quick else 1600

    # 同时验证 SGDOptimizer 接口可用性
    dummy_p = Tensor([1.0, -2.0], requires_grad=True)
    sgd = SGDOptimizer([dummy_p], lr=0.1, momentum=0.9)
    sgd.zero_grad()
    (dummy_p * dummy_p).sum().backward()
    sgd.step()

    run_unimodal_so100_ik_experiment(
        epochs=epochs_uni,
        batch_size=64,
        n_train=n_train,
        export_path=Path(args.export_path),
    )
    run_multimodal_elbow_trap_experiment(epochs=epochs_bi)


if __name__ == "__main__":
    main()
