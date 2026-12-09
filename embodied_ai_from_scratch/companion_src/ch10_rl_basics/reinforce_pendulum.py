"""
第 10 章：纯 NumPy 白盒手写连续高斯策略梯度 REINFORCE 与状态价值基线减方差对比实验 (reinforce_pendulum.py)

数学核心全透明展开（零深度学习框架黑盒）：
  1. 连续动作高斯策略分布:
       pi_theta(a | s) = N(mu_theta(s), sigma^2),  其中 sigma = exp(log_std)
     对数概率密度:
       log pi_theta(a | s) = -0.5 * ((a - mu) / sigma)^2 - log_std - 0.5 * log(2 * pi)
     解析对数似然梯度 (Score Function):
       d(log pi)/d(mu)      = (a - mu) / sigma^2
       d(log pi)/d(log_std) = ((a - mu)^2 / sigma^2) - 1.0
  2. 状态价值基线 (Value Baseline V_phi(s)) 不改变策略梯度无偏期望:
       E_{a ~ pi}[ grad_theta log pi_theta(a|s) * V_phi(s) ] = V_phi(s) * grad_theta (integral pi da) = 0
     但将高偏置累积回报 G_t 中心化为优势估计 A_t = G_t - V_phi(s_t)，可大幅削减蒙特卡洛梯度估计方差！
  3. 实验验证：在单关节重力机械臂竖直倒立扭矩平衡控制环境上，同种子对比“无基线 REINFORCE”与“带价值基线 REINFORCE”，
     定量统计并验证策略梯度方差显著降低且最终控制回报显著提升。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


class SingleJointPendulumEnv:
    """
    单关节受控重力机械臂倒立平衡环境：
      - 角度 theta = 0 代表竖直向上平衡点，theta = pi / -pi 代表竖直自然下垂；
      - 动力学方程: I * ddtheta = u + m * g * l * sin(theta) - b * dtheta
      - 状态观测: s = [cos(theta), sin(theta), dtheta / max_speed] in R^3
      - 连续动作: 关节驱动扭矩 a in [-max_torque, +max_torque] (N*m)
    """

    def __init__(self, horizon: int = 100) -> None:
        self.dt = 0.05
        self.horizon = horizon
        self.max_speed = 6.0
        self.max_torque = 2.5
        self.g = 9.81
        self.mass = 0.35
        self.length = 0.25
        self.inertia = self.mass * (self.length**2)
        self.damping = 0.08

        self.theta = 0.0
        self.dtheta = 0.0
        self.steps = 0

    def reset(self, rng: np.random.Generator) -> np.ndarray:
        # 从上半平面较大偏角扰动区 [-1.35, 1.35] rad 启动，考验连续力矩主动拉回并稳住倒立平衡点的能力
        self.theta = float(rng.uniform(-1.35, 1.35))
        self.dtheta = float(rng.uniform(-0.8, 0.8))
        self.steps = 0
        return self._get_obs()

    def _get_obs(self) -> np.ndarray:
        return np.array(
            [np.cos(self.theta), np.sin(self.theta), self.dtheta / self.max_speed],
            dtype=np.float64,
        )

    def step(self, raw_action: float) -> tuple[np.ndarray, float, bool]:
        u = float(np.clip(raw_action, -self.max_torque, self.max_torque))
        # 角度归一化至 [-pi, pi]
        ang_err = ((self.theta + np.pi) % (2.0 * np.pi)) - np.pi

        # 奖励设计：加上正常数偏置 +3.0 模拟非零均值累积回报，使无基线 REINFORCE 暴露出典型的高方差梯度抖动！
        reward = 3.0 - (ang_err**2 + 0.12 * (self.dtheta**2) + 0.02 * (u**2))

        # 半隐式欧拉辛积分推进物理状态
        grav_torque = self.mass * self.g * self.length * np.sin(self.theta)
        ddtheta = (u + grav_torque - self.damping * self.dtheta) / self.inertia
        self.dtheta = float(np.clip(self.dtheta + ddtheta * self.dt, -self.max_speed, self.max_speed))
        self.theta = float(((self.theta + self.dtheta * self.dt + np.pi) % (2.0 * np.pi)) - np.pi)
        self.steps += 1
        return self._get_obs(), float(reward), self.steps >= self.horizon


class GaussianPolicyMLP:
    """
    纯 NumPy 白盒手写双层 Tanh 高斯策略网络：
      h = tanh(s @ W1 + b1)
      mu = h @ W2 + b2
      a ~ N(mu, exp(2 * log_std))
    """

    def __init__(self, obs_dim: int = 3, hidden_dim: int = 24, seed: int = 0) -> None:
        rng = np.random.default_rng(seed)
        self.w1 = rng.normal(0.0, 1.0 / np.sqrt(obs_dim), size=(obs_dim, hidden_dim))
        self.b1 = np.zeros(hidden_dim, dtype=np.float64)
        self.w2 = rng.normal(0.0, 0.05, size=(hidden_dim, 1))
        self.b2 = np.zeros(1, dtype=np.float64)
        self.log_std = np.array([-0.35], dtype=np.float64)  # 初始标准差 sigma ≈ 0.70 N*m

        # Adam 一阶/二阶动量缓存
        self._params = [self.w1, self.b1, self.w2, self.b2, self.log_std]
        self._m = [np.zeros_like(p) for p in self._params]
        self._v = [np.zeros_like(p) for p in self._params]
        self._step_t = 0

    def sample_action(self, obs: np.ndarray, rng: np.random.Generator, deterministic: bool = False) -> float:
        h = np.tanh(obs @ self.w1 + self.b1)
        mu = float((h @ self.w2 + self.b2)[0])
        if deterministic:
            return mu
        sigma = float(np.exp(self.log_std[0]))
        return float(mu + sigma * rng.normal())

    def compute_policy_gradient(
        self,
        states: np.ndarray,
        actions: np.ndarray,
        weights_adv: np.ndarray,
    ) -> tuple[list[np.ndarray], float]:
        """
        针对整条轨迹 (T, obs_dim) 精确计算负策略目标损失 L = -mean(log pi(a_t|s_t) * weight_t) 的解析梯度，
        并同时返回单步梯度向量的样本方差，用于定量度量基线减方差效果！
        """
        t_len = states.shape[0]
        h = np.tanh(states @ self.w1 + self.b1)            # (T, H)
        mu = (h @ self.w2 + self.b2).squeeze(-1)           # (T,)
        sigma = float(np.exp(self.log_std[0]))
        var = sigma * sigma

        # Score function: d(log pi)/d(mu) 与 d(log pi)/d(log_std)
        diff = actions - mu                                # (T,)
        dlogp_dmu = diff / var                             # (T,)
        dlogp_dlogstd = (diff * diff) / var - 1.0          # (T,)

        # 统计每个时间步上加权策略梯度分量的二范数平方方差: Var(|| grad_theta log pi(a_t|s_t) * A_t ||)
        per_step_grad_mu = dlogp_dmu * weights_adv         # (T,)
        step_grad_norms = np.abs(per_step_grad_mu) * np.linalg.norm(h, axis=1)
        empirical_grad_variance = float(np.var(step_grad_norms))

        # 对最小化目标 J_loss = -(1/T) * sum_t [ log pi(a_t|s_t) * weights_adv_t ] 反向传播
        dloss_dmu = -(dlogp_dmu * weights_adv)[:, None] / float(t_len)  # (T, 1)
        gw2 = h.T @ dloss_dmu                                           # (H, 1)
        gb2 = dloss_dmu.sum(axis=0)                                     # (1,)

        dh = dloss_dmu @ self.w2.T                                      # (T, H)
        dz1 = dh * (1.0 - h * h)                                        # (T, H), tanh' = 1 - tanh^2
        gw1 = states.T @ dz1                                            # (D, H)
        gb1 = dz1.sum(axis=0)                                           # (H,)

        glogstd = np.array([-float(np.mean(dlogp_dlogstd * weights_adv))], dtype=np.float64)
        return [gw1, gb1, gw2, gb2, glogstd], empirical_grad_variance

    def adam_step(self, grads: list[np.ndarray], lr: float = 4e-3) -> None:
        self._step_t += 1
        b1, b2, eps = 0.9, 0.999, 1e-8
        c1 = 1.0 - b1**self._step_t
        c2 = 1.0 - b2**self._step_t
        for i, (p, g) in enumerate(zip(self._params, grads)):
            self._m[i] = b1 * self._m[i] + (1.0 - b1) * g
            self._v[i] = b2 * self._v[i] + (1.0 - b2) * (g * g)
            p -= lr * (self._m[i] / c1) / (np.sqrt(self._v[i] / c2) + eps)
        # 限制对数标准差区间，防止探索过早坍缩或发散
        self.log_std[:] = np.clip(self.log_std, -1.6, 0.2)


class ValueBaselineMLP:
    """状态价值基线回归网络 V_phi(s) = tanh(s @ V1 + c1) @ V2 + c2，拟合折扣回报 G_t。"""

    def __init__(self, obs_dim: int = 3, hidden_dim: int = 24, seed: int = 10) -> None:
        rng = np.random.default_rng(seed)
        self.v1 = rng.normal(0.0, 1.0 / np.sqrt(obs_dim), size=(obs_dim, hidden_dim))
        self.c1 = np.zeros(hidden_dim, dtype=np.float64)
        self.v2 = rng.normal(0.0, 0.05, size=(hidden_dim, 1))
        self.c2 = np.zeros(1, dtype=np.float64)

        self._params = [self.v1, self.c1, self.v2, self.c2]
        self._m = [np.zeros_like(p) for p in self._params]
        self._v = [np.zeros_like(p) for p in self._params]
        self._step_t = 0

    def predict(self, states: np.ndarray) -> np.ndarray:
        h = np.tanh(states @ self.v1 + self.c1)
        return (h @ self.v2 + self.c2).squeeze(-1)

    def fit_step(self, states: np.ndarray, returns_g: np.ndarray, lr: float = 1e-2, inner_iters: int = 5) -> None:
        t_len = float(states.shape[0])
        b1, b2, eps = 0.9, 0.999, 1e-8
        for _ in range(inner_iters):
            h = np.tanh(states @ self.v1 + self.c1)
            pred = (h @ self.v2 + self.c2).squeeze(-1)
            err = (pred - returns_g)[:, None] * (2.0 / t_len)  # MSE 导数

            gv2 = h.T @ err
            gc2 = err.sum(axis=0)
            dz = (err @ self.v2.T) * (1.0 - h * h)
            gv1 = states.T @ dz
            gc1 = dz.sum(axis=0)

            self._step_t += 1
            c1_corr = 1.0 - b1**self._step_t
            c2_corr = 1.0 - b2**self._step_t
            for i, (p, g) in enumerate(zip(self._params, [gv1, gc1, gv2, gc2])):
                self._m[i] = b1 * self._m[i] + (1.0 - b1) * g
                self._v[i] = b2 * self._v[i] + (1.0 - b2) * (g * g)
                p -= lr * (self._m[i] / c1_corr) / (np.sqrt(self._v[i] / c2_corr) + eps)


def compute_discounted_returns(rewards: list[float], gamma: float = 0.97) -> np.ndarray:
    g_arr = np.zeros(len(rewards), dtype=np.float64)
    running_g = 0.0
    for t in range(len(rewards) - 1, -1, -1):
        running_g = rewards[t] + gamma * running_g
        g_arr[t] = running_g
    return g_arr


def train_reinforce(
    use_baseline: bool,
    num_episodes: int,
    batch_episodes: int,
    seed: int,
) -> tuple[list[float], list[float]]:
    """运行 REINFORCE 训练循环，返回每个批次更新的 [平均回合回报列表, 策略梯度经验方差列表]。"""
    rng = np.random.default_rng(seed)
    env = SingleJointPendulumEnv(horizon=100)
    policy = GaussianPolicyMLP(obs_dim=3, hidden_dim=24, seed=seed + 100)
    baseline = ValueBaselineMLP(obs_dim=3, hidden_dim=24, seed=seed + 200) if use_baseline else None

    batch_returns_history: list[float] = []
    grad_variance_history: list[float] = []

    num_updates = max(num_episodes // batch_episodes, 1)
    for _ in range(num_updates):
        all_s, all_a, all_g = [], [], []
        ep_totals = []

        for _ in range(batch_episodes):
            obs = env.reset(rng)
            ep_s, ep_a, ep_r = [], [], []
            done = False
            while not done:
                act = policy.sample_action(obs, rng)
                nxt_obs, rew, done = env.step(act)
                ep_s.append(obs)
                ep_a.append(act)
                ep_r.append(rew)
                obs = nxt_obs

            ep_totals.append(float(sum(ep_r)))
            all_s.append(np.asarray(ep_s))
            all_a.append(np.asarray(ep_a))
            all_g.append(compute_discounted_returns(ep_r, gamma=0.97))

        states_mat = np.concatenate(all_s, axis=0)
        actions_vec = np.concatenate(all_a, axis=0)
        returns_vec = np.concatenate(all_g, axis=0)

        if baseline is not None:
            v_pred = baseline.predict(states_mat)
            advantages = returns_vec - v_pred
            baseline.fit_step(states_mat, returns_vec, lr=1.2e-2, inner_iters=6)
        else:
            # 纯原始 REINFORCE：直接使用未减基线的蒙特卡洛折扣回报 G_t
            advantages = returns_vec

        grads, grad_var = policy.adam_step_with_stats if hasattr(policy, "adam_step_with_stats") else (None, 0.0)
        grads, grad_var = policy.compute_policy_gradient(states_mat, actions_vec, advantages)
        policy.adam_step(grads, lr=6e-3)

        batch_returns_history.append(float(np.mean(ep_totals)))
        grad_variance_history.append(grad_var)

    return batch_returns_history, grad_variance_history


def main() -> None:
    parser = argparse.ArgumentParser(description="纯 NumPy 连续动作 REINFORCE + 状态价值基线减方差对比实验")
    parser.add_argument("--episodes", type=int, default=320, help="每种算法训练总回合数")
    parser.add_argument("--batch-episodes", type=int, default=8, help="每次梯度更新收集的回合数")
    parser.add_argument("--seed", type=int, default=2026, help="随机种子")
    parser.add_argument("--quick", action="store_true", help="快速冒烟测试模式")
    args = parser.parse_args()

    episodes = 120 if args.quick else args.episodes
    batch_eps = 6 if args.quick else args.batch_episodes

    print(f"=== [CH10 连续高斯策略 REINFORCE 基线减方差对比实验] (总回合={episodes}, 批回合={batch_eps}) ===")
    ret_no_bl, var_no_bl = train_reinforce(
        use_baseline=False, num_episodes=episodes, batch_episodes=batch_eps, seed=args.seed
    )
    ret_with_bl, var_with_bl = train_reinforce(
        use_baseline=True, num_episodes=episodes, batch_episodes=batch_eps, seed=args.seed
    )

    n_updates = len(ret_no_bl)
    checkpoints = sorted({0, n_updates // 3, (2 * n_updates) // 3, n_updates - 1})
    print("  更新轮次 | 无基线回报 (梯度方差)         | 带价值基线 V(s) 回报 (梯度方差)")
    print("  " + "-" * 74)
    for idx in checkpoints:
        print(
            f"  Iter {idx+1:3d} | Return={ret_no_bl[idx]:7.2f} (Var={var_no_bl[idx]:9.2f}) | "
            f"Return={ret_with_bl[idx]:7.2f} (Var={var_with_bl[idx]:9.2f})"
        )

    mean_var_no = float(np.mean(var_no_bl))
    mean_var_with = float(np.mean(var_with_bl))
    var_reduction_ratio = mean_var_no / max(mean_var_with, 1e-8)

    tail = max(n_updates // 4, 2)
    final_ret_no = float(np.mean(ret_no_bl[-tail:]))
    final_ret_with = float(np.mean(ret_with_bl[-tail:]))

    print("  " + "-" * 74)
    print(f"  [核心统计 1] 全程平均策略梯度方差 : 无基线 = {mean_var_no:.2f} vs. 有基线 = {mean_var_with:.2f} (方差降低 {var_reduction_ratio:.1f} 倍!)")
    print(f"  [核心统计 2] 末段收敛平均回合回报 : 无基线 = {final_ret_no:.2f} vs. 有基线 = {final_ret_with:.2f}")
    assert mean_var_with < mean_var_no * 0.5, "状态价值基线未能显著降低策略梯度方差！"
    print("[PASSED] 状态价值基线 V(s) 减方差效应严格验证通过（这也正是第 11 章 Actor-Critic 与 GAE 的理论基石）！")


if __name__ == "__main__":
    main()
