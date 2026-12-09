"""
第 10 章：2D 机械臂桌面末端网格世界 MDP 与贝尔曼最优价值迭代 (gridworld_bellman.py)

场景建模（纯 NumPy 实现）：
  - 将 SO-100 桌面工作区离散化为 6x6 网格世界，末端执行器可在每个格子采取 {↑, ↓, ←, →} 四个动作；
  - 含不可逾越物理立柱障碍物 (`×`)、易碎危险陷阱格 (终止态，惩罚 `-10.0`) 以及蓝色目标收纳托盘 (`★`，终止态，奖励 `+10.0`)；
  - 考虑真实电机控制不确定性：主方向成功转移概率 0.84，向左右垂直侧滑概率各 0.08（撞墙或撞障碍物则留在原格）；
  - 完整实现贝尔曼最优算子 (Bellman Optimality Operator) 价值迭代直至残差 ||V_{k+1} - V_k||_inf < 1e-9，
    提取全局最优策略 pi*(s) 并输出价值矩阵 V*(s)、方向场图 (`↑ ↓ ← → ★ ×`) 与最优安全避险路径！
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

# 动作定义: 0=上(↑), 1=下(↓), 2=左(←), 3=右(→)
ACTION_DELTAS: tuple[tuple[int, int], ...] = ((-1, 0), (1, 0), (0, -1), (0, 1))
ACTION_ARROWS: tuple[str, ...] = ("↑", "↓", "←", "→")
LATERAL_ACTIONS: dict[int, tuple[int, int]] = {
    0: (2, 3),  # 向上时可能向左/向右微滑
    1: (2, 3),  # 向下时可能向左/向右微滑
    2: (0, 1),  # 向左时可能向上/向下微滑
    3: (0, 1),  # 向右时可能向上/向下微滑
}


class TabletopGridWorldMDP:
    """带障碍物、负奖励危险陷阱与目标托盘的随机转移 2D 网格世界马尔可夫决策过程。"""

    def __init__(
        self,
        rows: int = 6,
        cols: int = 6,
        gamma: float = 0.94,
        slip_prob: float = 0.16,
        step_cost: float = -0.20,
    ) -> None:
        self.rows = rows
        self.cols = cols
        self.gamma = gamma
        self.slip_prob = slip_prob
        self.step_cost = step_cost

        self.start_cell = (5, 0)
        self.goal_cell = (0, 5)
        self.obstacles: set[tuple[int, int]] = {(1, 1), (2, 1), (3, 3), (4, 3)}
        self.traps: dict[tuple[int, int], float] = {
            (1, 3): -10.0,  # 高危碰撞陷阱 1
            (2, 4): -10.0,  # 高危碰撞陷阱 2
        }
        self.goal_reward = 10.0

    def is_terminal(self, cell: tuple[int, int]) -> bool:
        return cell == self.goal_cell or cell in self.traps

    def _move_deterministic(self, cell: tuple[int, int], action: int) -> tuple[int, int]:
        dr, dc = ACTION_DELTAS[action]
        nr, nc = cell[0] + dr, cell[1] + dc
        if nr < 0 or nr >= self.rows or nc < 0 or nc >= self.cols or (nr, nc) in self.obstacles:
            return cell
        return (nr, nc)

    def get_transitions(self, cell: tuple[int, int], action: int) -> list[tuple[float, tuple[int, int], float, bool]]:
        """返回状态-动作对 (s, a) 的转移分支列表: [(prob, next_cell, reward, done), ...]。"""
        if cell in self.obstacles or self.is_terminal(cell):
            return [(1.0, cell, 0.0, True)]

        p_main = 1.0 - self.slip_prob
        p_side = 0.5 * self.slip_prob
        lat_a1, lat_a2 = LATERAL_ACTIONS[action]
        branches = [(p_main, action), (p_side, lat_a1), (p_side, lat_a2)]

        aggregated: dict[tuple[int, int], float] = {}
        for prob, act in branches:
            nxt = self._move_deterministic(cell, act)
            aggregated[nxt] = aggregated.get(nxt, 0.0) + prob

        results: list[tuple[float, tuple[int, int], float, bool]] = []
        for nxt, prob in aggregated.items():
            if nxt == self.goal_cell:
                reward = self.goal_reward
                done = True
            elif nxt in self.traps:
                reward = self.traps[nxt]
                done = True
            else:
                reward = self.step_cost
                done = False
            results.append((prob, nxt, reward, done))
        return results


def run_value_iteration(
    mdp: TabletopGridWorldMDP,
    tol: float = 1e-9,
    max_iters: int = 500,
) -> tuple[np.ndarray, np.ndarray, int]:
    """
    贝尔曼最优方程价值迭代 (Value Iteration):
      Q_k(s, a) = sum_{s'} P(s' | s, a) * [ R(s, a, s') + gamma * (1 - done(s')) * V_k(s') ]
      V_{k+1}(s) = max_a Q_k(s, a)
    """
    v_table = np.zeros((mdp.rows, mdp.cols), dtype=np.float64)
    q_table = np.zeros((mdp.rows, mdp.cols, 4), dtype=np.float64)

    num_iters = 0
    for it in range(1, max_iters + 1):
        delta = 0.0
        v_next = v_table.copy()
        for r in range(mdp.rows):
            for c in range(mdp.cols):
                cell = (r, c)
                if cell in mdp.obstacles or mdp.is_terminal(cell):
                    v_next[r, c] = 0.0
                    q_table[r, c, :] = 0.0
                    continue

                for a in range(4):
                    q_val = 0.0
                    for prob, nxt, rew, done in mdp.get_transitions(cell, a):
                        bootstrap = 0.0 if done else mdp.gamma * v_table[nxt[0], nxt[1]]
                        q_val += prob * (rew + bootstrap)
                    q_table[r, c, a] = q_val

                best_v = float(np.max(q_table[r, c, :]))
                delta = max(delta, abs(best_v - v_table[r, c]))
                v_next[r, c] = best_v

        v_table = v_next
        num_iters = it
        if delta < tol:
            break

    policy = np.argmax(q_table, axis=-1)
    return v_table, policy, num_iters


def trace_greedy_optimal_path(
    mdp: TabletopGridWorldMDP,
    policy: np.ndarray,
    max_steps: int = 30,
) -> list[tuple[int, int]]:
    """从起点出发，沿最优策略动作主方向追踪理想无滑移轨迹直至抵达目标托盘 ★。"""
    path = [mdp.start_cell]
    curr = mdp.start_cell
    visited = {curr}
    for _ in range(max_steps):
        if mdp.is_terminal(curr):
            break
        act = int(policy[curr[0], curr[1]])
        nxt = mdp._move_deterministic(curr, act)
        path.append(nxt)
        if nxt == mdp.goal_cell or nxt in visited:
            break
        visited.add(nxt)
        curr = nxt
    return path


def render_results(mdp: TabletopGridWorldMDP, v_star: np.ndarray, policy: np.ndarray, iters: int) -> None:
    print(f"=== [CH10 贝尔曼最优价值迭代收敛报告] (gamma={mdp.gamma}, 滑移率={mdp.slip_prob}, 迭代步数={iters}) ===")

    print("\n1. 收敛最优状态价值矩阵 V*(s)  ([ OBS ]=机械臂立柱禁区, [TRAP ]=负奖励陷阱, [+GOAL]=目标托盘):")
    print("   " + "-" * (mdp.cols * 9 + 1))
    for r in range(mdp.rows):
        cells_str = []
        for c in range(mdp.cols):
            pos = (r, c)
            if pos in mdp.obstacles:
                cells_str.append(" [ OBS ]")
            elif pos == mdp.goal_cell:
                cells_str.append(" [+10.0]")
            elif pos in mdp.traps:
                cells_str.append(" [-10.0]")
            else:
                cells_str.append(f" {v_star[r, c]:+7.3f}")
        print(f"R{r} |" + "|".join(cells_str) + "|")
    print("   " + "-" * (mdp.cols * 9 + 1))

    print("\n2. 全局最优策略场 pi*(s)  (★=目标托盘, ×=障碍物与负奖励陷阱禁区, ↑↓←→=最优末端移动方向):")
    for r in range(mdp.rows):
        row_icons = []
        for c in range(mdp.cols):
            pos = (r, c)
            if pos == mdp.goal_cell:
                row_icons.append(" ★ ")
            elif pos in mdp.obstacles:
                row_icons.append(" × ")
            elif pos in mdp.traps:
                row_icons.append(" × ")
            else:
                row_icons.append(f" {ACTION_ARROWS[int(policy[r, c])]} ")
        print("   |" + "|".join(row_icons) + "|")

    opt_path = trace_greedy_optimal_path(mdp, policy)
    path_str = " -> ".join(f"({r},{c})" for r, c in opt_path)
    print(f"\n3. 从起点 {mdp.start_cell} 到目标托盘 ★ {mdp.goal_cell} 的最优无碰撞避险路径 ({len(opt_path)-1} 步):")
    print(f"   {path_str}")
    assert opt_path[-1] == mdp.goal_cell, "最优策略未能成功引导末端到达目标托盘！"
    print("[PASSED] 贝尔曼最优方程价值迭代与避险最优路径提取校验通过！")


def main() -> None:
    parser = argparse.ArgumentParser(description="2D 机械臂桌面网格世界 MDP 贝尔曼最优价值迭代")
    parser.add_argument("--gamma", type=float, default=0.94, help="折扣因子")
    parser.add_argument("--slip", type=float, default=0.16, help="动作侧向随机滑移总概率")
    parser.add_argument("--quick", action="store_true", help="快速冒烟验证模式")
    args = parser.parse_args()

    mdp = TabletopGridWorldMDP(gamma=args.gamma, slip_prob=args.slip)
    v_star, pi_star, iters = run_value_iteration(mdp)
    render_results(mdp, v_star, pi_star, iters)


if __name__ == "__main__":
    main()
