#!/usr/bin/env python3
"""
第 6 章白盒实现 3：高维关节构型空间 (C-Space) 碰撞检测与 RRT-Connect 双树快速随机扩展树避障规划 + 捷径平滑！
解决痛点：如果只用 IK 求出抓取点和托盘点的关节角并直接线性插值扫过去，机械臂小臂会狠狠撞上横在中间的挡板！
"""

from __future__ import annotations

import pathlib
import sys

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import SO100_JOINT_LIMITS
from common.mujoco_env import SO100TabletopSim


class CSpaceCollisionChecker:
    """基于 MuJoCo 几何窄相接触检测的 5 维臂身构型碰撞查询器。"""

    def __init__(self, sim: SO100TabletopSim, ignore_cube: bool = True) -> None:
        self.sim = sim
        self.cube_geom_id = int(sim.model.geom("red_cube_geom").id)
        self.table_geom_id = int(sim.model.geom("table_top").id)
        self.ignore_cube = ignore_cube

    def is_state_valid(self, q_arm5: np.ndarray) -> bool:
        low = SO100_JOINT_LIMITS[:5, 0]
        high = SO100_JOINT_LIMITS[:5, 1]
        if np.any(q_arm5 < low) or np.any(q_arm5 > high):
            return False

        saved_qpos = self.sim.data.qpos.copy()
        self.sim.data.qpos[self.sim.arm_qpos_indices] = q_arm5
        mujoco.mj_kinematics(self.sim.model, self.sim.data)
        mujoco.mj_collision(self.sim.model, self.sim.data)

        has_bad_collision = False
        for i in range(self.sim.data.ncon):
            con = self.sim.data.contact[i]
            g1, g2 = int(con.geom1), int(con.geom2)
            # 忽略桌面上的木块与桌面本身的正常静置接触
            pair = {g1, g2}
            if pair == {self.cube_geom_id, self.table_geom_id}:
                continue
            if self.ignore_cube and self.cube_geom_id in pair:
                continue
            if con.dist < -1e-4:
                has_bad_collision = True
                break

        self.sim.data.qpos[:] = saved_qpos
        mujoco.mj_forward(self.sim.model, self.sim.data)
        return not has_bad_collision

    def is_segment_valid(self, q_a: np.ndarray, q_b: np.ndarray, max_res: float = 0.04) -> bool:
        dist = float(np.linalg.norm(q_b - q_a))
        steps = max(2, int(np.ceil(dist / max_res)) + 1)
        for alpha in np.linspace(0.0, 1.0, steps):
            if not self.is_state_valid((1.0 - alpha) * q_a + alpha * q_b):
                return False
        return True


def plan_rrt_connect(
    checker: CSpaceCollisionChecker,
    q_start: np.ndarray,
    q_goal: np.ndarray,
    step_size: float = 0.14,
    max_iters: int = 1500,
    seed: int = 42,
) -> list[np.ndarray] | None:
    """经典 Kuffner & LaValle (2000) RRT-Connect 双树双向扩展 + 随机捷径剪枝平滑。"""
    assert checker.is_state_valid(q_start), "起点构型处于碰撞状态！"
    assert checker.is_state_valid(q_goal), "终点构型处于碰撞状态！"

    if checker.is_segment_valid(q_start, q_goal):
        return [q_start.copy(), q_goal.copy()]

    rng = np.random.default_rng(seed)
    low = SO100_JOINT_LIMITS[:5, 0]
    high = SO100_JOINT_LIMITS[:5, 1]

    tree_a: list[tuple[np.ndarray, int]] = [(q_start.copy(), -1)]
    tree_b: list[tuple[np.ndarray, int]] = [(q_goal.copy(), -1)]
    a_is_start = True

    def nearest_index(tree: list[tuple[np.ndarray, int]], q_target: np.ndarray) -> int:
        pts = np.array([node[0] for node in tree])
        dists = np.linalg.norm(pts - q_target, axis=1)
        return int(np.argmin(dists))

    def extend_step(tree: list[tuple[np.ndarray, int]], q_target: np.ndarray) -> tuple[str, int]:
        idx_near = nearest_index(tree, q_target)
        q_near = tree[idx_near][0]
        diff = q_target - q_near
        dist = float(np.linalg.norm(diff))
        if dist <= step_size:
            q_new = q_target.copy()
            reached = True
        else:
            q_new = q_near + (diff / dist) * step_size
            reached = False

        if checker.is_segment_valid(q_near, q_new):
            tree.append((q_new, idx_near))
            return ("REACHED" if reached else "ADVANCED"), len(tree) - 1
        return "TRAPPED", -1

    def extract_chain(tree: list[tuple[np.ndarray, int]], leaf_idx: int) -> list[np.ndarray]:
        chain = []
        curr = leaf_idx
        while curr != -1:
            chain.append(tree[curr][0])
            curr = tree[curr][1]
        chain.reverse()
        return chain

    raw_path: list[np.ndarray] | None = None
    for _ in range(max_iters):
        q_rand = rng.uniform(low, high)
        status, new_idx_a = extend_step(tree_a, q_rand)
        if status != "TRAPPED":
            q_target_b = tree_a[new_idx_a][0]
            # Connect 贪心步：令另一棵树持续朝新节点猛冲直到会师或受阻
            while True:
                st_b, new_idx_b = extend_step(tree_b, q_target_b)
                if st_b == "REACHED":
                    path_a = extract_chain(tree_a, new_idx_a)
                    path_b = extract_chain(tree_b, new_idx_b)
                    path_b.reverse()
                    combined = path_a + path_b[1:]
                    if not a_is_start:
                        combined.reverse()
                    raw_path = combined
                    break
                if st_b == "TRAPPED":
                    break
            if raw_path is not None:
                break
        tree_a, tree_b = tree_b, tree_a
        a_is_start = not a_is_start

    if raw_path is None:
        return None

    # 随机捷径剪枝平滑 (Shortcut Smoothing)
    smoothed = [p.copy() for p in raw_path]
    for _ in range(120):
        if len(smoothed) <= 2:
            break
        i, j = sorted(rng.choice(len(smoothed), size=2, replace=False))
        if j > i + 1 and checker.is_segment_valid(smoothed[i], smoothed[j]):
            smoothed = smoothed[: i + 1] + smoothed[j:]
    return smoothed


def main() -> None:
    sim = SO100TabletopSim(enable_cameras=False)
    sim.reset()
    # 将避障挡板竖立在抓取区与托盘区正中间 (x=0.21, y=-0.055, 高 13cm)
    wall_mocap_id = int(sim.model.body("obstacle_wall").mocapid[0])
    sim.data.mocap_pos[wall_mocap_id] = [0.21, -0.055, 0.065]
    mujoco.mj_forward(sim.model, sim.data)

    checker = CSpaceCollisionChecker(sim)
    q_pick = np.array([0.22, 0.88, 0.92, -0.25, 0.0])
    q_place = np.array([-0.68, 0.85, 0.90, -0.20, 0.0])

    direct_ok = checker.is_segment_valid(q_pick, q_place)
    path = plan_rrt_connect(checker, q_pick, q_place)
    sim.close()

    print("==================================================================")
    print("  [第 6 章] 6 轴构型空间 RRT-Connect 双树避障规划实验")
    print("==================================================================")
    print(f"  直接直线插值是否撞上挡板     : {'安全' if direct_ok else '发生严重碰撞 (False)!'}")
    assert not direct_ok and path is not None
    print(f"  RRT-Connect 剪枝后安全路点数 : {len(path)} 个无碰撞关节航点")
    print("  [验证通过] 成功生成翻越中央障碍墙的光滑避障路径！")


if __name__ == "__main__":
    main()
