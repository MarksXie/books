"""
SO-100 桌面操作统一 MuJoCo 物理仿真环境封装 (SO100TabletopSim)
支持：
  - 500Hz 底层物理步进与任意控制节拍 (如 30Hz / 50Hz 视觉策略节拍 frame_skip=10)
  - 无头离屏双视角 RGB 相机渲染 (`top_cam` 全局相机 + `wrist_cam` 腕部眼在手上相机)
  - 随机重置红色目标方块位置、查询真值坐标与检测抓取入盘成功条件
"""

from __future__ import annotations

import pathlib
from typing import Any

import mujoco
import numpy as np

from .kinematics import SO100_JOINT_LIMITS

DEFAULT_XML_PATH = pathlib.Path(__file__).resolve().parent.parent / "models" / "so100_tabletop.xml"


class SO100TabletopSim:
    """面向控制、强化学习、模仿学习与 HIL 联调的统一 SO-100 仿真器封装。"""

    ARM_JOINT_NAMES = (
        "shoulder_pan",
        "shoulder_lift",
        "elbow_flex",
        "wrist_flex",
        "wrist_roll",
    )
    ALL_CTRL_COUNT = 6  # 5 臂身关节 + 1 夹爪开合

    def __init__(
        self,
        xml_path: str | pathlib.Path = DEFAULT_XML_PATH,
        image_width: int = 128,
        image_height: int = 128,
        enable_cameras: bool = False,
    ) -> None:
        self.xml_path = pathlib.Path(xml_path)
        self.model = mujoco.MjModel.from_xml_path(str(self.xml_path))
        self.data = mujoco.MjData(self.model)

        self.image_width = image_width
        self.image_height = image_height
        self.enable_cameras = enable_cameras
        self._renderer: mujoco.Renderer | None = None
        if enable_cameras:
            self._renderer = mujoco.Renderer(self.model, height=image_height, width=image_width)

        self.arm_qpos_indices = np.array(
            [self.model.jnt_qposadr[self.model.joint(name).id] for name in self.ARM_JOINT_NAMES],
            dtype=np.int32,
        )
        self.arm_qvel_indices = np.array(
            [self.model.jnt_dofadr[self.model.joint(name).id] for name in self.ARM_JOINT_NAMES],
            dtype=np.int32,
        )
        self.gripper_qpos_idx = int(self.model.jnt_qposadr[self.model.joint("gripper_left").id])
        self.gripper_qvel_idx = int(self.model.jnt_dofadr[self.model.joint("gripper_left").id])
        self.cube_qpos_adr = int(self.model.jnt_qposadr[self.model.joint("red_cube_joint").id])

        self.tcp_site_id = int(self.model.site("tcp").id)
        self.cube_site_id = int(self.model.site("cube_center").id)
        self.tray_site_id = int(self.model.site("tray_target").id)

    def close(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None

    def reset(
        self,
        rng: np.random.Generator | None = None,
        cube_xy: tuple[float, float] | None = None,
        home_q: np.ndarray | None = None,
    ) -> dict[str, Any]:
        """重置机械臂到舒适待命姿态，并将红木块放置于桌面工作区。"""
        mujoco.mj_resetData(self.model, self.data)

        if home_q is None:
            # 标准俯视待命姿态 (肘部自然弯曲，夹爪张开 0.022 m)
            init_ctrl = np.array([0.0, 0.35, 0.90, 0.45, 0.0, 0.022], dtype=np.float64)
        else:
            init_ctrl = np.asarray(home_q, dtype=np.float64).ravel()[:6].copy()

        self.data.qpos[self.arm_qpos_indices] = init_ctrl[:5]
        self.data.qpos[self.gripper_qpos_idx] = init_ctrl[5]
        self.data.qpos[self.gripper_qpos_idx + 1] = init_ctrl[5]
        self.data.ctrl[:6] = init_ctrl

        if cube_xy is not None:
            cx, cy = float(cube_xy[0]), float(cube_xy[1])
        elif rng is not None:
            cx = float(rng.uniform(0.18, 0.26))
            cy = float(rng.uniform(0.02, 0.11))
        else:
            cx, cy = 0.22, 0.05

        # 设置 freejoint [x, y, z, qw, qx, qy, qz]
        self.data.qpos[self.cube_qpos_adr : self.cube_qpos_adr + 7] = [
            cx,
            cy,
            0.0155,
            1.0,
            0.0,
            0.0,
            0.0,
        ]
        mujoco.mj_forward(self.model, self.data)
        return self.get_observation()

    def get_joint_pos6(self) -> np.ndarray:
        """返回 6 维当前位置反馈 [q1..q5 (rad), gripper (m)]。"""
        q_arm = self.data.qpos[self.arm_qpos_indices]
        q_grip = self.data.qpos[self.gripper_qpos_idx : self.gripper_qpos_idx + 1]
        return np.concatenate([q_arm, q_grip]).astype(np.float64)

    def get_joint_vel6(self) -> np.ndarray:
        """返回 6 维当前速度反馈 [dq1..dq5 (rad/s), dgripper (m/s)]。"""
        dq_arm = self.data.qvel[self.arm_qvel_indices]
        dq_grip = self.data.qvel[self.gripper_qvel_idx : self.gripper_qvel_idx + 1]
        return np.concatenate([dq_arm, dq_grip]).astype(np.float64)

    def get_tcp_pose(self) -> tuple[np.ndarray, np.ndarray]:
        """返回 MuJoCo 内部计算的 TCP 世界位置 (3,) 与旋转矩阵 (3, 3)。"""
        pos = self.data.site_xpos[self.tcp_site_id].copy()
        rot = self.data.site_xmat[self.tcp_site_id].reshape(3, 3).copy()
        return pos, rot

    def get_cube_pos(self) -> np.ndarray:
        return self.data.site_xpos[self.cube_site_id].copy()

    def get_tray_pos(self) -> np.ndarray:
        return self.data.site_xpos[self.tray_site_id].copy()

    def render_camera(self, camera_name: str = "top_cam") -> np.ndarray:
        """离屏渲染指定相机 RGB 图像，返回 uint8 数组 (H, W, 3)。"""
        if self._renderer is None:
            self._renderer = mujoco.Renderer(
                self.model, height=self.image_height, width=self.image_width
            )
        self._renderer.update_scene(self.data, camera=camera_name)
        return self._renderer.render().copy()

    def get_observation(self) -> dict[str, Any]:
        obs: dict[str, Any] = {
            "qpos": self.get_joint_pos6(),
            "qvel": self.get_joint_vel6(),
            "tcp_pos": self.data.site_xpos[self.tcp_site_id].copy(),
            "cube_pos": self.get_cube_pos(),
            "tray_pos": self.get_tray_pos(),
            "time": float(self.data.time),
        }
        if self.enable_cameras:
            obs["top_rgb"] = self.render_camera("top_cam")
            obs["wrist_rgb"] = self.render_camera("wrist_cam")
        return obs

    def step_position_ctrl(self, target_q6: np.ndarray, n_substeps: int = 10) -> dict[str, Any]:
        """
        下发 6 轴位置伺服目标并推进 n_substeps 个物理步 (默认 dt=0.002s * 10 = 0.02s -> 50Hz 策略周期)。
        """
        cmd = np.asarray(target_q6, dtype=np.float64).ravel()[:6]
        cmd = np.clip(cmd, SO100_JOINT_LIMITS[:, 0], SO100_JOINT_LIMITS[:, 1])
        self.data.ctrl[:6] = cmd
        for _ in range(n_substeps):
            mujoco.mj_step(self.model, self.data)
        return self.get_observation()

    def is_cube_lifted(self, threshold_z: float = 0.055) -> bool:
        """判定红色木块是否已被成功抓离桌面超过阈值高度 (桌面木块初始中心 z=0.015m)。"""
        return float(self.get_cube_pos()[2]) > threshold_z

    def is_cube_in_tray(self) -> bool:
        """判定红色木块是否已落入蓝色收纳托盘内部区域。"""
        c_pos = self.get_cube_pos()
        t_pos = self.get_tray_pos()
        xy_dist = float(np.linalg.norm(c_pos[:2] - t_pos[:2]))
        return xy_dist < 0.048 and 0.010 < float(c_pos[2]) < 0.050
