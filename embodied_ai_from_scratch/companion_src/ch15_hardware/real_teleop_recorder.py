#!/usr/bin/env python3
"""
第 15 章：真机主从双臂遥操作 + 双 UVC 相机锁定手动曝光 50Hz 同步录制 HDF5 脚本
================================================================================
工业级真机采数核心机制：
  1. 主从同构零耦合遥操作：
     - 主臂 (Leader) 广播卸力 (Torque=0)，操作者握持主臂夹爪自然完成抓取示范；
     - 每个 50Hz (20ms) 严格周期内：读取主臂 6 轴刻度 -> 经主臂标定表还原为统一右手系物理关节角 `action`
       -> 施加软限位与单步最大斜率保护 -> 经从臂标定表换算刻度并以单帧 `SYNC_WRITE 0x83` 驱动从臂 (Follower)；
     - 同时读取从臂实际反馈状态作为 `observations/qpos` 与差分角速度 `observations/qvel`（忠实记录跟随滞后！）。
  2. 双 UVC 相机曝光与白平衡硬件锁定：
     - 显式关闭自动曝光 (Auto-Exposure -> Manual) 与自动白平衡 (Auto-WB -> Off)，消除日光灯频闪与阴影引发的策略分布漂移。
  3. 数据格式与第 12 章 `scripted_expert_collector.py` 100% 兼容：
     - 生成的 HDF5 文件可直接无缝投入 ACT / Diffusion Policy / SmolVLA 训练流水线。
  4. 内置 `--mock` 全链路无硬件仿真验证模式：在无双臂与无摄像头机器上完整跑通协议帧收发、图像生成、50Hz 定时录制与 HDF5 验收！
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import sys
import time
from typing import Protocol

import h5py
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from common.kinematics import SO100_JOINT_LIMITS
from sts3215_protocol import (
    BROADCAST_ID,
    GRIPPER_TICKS_PER_METER,
    JointAxisCalib,
    REG_PRESENT_POSITION,
    TICKS_PER_RAD,
    decode_feedback_response,
    decode_sync_write_targets,
    default_so100_calibs,
    encode_feedback_response,
    encode_read_data,
    encode_sync_write_6axis,
    encode_torque_enable,
    joints_to_ticks,
    ticks_to_joints,
)

DEFAULT_OUTPUT_HDF5 = pathlib.Path(__file__).resolve().parent / "data" / "real_teleop_demos.hdf5"
DEFAULT_INSTRUCTION = "pick red cube and place into blue tray"


class ArmBusInterface(Protocol):
    """主臂/从臂串口总线统一抽象接口（物理串口与 Mock 虚拟总线共用）。"""

    def set_torque(self, enable: bool) -> None: ...
    def read_joints(self) -> np.ndarray: ...
    def write_joints(self, target_q6: np.ndarray) -> None: ...
    def close(self) -> None: ...


class CameraRigInterface(Protocol):
    """双视角同步抓拍抽象接口（物理 UVC 相机与 Mock 合成相机共用）。"""

    def grab_pair(self) -> tuple[np.ndarray, np.ndarray]: ...
    def close(self) -> None: ...


def load_axis_calibs(calib_json_path: str | pathlib.Path | None) -> list[JointAxisCalib]:
    """从 `joint_calib.json` 加载 6 轴零位与极性表；若未指定则回退至标准中位参数。"""
    if calib_json_path is None:
        return default_so100_calibs()
    p = pathlib.Path(calib_json_path)
    if not p.is_file():
        return default_so100_calibs()

    payload = json.loads(p.read_text(encoding="utf-8"))
    calibs: list[JointAxisCalib] = []
    for i in range(6):
        default_scale = GRIPPER_TICKS_PER_METER if i == 5 else TICKS_PER_RAD
        scale_list = payload.get("ticks_per_unit", [default_scale] * 6)
        calibs.append(
            JointAxisCalib(
                servo_id=int(payload["servo_ids"][i]),
                zero_tick=int(payload["zero_ticks"][i]),
                polarity=int(payload["polarities"][i]),
                ticks_per_unit=float(scale_list[i]),
            )
        )
    return calibs


class PhysicalSts3215ArmBus:
    """基于 PySerial 1Mbps 的物理 SO-100 6 轴总线读写器。"""

    def __init__(self, port: str, calibs: list[JointAxisCalib], baudrate: int = 1_000_000) -> None:
        import serial

        self.calibs = calibs
        self.servo_ids = [c.servo_id for c in calibs]
        self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=0.008)
        time.sleep(0.03)

    def set_torque(self, enable: bool) -> None:
        pkt = encode_torque_enable(BROADCAST_ID, enable=enable)
        self.ser.write(pkt)
        self.ser.flush()

    def read_joints(self) -> np.ndarray:
        ticks: list[int] = []
        for sid in self.servo_ids:
            self.ser.reset_input_buffer()
            self.ser.write(encode_read_data(sid, REG_PRESENT_POSITION, 6))
            resp = self.ser.read(12)
            fb = decode_feedback_response(resp, expected_id=sid)
            ticks.append(fb.pos_tick)
        return np.array(ticks_to_joints(ticks, self.calibs), dtype=np.float64)

    def write_joints(self, target_q6: np.ndarray) -> None:
        goal_ticks = joints_to_ticks(target_q6.tolist(), self.calibs)
        frame = encode_sync_write_6axis(self.servo_ids, goal_ticks, goal_speeds=2800, goal_accels=80)
        self.ser.write(frame)
        self.ser.flush()

    def close(self) -> None:
        self.set_torque(False)
        self.ser.close()


class MockSts3215ArmBus:
    """
    字节级全真模拟主/从舵机总线：
      即使是 `--mock` 模式，每次读写也真实走完 `encode_sync_write_6axis` -> `decode_sync_write_targets`
      与 `encode_feedback_response` -> `decode_feedback_response` 的完整二进制协议栈！
    """

    def __init__(self, role: str, calibs: list[JointAxisCalib]) -> None:
        self.role = role
        self.calibs = calibs
        self.servo_ids = [c.servo_id for c in calibs]
        self.torque_enabled = False
        self._sim_ticks = [c.zero_tick for c in calibs]
        self._phase_t = 0.0

    def set_torque(self, enable: bool) -> None:
        _ = encode_torque_enable(BROADCAST_ID, enable=enable)
        self.torque_enabled = enable

    def step_human_hand_demo(self, dt: float) -> None:
        """仅主臂调用：模拟人工握持主臂平滑完成一次伸出 -> 抓取闭合 -> 抬起移至托盘 -> 释放轨迹。"""
        self._phase_t += dt
        w = 2.0 * math.pi * 0.35 * self._phase_t
        demo_q6 = [
            0.35 * math.sin(w),
            0.40 + 0.25 * math.sin(w * 0.8),
            0.85 - 0.20 * math.cos(w * 0.8),
            0.42 + 0.15 * math.sin(w),
            0.10 * math.cos(w),
            0.013 + 0.011 * math.cos(w),
        ]
        self._sim_ticks = joints_to_ticks(demo_q6, self.calibs)

    def read_joints(self) -> np.ndarray:
        decoded_ticks: list[int] = []
        for idx, sid in enumerate(self.servo_ids):
            raw_resp = encode_feedback_response(sid, pos_tick=self._sim_ticks[idx], speed_ticks_per_s=120)
            fb = decode_feedback_response(raw_resp, expected_id=sid)
            decoded_ticks.append(fb.pos_tick)
        return np.array(ticks_to_joints(decoded_ticks, self.calibs), dtype=np.float64)

    def write_joints(self, target_q6: np.ndarray) -> None:
        goal_ticks = joints_to_ticks(target_q6.tolist(), self.calibs)
        tx_frame = encode_sync_write_6axis(self.servo_ids, goal_ticks, goal_speeds=2800, goal_accels=80)
        parsed = decode_sync_write_targets(tx_frame)
        if self.torque_enabled:
            for idx, sid in enumerate(self.servo_ids):
                # 模拟物理从臂一阶机电伺服跟随滞后 (alpha = 0.45)
                target_t = parsed[sid]["pos_tick"]
                self._sim_ticks[idx] = int(round(self._sim_ticks[idx] + 0.45 * (target_t - self._sim_ticks[idx])))

    def close(self) -> None:
        self.set_torque(False)


class PhysicalDualUvcRig:
    """锁定手动曝光与手动白平衡的双 UVC 工业/消费级摄像头采集组 (依赖 opencv-python，按需延迟导入)。"""

    def __init__(
        self,
        top_dev: int | str,
        wrist_dev: int | str,
        image_size: int = 96,
        exposure_val: float = -6.0,
    ) -> None:
        import cv2  # 仅在连接真机 UVC 摄像头时导入 cv2

        self._cv2 = cv2
        self.image_size = image_size
        self.cap_top = self._open_and_lock_camera(top_dev, exposure_val)
        self.cap_wrist = self._open_and_lock_camera(wrist_dev, exposure_val)

    def _open_and_lock_camera(self, dev: int | str, exposure_val: float):
        cv2 = self._cv2
        cap = cv2.VideoCapture(dev)
        if not cap.isOpened():
            raise RuntimeError(f"无法打开 UVC 相机设备: {dev}")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 320)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
        cap.set(cv2.CAP_PROP_FPS, 60)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        # Linux V4L2 下 AUTO_EXPOSURE=1 为 Manual Mode (Windows DirectShow 下设为 0.25 并锁定负指数曝光值)
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        cap.set(cv2.CAP_PROP_EXPOSURE, float(exposure_val))
        cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        cap.set(cv2.CAP_PROP_WB_TEMPERATURE, 4600)
        return cap

    def _read_rgb_resized(self, cap) -> np.ndarray:
        cv2 = self._cv2
        ok, bgr = cap.read()
        if not ok or bgr is None:
            raise RuntimeError("UVC 相机掉帧或断连！")
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        return cv2.resize(rgb, (self.image_size, self.image_size), interpolation=cv2.INTER_AREA)

    def grab_pair(self) -> tuple[np.ndarray, np.ndarray]:
        return self._read_rgb_resized(self.cap_top), self._read_rgb_resized(self.cap_wrist)

    def close(self) -> None:
        self.cap_top.release()
        self.cap_wrist.release()


class MockDualUvcRig:
    """无摄像头环境下的确定性合成双视角 RGB 相机流 (与关节姿态联动变化)。"""

    def __init__(self, image_size: int = 96) -> None:
        self.image_size = image_size
        self._frame_idx = 0

    def grab_pair(self) -> tuple[np.ndarray, np.ndarray]:
        s = self.image_size
        self._frame_idx += 1
        top = np.full((s, s, 3), 215, dtype=np.uint8)
        wrist = np.full((s, s, 3), 195, dtype=np.uint8)

        # 绘制蓝色收纳托盘与随时间平滑移动的红色木块特征块
        top[15:35, 60:82] = np.array([45, 110, 210], dtype=np.uint8)
        cx = int(30 + 22 * (0.5 + 0.5 * math.sin(0.08 * self._frame_idx)))
        cy = int(45 + 15 * math.cos(0.08 * self._frame_idx))
        top[cy - 6 : cy + 6, cx - 6 : cx + 6] = np.array([220, 45, 45], dtype=np.uint8)

        wx = int(s // 2 + 12 * math.sin(0.10 * self._frame_idx))
        wrist[s // 2 - 10 : s // 2 + 10, wx - 10 : wx + 10] = np.array([220, 50, 50], dtype=np.uint8)
        return top, wrist

    def close(self) -> None:
        return None


def apply_teleop_safety_clamp(
    desired_q6: np.ndarray,
    prev_cmd_q6: np.ndarray,
    dt: float,
    max_vel_rad_s: float = 2.2,
) -> np.ndarray:
    """主从映射防鞭击护栏：软限位裁剪 + 单步最大角速度斜率限制。"""
    clamped = np.clip(desired_q6, SO100_JOINT_LIMITS[:, 0], SO100_JOINT_LIMITS[:, 1])
    max_delta = np.full(6, max_vel_rad_s * dt, dtype=np.float64)
    max_delta[5] = 0.08 * dt  # 夹爪最大线速度 0.08 m/s
    delta = np.clip(clamped - prev_cmd_q6, -max_delta, max_delta)
    return prev_cmd_q6 + delta


def save_episode_hdf5(
    h5f: h5py.File,
    ep_idx: int,
    ep_data: dict[str, np.ndarray],
    instruction: str,
) -> None:
    """严格按第 12 章 LeRobot / ALOHA 兼容 Schema 写入单条真机遥操作轨迹。"""
    grp = h5f.create_group(f"episode_{ep_idx:04d}")
    obs_grp = grp.create_group("observations")
    img_grp = obs_grp.create_group("images")

    obs_grp.create_dataset("qpos", data=ep_data["qpos"], dtype="float32")
    obs_grp.create_dataset("qvel", data=ep_data["qvel"], dtype="float32")
    img_grp.create_dataset("top_cam", data=ep_data["top_cam"], dtype="uint8", compression="gzip", compression_opts=2)
    img_grp.create_dataset("wrist_cam", data=ep_data["wrist_cam"], dtype="uint8", compression="gzip", compression_opts=2)
    grp.create_dataset("action", data=ep_data["action"], dtype="float32")

    dt_str = h5py.string_dtype(encoding="utf-8")
    ds_lang = grp.create_dataset("language_instruction", shape=(), dtype=dt_str)
    ds_lang[()] = instruction


def record_teleop_dataset(
    output_path: pathlib.Path,
    num_episodes: int,
    steps_per_episode: int,
    control_hz: int,
    image_size: int,
    instruction: str,
    mock_mode: bool,
    leader_port: str = "/dev/so100_leader",
    follower_port: str = "/dev/so100_follower",
    leader_calib_path: str | None = None,
    follower_calib_path: str | None = None,
    top_cam_dev: str = "0",
    wrist_cam_dev: str = "2",
) -> pathlib.Path:
    dt = 1.0 / float(control_hz)
    leader_calibs = load_axis_calibs(leader_calib_path)
    follower_calibs = load_axis_calibs(follower_calib_path)

    if mock_mode:
        leader: ArmBusInterface = MockSts3215ArmBus("leader", leader_calibs)
        follower: ArmBusInterface = MockSts3215ArmBus("follower", follower_calibs)
        cameras: CameraRigInterface = MockDualUvcRig(image_size=image_size)
    else:
        leader = PhysicalSts3215ArmBus(leader_port, leader_calibs)
        follower = PhysicalSts3215ArmBus(follower_port, follower_calibs)
        top_arg: int | str = int(top_cam_dev) if top_cam_dev.isdigit() else top_cam_dev
        wrist_arg: int | str = int(wrist_cam_dev) if wrist_cam_dev.isdigit() else wrist_cam_dev
        cameras = PhysicalDualUvcRig(top_arg, wrist_arg, image_size=image_size)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    leader.set_torque(False)   # 主臂全程卸力供人手轻柔拖动
    follower.set_torque(True)  # 从臂力矩使能实时复刻主臂动作

    try:
        with h5py.File(output_path, "w") as h5f:
            h5f.attrs["robot_name"] = "SO-100-6DoF"
            h5f.attrs["control_hz"] = int(control_hz)
            h5f.attrs["image_height"] = int(image_size)
            h5f.attrs["image_width"] = int(image_size)
            h5f.attrs["language_instruction"] = instruction
            h5f.attrs["collection_mode"] = "mock_teleop" if mock_mode else "real_leader_follower"

            for ep in range(num_episodes):
                qpos_buf: list[np.ndarray] = []
                qvel_buf: list[np.ndarray] = []
                action_buf: list[np.ndarray] = []
                top_buf: list[np.ndarray] = []
                wrist_buf: list[np.ndarray] = []

                prev_follower_q = follower.read_joints()
                prev_cmd_q = prev_follower_q.copy()
                t_ep_start = time.perf_counter()

                for step in range(steps_per_episode):
                    t_tick_deadline = t_ep_start + (step + 1) * dt

                    if isinstance(leader, MockSts3215ArmBus):
                        leader.step_human_hand_demo(dt)

                    # 1. 同步采样从臂本体状态与双视角图像 o_t
                    curr_follower_q = follower.read_joints()
                    curr_follower_dq = (curr_follower_q - prev_follower_q) / dt if step > 0 else np.zeros(6)
                    top_rgb, wrist_rgb = cameras.grab_pair()

                    # 2. 读取主臂目标姿态并经安全护栏下发至从臂 a_t
                    leader_desired_q = leader.read_joints()
                    safe_cmd_q = apply_teleop_safety_clamp(leader_desired_q, prev_cmd_q, dt=dt)
                    follower.write_joints(safe_cmd_q)

                    qpos_buf.append(curr_follower_q.astype(np.float32))
                    qvel_buf.append(curr_follower_dq.astype(np.float32))
                    action_buf.append(safe_cmd_q.astype(np.float32))
                    top_buf.append(top_rgb.astype(np.uint8))
                    wrist_buf.append(wrist_rgb.astype(np.uint8))

                    prev_follower_q = curr_follower_q
                    prev_cmd_q = safe_cmd_q

                    # 真机模式下严格对齐 50Hz (20ms) 硬件采样节拍；Mock 模式下保留微睡眠加速回归验证
                    if not mock_mode:
                        rem = t_tick_deadline - time.perf_counter()
                        if rem > 0.0:
                            time.sleep(rem)

                ep_dict = {
                    "qpos": np.stack(qpos_buf, axis=0),
                    "qvel": np.stack(qvel_buf, axis=0),
                    "action": np.stack(action_buf, axis=0),
                    "top_cam": np.stack(top_buf, axis=0),
                    "wrist_cam": np.stack(wrist_buf, axis=0),
                }
                save_episode_hdf5(h5f, ep, ep_dict, instruction=instruction)
                print(
                    f"[TeleopRecorder] 已录制 Episode {ep+1:02d}/{num_episodes:02d} "
                    f"(T={steps_per_episode}, Hz={control_hz}, mock={mock_mode})"
                )

            h5f.attrs["num_episodes"] = int(num_episodes)
    finally:
        cameras.close()
        follower.close()
        leader.close()

    # 写盘后立即重新打开验证 HDF5 完整性
    with h5py.File(output_path, "r") as check_f:
        assert int(check_f.attrs["num_episodes"]) == num_episodes
        ep0 = check_f["episode_0000"]
        assert ep0["action"].shape == (steps_per_episode, 6)
        assert ep0["observations/qpos"].shape == (steps_per_episode, 6)
        assert ep0["observations/images/top_cam"].shape == (steps_per_episode, image_size, image_size, 3)

    size_kb = output_path.stat().st_size / 1024.0
    print(f"[TeleopRecorder] 录制与 HDF5 完整性核验通过！输出文件: {output_path} ({size_kb:.1f} KB)")
    return output_path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 真机主从双臂遥操作 + 双相机 50Hz HDF5 录制工具")
    parser.add_argument("--output", type=str, default=str(DEFAULT_OUTPUT_HDF5), help="输出 HDF5 路径")
    parser.add_argument("--episodes", type=int, default=2, help="录制回合数")
    parser.add_argument("--steps", type=int, default=60, help="每回合采样时间步数 (50Hz 下 250 步=5秒)")
    parser.add_argument("--hz", type=int, default=50, help="同步采样与控制频率 (默认: 50Hz)")
    parser.add_argument("--image-size", type=int, default=96, help="图像保存分辨率 (默认: 96)")
    parser.add_argument("--instruction", type=str, default=DEFAULT_INSTRUCTION, help="语言任务指令")
    parser.add_argument("--leader-port", type=str, default="/dev/so100_leader", help="主臂串口设备")
    parser.add_argument("--follower-port", type=str, default="/dev/so100_follower", help="从臂串口设备")
    parser.add_argument("--leader-calib", type=str, default=None, help="主臂 joint_calib.json 路径")
    parser.add_argument("--follower-calib", type=str, default=None, help="从臂 joint_calib.json 路径")
    parser.add_argument("--top-cam", type=str, default="0", help="全局俯视 UVC 相机设备索引或路径")
    parser.add_argument("--wrist-cam", type=str, default="2", help="腕部 UVC 相机设备索引或路径")
    parser.add_argument("--mock", action="store_true", help="启用无硬件全链路字节协议与合成相机模拟录制验证")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    record_teleop_dataset(
        output_path=pathlib.Path(args.output),
        num_episodes=args.episodes,
        steps_per_episode=args.steps,
        control_hz=args.hz,
        image_size=args.image_size,
        instruction=args.instruction,
        mock_mode=args.mock,
        leader_port=args.leader_port,
        follower_port=args.follower_port,
        leader_calib_path=args.leader_calib,
        follower_calib_path=args.follower_calib,
        top_cam_dev=args.top_cam,
        wrist_cam_dev=args.wrist_cam,
    )


if __name__ == "__main__":
    main()
