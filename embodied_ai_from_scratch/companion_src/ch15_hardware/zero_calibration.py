#!/usr/bin/env python3
"""
第 15 章：真机 6 轴机械臂中位标定与旋转极性对齐脚本 (zero_calibration.py)
================================================================================
解决真机组装三大高频工程痛点：
  1. 舵机花键齿装偏半格导致物理零位并非 2048，若硬写死 2048 会令正逆运动学整体歪斜；
  2. 主臂 (Leader) 与从臂 (Follower) 某个关节舵机正反装相反，直接映射会导致关节反向暴走撞机；
  3. 夹爪开合行程未对齐软限位导致闭合时持续堵转烧毁 MOSFET。

标定流程：
  - 第一步：向全臂广播 `0x28 = 0` 卸力指令，人工扶正机械臂至 CONVENTIONS.md 标准零位，采集 `zero_ticks`；
  - 第二步：逐轴沿右手系正向微转约 +15° (+0.26 rad)，根据编码器刻度增减方向自动推导 `polarity` (+1 / -1)；
  - 第三步：导出包含零位、极性、比例尺与安全限位的标准 `joint_calib.json`（同时支持 `--non-interactive`
    无硬件全自动模拟生成，供离线流水线测试与 C++17 部署对齐）。
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import pathlib
import sys
import time
from typing import Any

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from common.kinematics import SO100_JOINT_LIMITS
from sts3215_protocol import (
    BROADCAST_ID,
    GRIPPER_TICKS_PER_METER,
    REG_PRESENT_POSITION,
    TICKS_PER_RAD,
    decode_feedback_response,
    encode_read_data,
    encode_torque_enable,
    rad_to_tick,
    tick_to_rad,
)

JOINT_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)

POSITIVE_MOTION_HINTS = (
    "绕底座 +Z 轴俯视逆时针旋转 (向左摆约 15°)",
    "绕肩部 +Y 轴向前下方俯仰约 15°",
    "绕肘部 +Y 轴继续向前弯曲约 15°",
    "绕腕部 +Y 轴向下低头约 15°",
    "绕腕部 +Z 轴逆时针旋拧约 15°",
    "将平行夹爪双指向外张开至最大行程 (~25mm)",
)

DEFAULT_OUTPUT_PATH = pathlib.Path(__file__).resolve().parent / "config" / "joint_calib.json"


class SerialServoReader:
    """真机串口 STS3215 卸力与当前刻度读取器。"""

    def __init__(self, port: str, baudrate: int = 1_000_000, timeout: float = 0.03) -> None:
        import serial

        self.ser = serial.Serial(port=port, baudrate=baudrate, timeout=timeout)
        time.sleep(0.05)

    def disable_all_torque(self) -> None:
        pkt = encode_torque_enable(BROADCAST_ID, enable=False)
        self.ser.reset_input_buffer()
        self.ser.write(pkt)
        self.ser.flush()
        time.sleep(0.02)

    def read_present_tick(self, servo_id: int) -> int:
        req = encode_read_data(servo_id, REG_PRESENT_POSITION, 6)
        self.ser.reset_input_buffer()
        self.ser.write(req)
        self.ser.flush()
        resp = self.ser.read(12)
        fb = decode_feedback_response(resp, expected_id=servo_id)
        return fb.pos_tick

    def read_all_ticks(self, servo_ids: list[int]) -> list[int]:
        return [self.read_present_tick(sid) for sid in servo_ids]

    def close(self) -> None:
        self.ser.close()


def simulate_calibration_readings() -> tuple[list[int], list[int]]:
    """
    `--non-interactive` 模式下的确定性仿真采样：
      模拟真实装配中常见的“花键微小零点偏差 (±35 ticks)”以及“第 2、4 轴舵机镜像反装 (polarity=-1)”。
    """
    simulated_zero_ticks = [2056, 2028, 2064, 2035, 2048, 1960]
    simulated_polarities = [1, -1, 1, -1, 1, 1]
    # 前 5 轴正向拨动 +0.28 rad (~180 ticks)，第 6 轴夹爪张开 +0.022 m (~880 ticks)
    deltas = [180, 180, 180, 180, 180, 880]
    positive_ticks = [
        z + pol * d for z, pol, d in zip(simulated_zero_ticks, simulated_polarities, deltas)
    ]
    return simulated_zero_ticks, positive_ticks


def compute_calibration_dict(
    arm_role: str,
    port_name: str,
    servo_ids: list[int],
    zero_ticks: list[int],
    positive_ticks: list[int],
    min_delta_ticks: int = 40,
) -> dict[str, Any]:
    """由零位刻度与正向微转刻度自动推导每轴极性、比例尺与安全刻度边界。"""
    polarities: list[int] = []
    ticks_per_unit: list[float] = []
    joints_detail: list[dict[str, Any]] = []

    for idx, jname in enumerate(JOINT_NAMES):
        diff = int(positive_ticks[idx]) - int(zero_ticks[idx])
        if abs(diff) < min_delta_ticks:
            raise ValueError(
                f"关节 #{idx+1} ({jname}) 拨动幅度过小 (|delta|={abs(diff)} < {min_delta_ticks} ticks)，"
                f"无法可靠判定极性，请重新标定并增大拨动角度！"
            )
        pol = 1 if diff > 0 else -1
        scale = GRIPPER_TICKS_PER_METER if idx == 5 else TICKS_PER_RAD
        q_low = float(SO100_JOINT_LIMITS[idx, 0])
        q_high = float(SO100_JOINT_LIMITS[idx, 1])

        t_at_low = rad_to_tick(q_low, zero_tick=zero_ticks[idx], polarity=pol, ticks_per_unit=scale)
        t_at_high = rad_to_tick(q_high, zero_tick=zero_ticks[idx], polarity=pol, ticks_per_unit=scale)

        polarities.append(pol)
        ticks_per_unit.append(round(scale, 6))
        joints_detail.append(
            {
                "index": idx,
                "name": jname,
                "servo_id": int(servo_ids[idx]),
                "zero_tick": int(zero_ticks[idx]),
                "positive_probe_tick": int(positive_ticks[idx]),
                "polarity": pol,
                "unit": "m" if idx == 5 else "rad",
                "ticks_per_unit": round(scale, 6),
                "q_min": q_low,
                "q_max": q_high,
                "tick_range_min": min(t_at_low, t_at_high),
                "tick_range_max": max(t_at_low, t_at_high),
            }
        )

    return {
        "schema_version": "1.0",
        "robot_model": "SO-100-6DoF",
        "arm_role": arm_role,
        "serial_port": port_name,
        "calibrated_at_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "servo_ids": [int(x) for x in servo_ids],
        "zero_ticks": [int(x) for x in zero_ticks],
        "polarities": polarities,
        "ticks_per_unit": ticks_per_unit,
        "q_min": [float(x) for x in SO100_JOINT_LIMITS[:, 0]],
        "q_max": [float(x) for x in SO100_JOINT_LIMITS[:, 1]],
        "joints": joints_detail,
    }


def verify_calibration_payload(calib: dict[str, Any]) -> None:
    """自检标定字典：确保零位刻度精确映射为 0.0 rad/m，且正向探针刻度还原为严格正值。"""
    for item in calib["joints"]:
        q_zero = tick_to_rad(
            item["zero_tick"],
            zero_tick=item["zero_tick"],
            polarity=item["polarity"],
            ticks_per_unit=item["ticks_per_unit"],
        )
        assert abs(q_zero) < 1e-12, f"零位还原非零: {item['name']} -> {q_zero}"

        q_pos = tick_to_rad(
            item["positive_probe_tick"],
            zero_tick=item["zero_tick"],
            polarity=item["polarity"],
            ticks_per_unit=item["ticks_per_unit"],
        )
        assert q_pos > 0.0, f"极性对齐错误: {item['name']} 正向拨动还原为负值 {q_pos}"


def run_interactive_calibration(
    port: str,
    baudrate: int,
    servo_ids: list[int],
) -> tuple[list[int], list[int]]:
    """连接物理机械臂串口，通过终端交互式引导完成中位与逐轴极性采集。"""
    reader = SerialServoReader(port=port, baudrate=baudrate)
    try:
        reader.disable_all_torque()
        print("\n[Step 1/2] 已向全臂广播卸力指令 (Torque=0)。")
        print("请徒手将机械臂扶正至 CONVENTIONS.md 标准竖直零位（夹爪自然完全闭合）。")
        input("扶稳后请按 [Enter] 键锁存 6 轴机械中位刻度...")
        zero_ticks = reader.read_all_ticks(servo_ids)
        print(f"  -> 已锁存中位刻度 zero_ticks = {zero_ticks}")

        positive_ticks: list[int] = []
        print("\n[Step 2/2] 开始逐轴旋转极性对齐 (每轴完成后可松回中位)：")
        for idx, (sid, jname) in enumerate(zip(servo_ids, JOINT_NAMES)):
            print(f"  * 关节 #{idx+1} [{jname}, ID={sid}]: 请 {POSITIVE_MOTION_HINTS[idx]}")
            input("    保持该正向偏转姿态并按 [Enter] 采样...")
            pt = reader.read_present_tick(sid)
            positive_ticks.append(pt)
            print(f"    -> 采样刻度 = {pt} (相对零位增量 = {pt - zero_ticks[idx]:+d})")
        return zero_ticks, positive_ticks
    finally:
        reader.close()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="SO-100 真机 6 轴零位标定与极性对齐工具")
    parser.add_argument("--port", type=str, default="/dev/so100_follower", help="串口设备路径 (如 /dev/so100_follower 或 COM5)")
    parser.add_argument("--baudrate", type=int, default=1_000_000, help="STS3215 总线波特率 (默认 1Mbps)")
    parser.add_argument("--role", type=str, default="follower", choices=["leader", "follower"], help="标定臂角色")
    parser.add_argument("--output", type=str, default=str(DEFAULT_OUTPUT_PATH), help="输出 joint_calib.json 路径")
    parser.add_argument(
        "--non-interactive",
        action="store_true",
        help="无硬件非交互模拟模式：自动生成并校验标准 joint_calib.json",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    servo_ids = [1, 2, 3, 4, 5, 6]
    out_path = pathlib.Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    if args.non_interactive:
        zero_ticks, positive_ticks = simulate_calibration_readings()
        port_tag = "simulated://sts3215_bus"
    else:
        zero_ticks, positive_ticks = run_interactive_calibration(
            port=args.port,
            baudrate=args.baudrate,
            servo_ids=servo_ids,
        )
        port_tag = args.port

    calib_data = compute_calibration_dict(
        arm_role=args.role,
        port_name=port_tag,
        servo_ids=servo_ids,
        zero_ticks=zero_ticks,
        positive_ticks=positive_ticks,
    )
    verify_calibration_payload(calib_data)

    out_path.write_text(json.dumps(calib_data, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"[ZeroCalib] 6 轴零位与极性标定完成，已写入: {out_path}")
    print(f"  - zero_ticks : {calib_data['zero_ticks']}")
    print(f"  - polarities : {calib_data['polarities']}")


if __name__ == "__main__":
    main()
