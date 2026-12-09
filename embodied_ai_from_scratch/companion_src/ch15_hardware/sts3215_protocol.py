#!/usr/bin/env python3
"""
第 15 章：飞特 STS3215 串口总线舵机完整字节级协议编解码器 (sts3215_protocol.py)
================================================================================
严格对齐 C++17 硬实时驱动后端 `deploy_cpp/include/embodied/hal_sts3215_serial.hpp`：
  1. 帧格式: [0xFF] [0xFF] [ID] [Length] [Instruction/Error] [Param_1 ... Param_M] [Checksum]
     - Length   = M + 2
     - Checksum = (~(ID + Length + Instruction + sum(Params))) & 0xFF
  2. 支持核心指令:
     - `PING (0x01)`       : 总线在线探测
     - `READ_DATA (0x02)`  : 任意寄存器连续读取 (如从 0x38 读取位置/速度/负载)
     - `WRITE_DATA (0x03)` : 单轴或广播写寄存器 (如 0x28 上力/紧急卸力)
     - `SYNC_WRITE (0x83)` : 单帧广播同步写 6 轴目标位置 (0~4095)、速度与加速度，彻底消除轮询延迟
  3. 弧度/行程 <-> 12-bit 磁编码器刻度 (0~4095) 双向换算，内置每轴独立零位偏移与正反装极性映射。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

HEADER_BYTE = 0xFF
BROADCAST_ID = 0xFE

# 标准飞特 STS 协议指令码
INSTR_PING = 0x01
INSTR_READ_DATA = 0x02
INSTR_WRITE_DATA = 0x03
INSTR_REG_WRITE = 0x04
INSTR_ACTION = 0x05
INSTR_SYNC_WRITE = 0x83

# STS3215 SRAM 核心控制与反馈寄存器首地址
REG_TORQUE_ENABLE = 0x28     # 40 (1B): 0=卸力自由拖动, 1=力矩锁死使能
REG_ACC = 0x29               # 41 (1B): 目标加速度 (0~254, 单位 100 step/s^2)
REG_GOAL_POSITION = 0x2A     # 42 (2B): 目标位置 (0~4095), 紧跟运行时间 0x2C(2B) 与目标速度 0x2E(2B)
REG_GOAL_TIME = 0x2C         # 44 (2B): 定位运行时间 (ms)
REG_GOAL_SPEED = 0x2E        # 46 (2B): 目标最高运行速度 (step/s)
REG_PRESENT_POSITION = 0x38  # 56 (2B): 当前位置, 紧跟当前速度 0x3A(2B), 当前负载 0x3C(2B), 电压 0x3E(1B), 温度 0x3F(1B)

MAX_TICK = 4095
DEFAULT_ZERO_TICK = 2048
TICKS_PER_RAD = 4096.0 / (2.0 * math.pi)
RAD_PER_TICK = (2.0 * math.pi) / 4096.0
GRIPPER_TICKS_PER_METER = 40000.0  # 夹爪 0.026m 行程映射约 1040 步进刻度


@dataclass(frozen=True)
class JointAxisCalib:
    """单轴零位与旋转极性标定参数。"""

    servo_id: int
    zero_tick: int = DEFAULT_ZERO_TICK
    polarity: int = 1
    ticks_per_unit: float = TICKS_PER_RAD


@dataclass(frozen=True)
class ServoFeedback:
    """单颗 STS3215 舵机实时状态解包结果。"""

    servo_id: int
    error_bits: int
    pos_tick: int
    speed_ticks_per_s: int
    load_ratio: float
    voltage_v: float | None = None
    temperature_c: int | None = None


def compute_checksum(body_from_id: bytes | bytearray | Sequence[int]) -> int:
    """计算飞特总线校验和: ~(ID + Length + Instr/Err + sum(Params)) & 0xFF。"""
    total = sum(int(b) & 0xFF for b in body_from_id)
    return (~total) & 0xFF


def verify_frame(frame: bytes | bytearray) -> bool:
    """验证完整字节帧的包头、声明长度与末尾校验和是否 100% 合法。"""
    if len(frame) < 6:
        return False
    if frame[0] != HEADER_BYTE or frame[1] != HEADER_BYTE:
        return False
    declared_len = frame[3]
    if declared_len + 4 != len(frame):
        return False
    expected_cksum = compute_checksum(frame[2:-1])
    return frame[-1] == expected_cksum


def pack_u16_le(value: int) -> bytes:
    """将无符号 16 位整数打包为小端双字节 [Low, High]。"""
    v = max(0, min(int(value), 0xFFFF))
    return bytes((v & 0xFF, (v >> 8) & 0xFF))


def unpack_u16_le(low: int, high: int) -> int:
    """从小端双字节还原无符号 16 位整数。"""
    return (int(low) & 0xFF) | ((int(high) & 0xFF) << 8)


def encode_sign_magnitude_16(value: int, sign_bit: int = 15) -> int:
    """将有符号整数编码为飞特舵机专用的原码符号-幅值 (Sign-Magnitude) 16 位无符号字。"""
    mask = (1 << sign_bit) - 1
    mag = min(abs(int(value)), mask)
    if value < 0:
        return mag | (1 << sign_bit)
    return mag


def decode_sign_magnitude_16(raw_word: int, sign_bit: int = 15) -> int:
    """解码飞特舵机速度 (Bit15 符号) 或负载 (Bit10 符号) 的原码有符号值。"""
    mask = (1 << sign_bit) - 1
    mag = int(raw_word) & mask
    if (int(raw_word) & (1 << sign_bit)) != 0:
        return -mag
    return mag


def rad_to_tick(
    angle_or_stroke: float,
    zero_tick: int = DEFAULT_ZERO_TICK,
    polarity: int = 1,
    ticks_per_unit: float = TICKS_PER_RAD,
) -> int:
    """将关节弧度 (或夹爪开合米数) 转换为 [0, 4095] 舵机目标刻度。"""
    sign = 1.0 if polarity >= 0 else -1.0
    raw = float(zero_tick) + sign * float(angle_or_stroke) * float(ticks_per_unit)
    rounded = int(round(raw))
    return max(0, min(rounded, MAX_TICK))


def tick_to_rad(
    tick: int,
    zero_tick: int = DEFAULT_ZERO_TICK,
    polarity: int = 1,
    ticks_per_unit: float = TICKS_PER_RAD,
) -> float:
    """将 [0, 4095] 舵机编码器刻度还原为物理关节弧度 (或夹爪米数)。"""
    sign = 1.0 if polarity >= 0 else -1.0
    delta = float(int(tick) - int(zero_tick))
    return (sign * delta) / float(ticks_per_unit)


def joints_to_ticks(
    q6: Sequence[float],
    calibs: Sequence[JointAxisCalib],
) -> list[int]:
    """批量将 6 轴物理目标位置 [q1..q5(rad), gripper(m)] 换算为 6 轴舵机刻度。"""
    if len(q6) != len(calibs):
        raise ValueError(f"关节维数 ({len(q6)}) 与标定轴数 ({len(calibs)}) 不一致")
    return [
        rad_to_tick(q6[i], calibs[i].zero_tick, calibs[i].polarity, calibs[i].ticks_per_unit)
        for i in range(len(calibs))
    ]


def ticks_to_joints(
    ticks6: Sequence[int],
    calibs: Sequence[JointAxisCalib],
) -> list[float]:
    """批量将 6 轴舵机反馈刻度还原为物理量 [q1..q5(rad), gripper(m)]。"""
    if len(ticks6) != len(calibs):
        raise ValueError(f"刻度维数 ({len(ticks6)}) 与标定轴数 ({len(calibs)}) 不一致")
    return [
        tick_to_rad(ticks6[i], calibs[i].zero_tick, calibs[i].polarity, calibs[i].ticks_per_unit)
        for i in range(len(calibs))
    ]


def build_packet(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    """构造通用飞特协议请求帧。"""
    sid = int(servo_id) & 0xFF
    instr = int(instruction) & 0xFF
    length = len(params) + 2
    body = bytes((sid, length, instr)) + bytes(params)
    cksum = compute_checksum(body)
    return bytes((HEADER_BYTE, HEADER_BYTE)) + body + bytes((cksum,))


def encode_ping(servo_id: int) -> bytes:
    """编码 0x01 PING 在线查询帧 (总长 6 字节)。"""
    return build_packet(servo_id, INSTR_PING, b"")


def encode_read_data(servo_id: int, start_addr: int, read_length: int) -> bytes:
    """编码 0x02 READ_DATA 连续寄存器读取帧 (总长 8 字节)。"""
    params = bytes((int(start_addr) & 0xFF, int(read_length) & 0xFF))
    return build_packet(servo_id, INSTR_READ_DATA, params)


def encode_write_data(servo_id: int, start_addr: int, data: bytes | Sequence[int]) -> bytes:
    """编码 0x03 WRITE_DATA 连续寄存器写入帧。"""
    params = bytes((int(start_addr) & 0xFF,)) + bytes(data)
    return build_packet(servo_id, INSTR_WRITE_DATA, params)


def encode_torque_enable(servo_id: int, enable: bool) -> bytes:
    """编码力矩开关写指令 (servo_id=0xFE 时为全总线紧急卸力/使能广播帧)。"""
    return encode_write_data(servo_id, REG_TORQUE_ENABLE, bytes((1 if enable else 0,)))


def encode_sync_write(
    start_addr: int,
    per_servo_data_len: int,
    id_payload_pairs: Sequence[tuple[int, bytes]],
) -> bytes:
    """
    编码通用 0x83 SYNC_WRITE 同步写广播帧：
      Params = [StartAddr, PerServoDataLen, ID_1, Data_1..., ID_2, Data_2..., ...]
    """
    chunks = bytearray((int(start_addr) & 0xFF, int(per_servo_data_len) & 0xFF))
    for sid, payload in id_payload_pairs:
        if len(payload) != per_servo_data_len:
            raise ValueError(
                f"舵机 ID={sid} 数据长度 {len(payload)} != 声明单轴长度 {per_servo_data_len}"
            )
        chunks.append(int(sid) & 0xFF)
        chunks.extend(payload)
    return build_packet(BROADCAST_ID, INSTR_SYNC_WRITE, bytes(chunks))


def encode_sync_write_6axis(
    servo_ids: Sequence[int],
    goal_ticks: Sequence[int],
    goal_speeds: int | Sequence[int] = 2400,
    goal_accels: int | Sequence[int] | None = None,
    goal_times_ms: int | Sequence[int] = 0,
) -> bytes:
    """
    单帧同步下发 6 轴目标位置 (0~4095)、运行速度与可选加速度：
      - 当 `goal_accels is None` 时，从 `0x2A (REG_GOAL_POSITION)` 连续写 6 字节/轴，
        整包精确为 50 字节，与 C++17 `Sts3215Protocol::encode_sync_write_pos` 100% 字节级一致！
      - 当给定 `goal_accels` 时，从 `0x29 (REG_ACC)` 连续写 7 字节/轴 [Acc(1B), Pos(2B), Time(2B), Spd(2B)]，
        整包精确为 56 字节，一次性同步设定全臂梯形加减速斜率与目标位置！
    """
    n = len(servo_ids)
    if len(goal_ticks) != n:
        raise ValueError("servo_ids 与 goal_ticks 长度必须一致")

    speeds = [goal_speeds] * n if isinstance(goal_speeds, int) else list(goal_speeds)
    times = [goal_times_ms] * n if isinstance(goal_times_ms, int) else list(goal_times_ms)

    pairs: list[tuple[int, bytes]] = []
    if goal_accels is None:
        for i in range(n):
            tick_clamped = max(0, min(int(goal_ticks[i]), MAX_TICK))
            payload = (
                pack_u16_le(tick_clamped)
                + pack_u16_le(times[i])
                + pack_u16_le(speeds[i])
            )
            pairs.append((int(servo_ids[i]), payload))
        return encode_sync_write(REG_GOAL_POSITION, 6, pairs)

    accels = [goal_accels] * n if isinstance(goal_accels, int) else list(goal_accels)
    for i in range(n):
        acc_byte = max(0, min(int(accels[i]), 254))
        tick_clamped = max(0, min(int(goal_ticks[i]), MAX_TICK))
        payload = (
            bytes((acc_byte,))
            + pack_u16_le(tick_clamped)
            + pack_u16_le(times[i])
            + pack_u16_le(speeds[i])
        )
        pairs.append((int(servo_ids[i]), payload))
    return encode_sync_write(REG_ACC, 7, pairs)


def decode_sync_write_targets(frame: bytes) -> dict[int, dict[str, int]]:
    """解析 0x83 SYNC_WRITE 广播帧中每颗舵机的目标位置/速度/加速度，供虚拟舵机回环与抓包分析调用。"""
    if not verify_frame(frame) or frame[2] != BROADCAST_ID or frame[4] != INSTR_SYNC_WRITE:
        raise ValueError("非法的 STS3215 SYNC_WRITE 数据帧")

    start_addr = frame[5]
    per_len = frame[6]
    body = frame[7:-1]
    stride = 1 + per_len
    if stride <= 1 or len(body) % stride != 0:
        raise ValueError("SYNC_WRITE 载荷长度无法按单轴步长整除")

    parsed: dict[int, dict[str, int]] = {}
    for offset in range(0, len(body), stride):
        sid = body[offset]
        seg = body[offset + 1 : offset + stride]
        if start_addr == REG_GOAL_POSITION and per_len == 6:
            parsed[sid] = {
                "pos_tick": unpack_u16_le(seg[0], seg[1]),
                "time_ms": unpack_u16_le(seg[2], seg[3]),
                "speed": unpack_u16_le(seg[4], seg[5]),
            }
        elif start_addr == REG_ACC and per_len == 7:
            parsed[sid] = {
                "acc": seg[0],
                "pos_tick": unpack_u16_le(seg[1], seg[2]),
                "time_ms": unpack_u16_le(seg[3], seg[4]),
                "speed": unpack_u16_le(seg[5], seg[6]),
            }
        else:
            parsed[sid] = {"raw_first_byte": seg[0]}
    return parsed


def encode_feedback_response(
    servo_id: int,
    pos_tick: int,
    speed_ticks_per_s: int = 0,
    load_per_mille: int = 0,
    error_bits: int = 0,
    extra_voltage_temp: tuple[int, int] | None = None,
) -> bytes:
    """编码舵机从机返回的 0x38 状态响应帧 (6B 核心状态对应 12B 帧；含电压温度 8B 状态对应 14B 帧)。"""
    pos_u16 = max(0, min(int(pos_tick), MAX_TICK))
    spd_u16 = encode_sign_magnitude_16(speed_ticks_per_s, sign_bit=15)
    load_u16 = encode_sign_magnitude_16(load_per_mille, sign_bit=10)
    params = pack_u16_le(pos_u16) + pack_u16_le(spd_u16) + pack_u16_le(load_u16)
    if extra_voltage_temp is not None:
        v_raw, temp_c = extra_voltage_temp
        params += bytes((int(v_raw) & 0xFF, int(temp_c) & 0xFF))
    return build_packet(servo_id, int(error_bits) & 0xFF, params)


def decode_feedback_response(frame: bytes, expected_id: int | None = None) -> ServoFeedback:
    """解码舵机返回的当前位置/速度/负载状态响应帧 (兼容 6 字节与 8 字节读取模式)。"""
    if len(frame) < 12 or not verify_frame(frame):
        raise ValueError("舵机反馈响应帧校验失败或长度不足 12 字节")
    sid = frame[2]
    if expected_id is not None and sid != expected_id:
        raise ValueError(f"响应帧舵机 ID 不匹配: 期望 {expected_id}, 实际 {sid}")

    err = frame[4]
    pos_tick = unpack_u16_le(frame[5], frame[6])
    raw_spd = unpack_u16_le(frame[7], frame[8])
    raw_load = unpack_u16_le(frame[9], frame[10])

    spd_signed = decode_sign_magnitude_16(raw_spd, sign_bit=15)
    load_signed = decode_sign_magnitude_16(raw_load, sign_bit=10)

    voltage_v: float | None = None
    temp_c: int | None = None
    if len(frame) >= 14:
        voltage_v = float(frame[11]) * 0.1
        temp_c = int(frame[12])

    return ServoFeedback(
        servo_id=sid,
        error_bits=err,
        pos_tick=pos_tick,
        speed_ticks_per_s=spd_signed,
        load_ratio=float(load_signed) / 1000.0,
        voltage_v=voltage_v,
        temperature_c=temp_c,
    )


def default_so100_calibs() -> list[JointAxisCalib]:
    """生成标准 SO-100 6 轴默认标定表 (前 5 轴 rad，第 6 轴夹爪 m)。"""
    calibs = [JointAxisCalib(servo_id=i, zero_tick=2048, polarity=1, ticks_per_unit=TICKS_PER_RAD) for i in range(1, 6)]
    calibs.append(JointAxisCalib(servo_id=6, zero_tick=2048, polarity=1, ticks_per_unit=GRIPPER_TICKS_PER_METER))
    return calibs


def main() -> None:
    """内置完整字节级协议编解码与正反极性弧度换算自检断言。"""
    # 1. PING 指令与经典飞特手册校验和断言: ID=1, Len=2, Instr=1 -> sum=4 -> ~4 & 0xFF = 0xFB
    ping_pkt = encode_ping(1)
    assert ping_pkt == bytes([0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB]), f"PING 帧编码错误: {ping_pkt.hex()}"
    assert verify_frame(ping_pkt)

    # 篡改任意字节必须被校验和拦截
    corrupted = bytearray(ping_pkt)
    corrupted[4] ^= 0x02
    assert not verify_frame(corrupted), "校验和未能拦截被篡改的数据帧！"

    # 2. READ_DATA 与 WRITE_DATA 断言
    read_pkt = encode_read_data(servo_id=3, start_addr=REG_PRESENT_POSITION, read_length=6)
    assert len(read_pkt) == 8 and verify_frame(read_pkt)
    torque_off_pkt = encode_torque_enable(BROADCAST_ID, enable=False)
    assert len(torque_off_pkt) == 8 and verify_frame(torque_off_pkt) and torque_off_pkt[2] == 0xFE

    # 3. 弧度 <-> 0~4095 刻度双向换算与反装极性 (polarity = -1) 精度断言
    test_angles = [-2.1, -math.pi / 2.0, -0.35, 0.0, 0.72, math.pi / 3.0, 2.4]
    for pol in (1, -1):
        for z_tick in (1980, 2048, 2115):
            for q_in in test_angles:
                tick = rad_to_tick(q_in, zero_tick=z_tick, polarity=pol)
                assert 0 <= tick <= MAX_TICK
                q_out = tick_to_rad(tick, zero_tick=z_tick, polarity=pol)
                # 单步最大舍入误差不超过 0.5 * RAD_PER_TICK (~0.000767 rad)
                assert abs(q_out - q_in) <= 0.501 * RAD_PER_TICK, (
                    f"弧度往返超差: q_in={q_in}, q_out={q_out}, tick={tick}"
                )

    # 验证反装极性方向单调反转
    assert rad_to_tick(0.5, zero_tick=2048, polarity=1) > 2048
    assert rad_to_tick(0.5, zero_tick=2048, polarity=-1) < 2048

    # 4. SYNC_WRITE 0x83 6 轴单帧同步写 (50B 标准帧 & 56B 含加速度帧) 编解码闭环断言
    ids = [1, 2, 3, 4, 5, 6]
    ticks = [2048, 2310, 1720, 2500, 1024, 2960]
    sync50 = encode_sync_write_6axis(ids, ticks, goal_speeds=2400)
    assert len(sync50) == 50 and verify_frame(sync50)
    decoded50 = decode_sync_write_targets(sync50)
    for sid, expected_t in zip(ids, ticks):
        assert decoded50[sid]["pos_tick"] == expected_t and decoded50[sid]["speed"] == 2400

    sync56 = encode_sync_write_6axis(ids, ticks, goal_speeds=1800, goal_accels=50, goal_times_ms=20)
    assert len(sync56) == 56 and verify_frame(sync56)
    decoded56 = decode_sync_write_targets(sync56)
    for sid, expected_t in zip(ids, ticks):
        assert decoded56[sid]["pos_tick"] == expected_t
        assert decoded56[sid]["acc"] == 50
        assert decoded56[sid]["speed"] == 1800

    # 5. 带负向速度与负向负载 (Sign-Magnitude) 的 12B/14B 状态反馈帧解包断言
    resp_frame = encode_feedback_response(
        servo_id=2,
        pos_tick=1855,
        speed_ticks_per_s=-640,
        load_per_mille=-325,
        error_bits=0,
        extra_voltage_temp=(121, 43),
    )
    fb = decode_feedback_response(resp_frame, expected_id=2)
    assert fb.pos_tick == 1855
    assert fb.speed_ticks_per_s == -640
    assert abs(fb.load_ratio - (-0.325)) < 1e-9
    assert fb.voltage_v is not None and abs(fb.voltage_v - 12.1) < 1e-6
    assert fb.temperature_c == 43

    print("[STS3215 协议自检 100% 通过]")
    print(f"  - PING(ID=1) 帧         : {ping_pkt.hex(' ').upper()}")
    print(f"  - SYNC_WRITE(6轴 50B帧) : 前12字节 {sync50[:12].hex(' ').upper()} ... 校验和 0x{sync50[-1]:02X}")
    print(f"  - SYNC_WRITE(含加速度56B): 前12字节 {sync56[:12].hex(' ').upper()} ... 校验和 0x{sync56[-1]:02X}")
    print(f"  - 单步角度量化分辨率    : {RAD_PER_TICK:.6f} rad ({math.degrees(RAD_PER_TICK):.4f} deg)")


if __name__ == "__main__":
    main()
