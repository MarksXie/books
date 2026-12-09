#!/usr/bin/env python3
"""
第 15 章：工业 CAN 关节电机 MIT 五参数力控协议 8 字节紧凑编解码器 (can_mit_codec.py)
================================================================================
严格对齐 C++17 `deploy_cpp/include/embodied/hal_socketcan_mit.hpp` 位域规范：
  底层驱动器 FOC 电流环高频混控公式:
    tau = Kp * (p_des - p) + Kd * (v_des - v) + t_ff

  1. 主站 -> 电机 8 字节 (64 bits) 控制指令位域布局:
     - p_des : 16 bits -> DATA[0] = p[15:8], DATA[1] = p[7:0]
     - v_des : 12 bits -> DATA[2] = v[11:4], DATA[3][7:4] = v[3:0]
     - kp    : 12 bits -> DATA[3][3:0] = kp[11:8], DATA[4] = kp[7:0]
     - kd    : 12 bits -> DATA[5] = kd[11:4], DATA[6][7:4] = kd[3:0]
     - t_ff  : 12 bits -> DATA[6][3:0] = t[11:8], DATA[7] = t[7:0]

  2. 电机 -> 主站 6 字节 (48 bits) 实时状态反馈位域布局:
     - motor_id :  8 bits -> DATA[0]
     - pos      : 16 bits -> DATA[1] = pos[15:8], DATA[2] = pos[7:0]
     - vel      : 12 bits -> DATA[3] = vel[11:4], DATA[4][7:4] = vel[3:0]
     - torque   : 12 bits -> DATA[4][3:0] = trq[11:8], DATA[5] = trq[7:0]
"""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np

# MIT 协议标准特殊状态切换 CAN 载荷 (8 字节)
MIT_CMD_ENTER_MOTOR_MODE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
MIT_CMD_EXIT_MOTOR_MODE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD])
MIT_CMD_ZERO_SENSOR = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE])


@dataclass(frozen=True)
class MitMotorLimits:
    """准直驱关节电机物理量线性量化上下界 (覆盖达妙 DM / 宇树 / T-Motor AK 系列主流参数)。"""

    p_min: float = -12.5
    p_max: float = 12.5
    v_min: float = -45.0
    v_max: float = 45.0
    kp_min: float = 0.0
    kp_max: float = 500.0
    kd_min: float = 0.0
    kd_max: float = 5.0
    t_min: float = -18.0
    t_max: float = 18.0


@dataclass(frozen=True)
class MitCommand:
    """MIT 五参数混合阻抗/力矩控制指令。"""

    p_des: float
    v_des: float
    kp: float
    kd: float
    t_ff: float


@dataclass(frozen=True)
class MitFeedback:
    """电机驱动器回传的单帧状态反馈。"""

    motor_id: int
    pos: float
    vel: float
    torque: float


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """将连续浮点数线性裁剪并量化为 [0, (1 << bits) - 1] 无符号整数。"""
    if x_max <= x_min:
        raise ValueError(f"量化上界必须严格大于下界: [{x_min}, {x_max}]")
    clamped = min(max(float(x), float(x_min)), float(x_max))
    span = float(x_max) - float(x_min)
    max_int = (1 << int(bits)) - 1
    normalized = (clamped - float(x_min)) / span
    return int(round(normalized * max_int))


def uint_to_float(x_int: int, x_min: float, x_max: float, bits: int) -> float:
    """将 bits 位无符号整数反量化还原为连续物理量。"""
    max_int = (1 << int(bits)) - 1
    clamped_int = min(max(int(x_int), 0), max_int)
    span = float(x_max) - float(x_min)
    return (float(clamped_int) * span) / float(max_int) + float(x_min)


def theoretical_half_lsb(x_min: float, x_max: float, bits: int) -> float:
    """计算给定字长下的理论最大单次往返半步量化误差上界: span / (2 * (2^bits - 1))。"""
    return (float(x_max) - float(x_min)) / (2.0 * float((1 << int(bits)) - 1))


def pack_mit_command(
    cmd: MitCommand,
    limits: MitMotorLimits = MitMotorLimits(),
) -> bytes:
    """将 MIT 五参数指令紧凑编码为 8 字节 (64-bit) 标准 CAN 数据帧。"""
    p_int = float_to_uint(cmd.p_des, limits.p_min, limits.p_max, 16)
    v_int = float_to_uint(cmd.v_des, limits.v_min, limits.v_max, 12)
    kp_int = float_to_uint(cmd.kp, limits.kp_min, limits.kp_max, 12)
    kd_int = float_to_uint(cmd.kd, limits.kd_min, limits.kd_max, 12)
    t_int = float_to_uint(cmd.t_ff, limits.t_min, limits.t_max, 12)

    return bytes(
        (
            (p_int >> 8) & 0xFF,
            p_int & 0xFF,
            (v_int >> 4) & 0xFF,
            ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F),
            kp_int & 0xFF,
            (kd_int >> 4) & 0xFF,
            ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F),
            t_int & 0xFF,
        )
    )


def unpack_mit_command(
    frame8: bytes | bytearray,
    limits: MitMotorLimits = MitMotorLimits(),
) -> MitCommand:
    """从 8 字节 CAN 数据帧解码还原 MIT 五参数指令。"""
    if len(frame8) != 8:
        raise ValueError(f"MIT 控制帧必须严格为 8 字节，实际收到 {len(frame8)} 字节")

    p_int = (frame8[0] << 8) | frame8[1]
    v_int = (frame8[2] << 4) | (frame8[3] >> 4)
    kp_int = ((frame8[3] & 0x0F) << 8) | frame8[4]
    kd_int = (frame8[5] << 4) | (frame8[6] >> 4)
    t_int = ((frame8[6] & 0x0F) << 8) | frame8[7]

    return MitCommand(
        p_des=uint_to_float(p_int, limits.p_min, limits.p_max, 16),
        v_des=uint_to_float(v_int, limits.v_min, limits.v_max, 12),
        kp=uint_to_float(kp_int, limits.kp_min, limits.kp_max, 12),
        kd=uint_to_float(kd_int, limits.kd_min, limits.kd_max, 12),
        t_ff=uint_to_float(t_int, limits.t_min, limits.t_max, 12),
    )


def pack_mit_feedback(
    fb: MitFeedback,
    limits: MitMotorLimits = MitMotorLimits(),
) -> bytes:
    """将电机实时状态编码为 6 字节 CAN 反馈帧载荷。"""
    p_int = float_to_uint(fb.pos, limits.p_min, limits.p_max, 16)
    v_int = float_to_uint(fb.vel, limits.v_min, limits.v_max, 12)
    t_int = float_to_uint(fb.torque, limits.t_min, limits.t_max, 12)

    return bytes(
        (
            int(fb.motor_id) & 0xFF,
            (p_int >> 8) & 0xFF,
            p_int & 0xFF,
            (v_int >> 4) & 0xFF,
            ((v_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F),
            t_int & 0xFF,
        )
    )


def unpack_mit_feedback(
    frame6: bytes | bytearray,
    limits: MitMotorLimits = MitMotorLimits(),
) -> MitFeedback:
    """解包电机返回的 6 字节 (或补零至 8 字节的 CAN DLC>=6 帧) 状态反馈。"""
    if len(frame6) < 6:
        raise ValueError(f"MIT 反馈帧至少需要 6 字节，实际收到 {len(frame6)} 字节")

    motor_id = frame6[0]
    p_int = (frame6[1] << 8) | frame6[2]
    v_int = (frame6[3] << 4) | (frame6[4] >> 4)
    t_int = ((frame6[4] & 0x0F) << 8) | frame6[5]

    return MitFeedback(
        motor_id=motor_id,
        pos=uint_to_float(p_int, limits.p_min, limits.p_max, 16),
        vel=uint_to_float(v_int, limits.v_min, limits.v_max, 12),
        torque=uint_to_float(t_int, limits.t_min, limits.t_max, 12),
    )


def evaluate_pd_ff_torque(cmd: MitCommand, fb: MitFeedback) -> float:
    """仿真电机驱动板内部 FOC 混控律输出电磁力矩 tau (N·m)。"""
    return cmd.kp * (cmd.p_des - fb.pos) + cmd.kd * (cmd.v_des - fb.vel) + cmd.t_ff


def main() -> None:
    """内置 256 组随机指令 + 256 组状态反馈往返量化误差与边界饱和钳位严格自检。"""
    lim = MitMotorLimits()
    eps = 1e-9

    tol_p = theoretical_half_lsb(lim.p_min, lim.p_max, 16) + eps
    tol_v = theoretical_half_lsb(lim.v_min, lim.v_max, 12) + eps
    tol_kp = theoretical_half_lsb(lim.kp_min, lim.kp_max, 12) + eps
    tol_kd = theoretical_half_lsb(lim.kd_min, lim.kd_max, 12) + eps
    tol_t = theoretical_half_lsb(lim.t_min, lim.t_max, 12) + eps

    rng = np.random.default_rng(2026)
    max_err = {"p": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "t": 0.0}

    # 1. 256 组 8 字节五参数指令往返精度测试
    for _ in range(256):
        cmd_in = MitCommand(
            p_des=float(rng.uniform(lim.p_min, lim.p_max)),
            v_des=float(rng.uniform(lim.v_min, lim.v_max)),
            kp=float(rng.uniform(lim.kp_min, lim.kp_max)),
            kd=float(rng.uniform(lim.kd_min, lim.kd_max)),
            t_ff=float(rng.uniform(lim.t_min, lim.t_max)),
        )
        raw8 = pack_mit_command(cmd_in, lim)
        assert len(raw8) == 8
        cmd_out = unpack_mit_command(raw8, lim)

        ep = abs(cmd_out.p_des - cmd_in.p_des)
        ev = abs(cmd_out.v_des - cmd_in.v_des)
        ekp = abs(cmd_out.kp - cmd_in.kp)
        ekd = abs(cmd_out.kd - cmd_in.kd)
        et = abs(cmd_out.t_ff - cmd_in.t_ff)

        assert ep <= tol_p, f"p_des 量化超差: {ep} > {tol_p}"
        assert ev <= tol_v, f"v_des 量化超差: {ev} > {tol_v}"
        assert ekp <= tol_kp, f"kp 量化超差: {ekp} > {tol_kp}"
        assert ekd <= tol_kd, f"kd 量化超差: {ekd} > {tol_kd}"
        assert et <= tol_t, f"t_ff 量化超差: {et} > {tol_t}"

        max_err["p"] = max(max_err["p"], ep)
        max_err["v"] = max(max_err["v"], ev)
        max_err["kp"] = max(max_err["kp"], ekp)
        max_err["kd"] = max(max_err["kd"], ekd)
        max_err["t"] = max(max_err["t"], et)

    # 2. 256 组 6 字节电机反馈帧往返精度测试
    for i in range(256):
        mid = (i % 6) + 1
        fb_in = MitFeedback(
            motor_id=mid,
            pos=float(rng.uniform(lim.p_min, lim.p_max)),
            vel=float(rng.uniform(lim.v_min, lim.v_max)),
            torque=float(rng.uniform(lim.t_min, lim.t_max)),
        )
        raw6 = pack_mit_feedback(fb_in, lim)
        assert len(raw6) == 6
        fb_out = unpack_mit_feedback(raw6, lim)
        assert fb_out.motor_id == mid
        assert abs(fb_out.pos - fb_in.pos) <= tol_p
        assert abs(fb_out.vel - fb_in.vel) <= tol_v
        assert abs(fb_out.torque - fb_in.torque) <= tol_t

    # 3. 越界输入安全饱和钳位断言
    extreme_cmd = MitCommand(p_des=999.0, v_des=-999.0, kp=9999.0, kd=-10.0, t_ff=100.0)
    clamped_out = unpack_mit_command(pack_mit_command(extreme_cmd, lim), lim)
    assert abs(clamped_out.p_des - lim.p_max) < 1e-9
    assert abs(clamped_out.v_des - lim.v_min) < 1e-9
    assert abs(clamped_out.kp - lim.kp_max) < 1e-9
    assert abs(clamped_out.kd - lim.kd_min) < 1e-9
    assert abs(clamped_out.t_ff - lim.t_max) < 1e-9

    sample_frame = pack_mit_command(MitCommand(0.50, -1.20, 45.0, 1.5, 0.85), lim)
    print("[CAN MIT 五参数力控编解码自检 100% 通过]")
    print(f"  - 示例 8B 指令帧 : {sample_frame.hex(' ').upper()}")
    print(
        f"  - 实测最大误差 vs 理论半步上界:\n"
        f"    * p_des (16-bit): {max_err['p']:.6f} <= {tol_p:.6f} rad\n"
        f"    * v_des (12-bit): {max_err['v']:.6f} <= {tol_v:.6f} rad/s\n"
        f"    * kp    (12-bit): {max_err['kp']:.6f} <= {tol_kp:.6f} N·m/rad\n"
        f"    * kd    (12-bit): {max_err['kd']:.6f} <= {tol_kd:.6f} N·m·s/rad\n"
        f"    * t_ff  (12-bit): {max_err['t']:.6f} <= {tol_t:.6f} N·m"
    )


if __name__ == "__main__":
    main()
