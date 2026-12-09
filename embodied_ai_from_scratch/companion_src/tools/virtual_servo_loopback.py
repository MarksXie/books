#!/usr/bin/env python3
"""
全书工具箱：飞特 STS3215 6 轴虚拟串口舵机群回环仿真器 (virtual_servo_loopback.py)
================================================================================
应用场景：
  在没有连接物理机械臂的开发机或 CI 服务器上，完整模拟一条挂载了 ID=1..6 共 6 颗 STS3215 舵机
  的 1Mbps 半双工串口总线：
    1. Linux 环境下：调用 `pty.openpty()` 创建真实的内核伪终端串口对 (`/dev/pts/X`)，
       可直接将该路径填入 `deploy_cpp/config/robot_so100.cfg` 的 `serial_port` 中，
       让 C++17 硬实时双环引擎通过真实 POSIX `termios` `read()/write()` 与虚拟舵机群闭环通信！
    2. Windows / 全平台通用：提供 `--self-test` 内存字节流闭环自检模式，完整测试粘包/拆包状态机、
       `PING`、广播上力/卸力、`SYNC_WRITE 0x83` 6 轴同步写以及一阶惯性机电跟随收敛过程。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import os
import pathlib
import select
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from ch15_hardware.sts3215_protocol import (
    BROADCAST_ID,
    DEFAULT_ZERO_TICK,
    HEADER_BYTE,
    INSTR_PING,
    INSTR_READ_DATA,
    INSTR_SYNC_WRITE,
    INSTR_WRITE_DATA,
    MAX_TICK,
    REG_ACC,
    REG_GOAL_POSITION,
    REG_PRESENT_POSITION,
    REG_TORQUE_ENABLE,
    build_packet,
    decode_feedback_response,
    encode_ping,
    encode_read_data,
    encode_sign_magnitude_16,
    encode_sync_write_6axis,
    encode_torque_enable,
    pack_u16_le,
    unpack_u16_le,
    verify_frame,
)


@dataclass
class VirtualSts3215Servo:
    """单颗 STS3215 虚拟舵机的 128 字节寄存器映像与一阶惯性速度限幅动力学模型。"""

    servo_id: int
    pos_float: float = float(DEFAULT_ZERO_TICK)
    vel_ticks_s: float = 0.0
    load_per_mille: int = 0
    torque_enabled: bool = False
    goal_tick: int = DEFAULT_ZERO_TICK
    goal_speed: int = 2400
    goal_acc: int = 60
    sram: bytearray = field(default_factory=lambda: bytearray(128))

    def __post_init__(self) -> None:
        self.sram[0x05] = self.servo_id & 0xFF
        self.sram[0x3E] = 120  # 12.0V 标称母线电压
        self.sram[0x3F] = 36   # 36°C 标称工作温度
        self._sync_state_to_sram()

    def _sync_state_to_sram(self) -> None:
        pos_int = max(0, min(int(round(self.pos_float)), MAX_TICK))
        spd_word = encode_sign_magnitude_16(int(round(self.vel_ticks_s)), sign_bit=15)
        load_word = encode_sign_magnitude_16(int(self.load_per_mille), sign_bit=10)

        self.sram[REG_TORQUE_ENABLE] = 1 if self.torque_enabled else 0
        self.sram[REG_ACC] = self.goal_acc & 0xFF
        self.sram[REG_GOAL_POSITION : REG_GOAL_POSITION + 2] = pack_u16_le(self.goal_tick)
        self.sram[0x2E:0x30] = pack_u16_le(self.goal_speed)

        self.sram[REG_PRESENT_POSITION : REG_PRESENT_POSITION + 2] = pack_u16_le(pos_int)
        self.sram[0x3A:0x3C] = pack_u16_le(spd_word)
        self.sram[0x3C:0x3E] = pack_u16_le(load_word)

    def write_registers(self, start_addr: int, payload: bytes) -> None:
        end_addr = min(start_addr + len(payload), len(self.sram))
        copy_len = max(0, end_addr - start_addr)
        if copy_len <= 0:
            return
        self.sram[start_addr:end_addr] = payload[:copy_len]

        self.torque_enabled = bool(self.sram[REG_TORQUE_ENABLE] != 0)
        self.goal_acc = int(self.sram[REG_ACC])
        self.goal_tick = max(
            0, min(unpack_u16_le(self.sram[REG_GOAL_POSITION], self.sram[REG_GOAL_POSITION + 1]), MAX_TICK)
        )
        raw_spd = unpack_u16_le(self.sram[0x2E], self.sram[0x2F])
        self.goal_speed = raw_spd if raw_spd > 0 else 3400

        # 一旦收到写入目标位置指令 (0x2A)，按飞特固件默认行为自动上力锁死
        if start_addr <= REG_GOAL_POSITION < end_addr:
            self.torque_enabled = True
            self.sram[REG_TORQUE_ENABLE] = 1

    def read_registers(self, start_addr: int, length: int) -> bytes:
        self._sync_state_to_sram()
        end_addr = min(start_addr + length, len(self.sram))
        chunk = bytes(self.sram[start_addr:end_addr])
        if len(chunk) < length:
            chunk += bytes(length - len(chunk))
        return chunk

    def step_dynamics(self, dt: float) -> None:
        """推进单步一阶比例位置环 + 最大转速限幅动力学。"""
        if dt <= 0.0:
            return
        if not self.torque_enabled:
            self.vel_ticks_s *= 0.6
            self.load_per_mille = 0
            self._sync_state_to_sram()
            return

        err = float(self.goal_tick) - self.pos_float
        # 比例增益 Kp_tick = 18.0 s^-1 (等效时间常数 tau ~ 55ms)，受限于 goal_speed
        max_spd = float(max(self.goal_speed, 200))
        desired_vel = max(-max_spd, min(18.0 * err, max_spd))
        self.vel_ticks_s = 0.35 * self.vel_ticks_s + 0.65 * desired_vel
        delta = self.vel_ticks_s * dt
        if abs(delta) > abs(err):
            delta = err
            self.vel_ticks_s = delta / dt
        self.pos_float = max(0.0, min(self.pos_float + delta, float(MAX_TICK)))

        # 负载率与跟踪误差成正比，附带静态重力偏置模拟
        est_load = int(round(2.2 * err + 35.0))
        self.load_per_mille = max(-950, min(est_load, 950))
        self._sync_state_to_sram()


class VirtualSts3215BusCluster:
    """挂载 6 颗虚拟 STS3215 舵机 (ID 1~6) 的半双工总线协议解析与动力学集群。"""

    def __init__(self, servo_ids: tuple[int, ...] = (1, 2, 3, 4, 5, 6)) -> None:
        self.servos: dict[int, VirtualSts3215Servo] = {
            sid: VirtualSts3215Servo(servo_id=sid) for sid in servo_ids
        }
        self._rx_buf = bytearray()
        self.rx_packet_count = 0
        self.tx_packet_count = 0

    def step_all(self, dt: float) -> None:
        for servo in self.servos.values():
            servo.step_dynamics(dt)

    def feed_bytes(self, incoming: bytes) -> bytes:
        """向总线喂入任意分片/粘包字节流，返回所有应答给主站的单播响应帧拼接字节。"""
        self._rx_buf.extend(incoming)
        responses = bytearray()

        while len(self._rx_buf) >= 6:
            # 1. 对齐双字节帧头 0xFF 0xFF
            if self._rx_buf[0] != HEADER_BYTE or self._rx_buf[1] != HEADER_BYTE:
                del self._rx_buf[0]
                continue

            declared_len = self._rx_buf[3]
            if declared_len < 2 or declared_len > 250:
                del self._rx_buf[0]
                continue

            full_len = declared_len + 4
            if len(self._rx_buf) < full_len:
                # 半包尚未收齐，等待后续串口字节到达
                break

            candidate = bytes(self._rx_buf[:full_len])
            if not verify_frame(candidate):
                del self._rx_buf[0]
                continue

            del self._rx_buf[:full_len]
            self.rx_packet_count += 1
            reply = self._handle_valid_packet(candidate)
            if reply:
                responses.extend(reply)
                self.tx_packet_count += 1

        return bytes(responses)

    def _handle_valid_packet(self, frame: bytes) -> bytes:
        sid = frame[2]
        instr = frame[4]
        params = frame[5:-1]

        if instr == INSTR_PING:
            if sid in self.servos:
                return build_packet(sid, 0x00, b"")
            return b""

        if instr == INSTR_READ_DATA and len(params) >= 2:
            if sid in self.servos:
                start_addr, read_len = params[0], params[1]
                data = self.servos[sid].read_registers(start_addr, read_len)
                return build_packet(sid, 0x00, data)
            return b""

        if instr == INSTR_WRITE_DATA and len(params) >= 2:
            start_addr = params[0]
            payload = params[1:]
            if sid == BROADCAST_ID:
                for servo in self.servos.values():
                    servo.write_registers(start_addr, payload)
                return b""
            if sid in self.servos:
                self.servos[sid].write_registers(start_addr, payload)
                return build_packet(sid, 0x00, b"")
            return b""

        if instr == INSTR_SYNC_WRITE and sid == BROADCAST_ID and len(params) >= 4:
            start_addr = params[0]
            per_len = params[1]
            stride = 1 + per_len
            body = params[2:]
            for offset in range(0, len(body) - stride + 1, stride):
                target_id = body[offset]
                seg = body[offset + 1 : offset + stride]
                if target_id in self.servos:
                    self.servos[target_id].write_registers(start_addr, seg)
            return b""

        return b""


def run_memory_self_test() -> None:
    """跨平台 (Linux / Windows) 内存字节流闭环与一阶惯性跟随自检。"""
    cluster = VirtualSts3215BusCluster()

    # 1. 在线探测全部 6 颗舵机
    for sid in range(1, 7):
        resp = cluster.feed_bytes(encode_ping(sid))
        assert len(resp) == 6 and verify_frame(resp) and resp[2] == sid

    # 2. 测试故意拆成两半的半包 + 粘包鲁棒性
    targets = [2450, 1700, 2600, 1850, 2200, 2900]
    sync_pkt = encode_sync_write_6axis([1, 2, 3, 4, 5, 6], targets, goal_speeds=3200, goal_accels=80)
    enable_pkt = encode_torque_enable(BROADCAST_ID, enable=True)
    combined_stream = enable_pkt + sync_pkt[:19]
    assert cluster.feed_bytes(combined_stream) == b""
    assert cluster.feed_bytes(sync_pkt[19:]) == b""

    # 3. 以 500Hz (dt=0.002s) 推进 220 步 (0.44s，对应真实舵机 ~70° 阶跃稳定时间)，验证所有舵机平滑收敛至目标刻度
    for _ in range(220):
        cluster.step_all(dt=0.002)

    final_ticks: list[int] = []
    for idx, sid in enumerate(range(1, 7)):
        resp = cluster.feed_bytes(encode_read_data(sid, REG_PRESENT_POSITION, 8))
        fb = decode_feedback_response(resp, expected_id=sid)
        final_ticks.append(fb.pos_tick)
        assert abs(fb.pos_tick - targets[idx]) <= 5, (
            f"虚拟舵机 ID={sid} 未收敛至目标: 期望 {targets[idx]}, 实际 {fb.pos_tick}"
        )

    print("[VirtualServoLoopback 自检 100% 通过]")
    print(f"  - 累计处理请求帧: {cluster.rx_packet_count} | 单播应答帧: {cluster.tx_packet_count}")
    print(f"  - 目标刻度序列  : {targets}")
    print(f"  - 收敛反馈刻度  : {final_ticks}")


def run_linux_pty_daemon(symlink_path: str | None, duration_sec: float) -> None:
    """在 Linux 上创建 POSIX `pty.openpty()` 虚拟串口守护循环。"""
    if os.name != "posix":
        print("[提示] 当前系统为 Windows (非 POSIX 环境)，不支持 pty.openpty()，自动转为内存闭环自检：")
        run_memory_self_test()
        return

    import pty
    import termios
    import tty

    master_fd, slave_fd = pty.openpty()
    tty.setraw(master_fd, termios.TCSANOW)
    tty.setraw(slave_fd, termios.TCSANOW)
    slave_name = os.ttyname(slave_fd)

    link_p: pathlib.Path | None = None
    if symlink_path:
        link_p = pathlib.Path(symlink_path)
        if link_p.is_symlink() or link_p.exists():
            link_p.unlink()
        link_p.symlink_to(slave_name)

    cluster = VirtualSts3215BusCluster()
    print(f"[VirtualServo PTY 已就绪] 从端串口设备: {slave_name}")
    if link_p is not None:
        print(f"  -> 固定软链接路径: {link_p} (可直接填入 robot_so100.cfg 的 serial_port)")

    t_last = time.monotonic()
    t_end = (t_last + duration_sec) if duration_sec > 0.0 else float("inf")

    try:
        while time.monotonic() < t_end:
            rlist, _, _ = select.select([master_fd], [], [], 0.002)
            now = time.monotonic()
            cluster.step_all(min(now - t_last, 0.02))
            t_last = now

            if rlist:
                raw = os.read(master_fd, 512)
                if raw:
                    reply = cluster.feed_bytes(raw)
                    if reply:
                        os.write(master_fd, reply)
    except KeyboardInterrupt:
        print("\n[VirtualServo PTY] 收到中断信号，正在安全清理虚拟总线...")
    finally:
        if link_p is not None and link_p.is_symlink():
            link_p.unlink()
        os.close(slave_fd)
        os.close(master_fd)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="STS3215 6 轴虚拟串口舵机群 (支持 Linux PTY 与跨平台 --self-test)")
    parser.add_argument("--symlink", type=str, default="/tmp/tty_so100_virtual", help="Linux PTY 软链接路径")
    parser.add_argument("--duration", type=float, default=0.0, help="守护运行时长 (秒, 0 表示持续运行直至 Ctrl+C)")
    parser.add_argument("--self-test", action="store_true", help="执行跨平台内存字节帧闭环自检并退出")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.self_test:
        run_memory_self_test()
    else:
        run_linux_pty_daemon(symlink_path=args.symlink, duration_sec=args.duration)


if __name__ == "__main__":
    main()
