#!/usr/bin/env python3
"""
全书工具箱：拯救者 Y7000 千兆专网 HIL (Hardware-in-the-Loop) MuJoCo 物理仿真服务端
================================================================================
协议 100% 字节级精确匹配 `deploy_cpp/include/embodied/hal_hil_udp.hpp` 与 `CONVENTIONS.md`：
  1. 网络拓扑：
     - Y7000 (本服务端) 静态 IP : `192.168.10.1`
     - RK3568 (C++17 500Hz 小脑): `192.168.10.100`
     - 电机指令接收端口 (RK3568 -> Y7000): `UDP 19091`
     - 仿真状态回传端口 (Y7000 -> RK3568): `UDP 19090`

  2. 二进制报文紧凑结构体 (`#pragma pack(push, 1)`, 小端 Little-Endian IEEE-754):
     - 接收 `HilUdpCommandPacket` (精确 72 字节, `struct.Struct("<IIQq6d")`):
       * `magic`        : `uint32 = 0x48494C43` ("HILC")
       * `command_type` : `uint32` (`1` = 位置伺服指令, `0` = 紧急卸力 `disable_torque`)
       * `seq_id`       : `uint64`
       * `timestamp_ns` : `int64`
       * `pos_des[6]`   : `double[6]` (弧度 / 夹爪米)
       (同时自适应兼容以 `{` 开头的轻量 JSON 指令包 `{"cmd":"pos","seq":1,"q":[...]}`)

     - 发送 `HilUdpStatePacket` (精确 168 字节, `struct.Struct("<IIQq6d6d6d")`):
       * `magic`        : `uint32 = 0x48494C53` ("HILS")
       * `reserved`     : `uint32 = 0`
       * `seq_id`       : `uint64`
       * `timestamp_ns` : `int64`
       * `pos[6]`       : `double[6]`
       * `vel[6]`       : `double[6]`
       * `effort[6]`    : `double[6]` (MuJoCo 6 轴执行器广义驱动力矩/夹持力)
"""

from __future__ import annotations

import argparse
import json
import pathlib
import socket
import struct
import sys
import threading
import time

import mujoco
import numpy as np

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from common.kinematics import SO100_JOINT_LIMITS
from common.mujoco_env import SO100TabletopSim

HIL_CMD_MAGIC = 0x48494C43    # "HILC" (RK3568 -> Y7000 UDP 19091)
HIL_STATE_MAGIC = 0x48494C53  # "HILS" (Y7000 -> RK3568 UDP 19090)

# 与 C++ #pragma pack(push, 1) HilUdpCommandPacket (72B) & HilUdpStatePacket (168B) 100% 字节对齐
CMD_STRUCT = struct.Struct("<IIQq6d")
STATE_STRUCT = struct.Struct("<IIQq6d6d6d")

assert CMD_STRUCT.size == 72, f"HilUdpCommandPacket 尺寸错误: {CMD_STRUCT.size} != 72"
assert STATE_STRUCT.size == 168, f"HilUdpStatePacket 尺寸错误: {STATE_STRUCT.size} != 168"


def decode_command_datagram(raw: bytes) -> tuple[int, int, np.ndarray | None] | None:
    """
    解析来自 RK3568 的 UDP 控制报文 (自适应 72B 二进制包与 JSON 文本包)。
    返回: `(command_type, seq_id, pos_des6_or_none)`，其中 `command_type`: 1=位置控制, 0=紧急卸力。
    """
    if len(raw) >= CMD_STRUCT.size:
        magic, cmd_type, seq_id, _ts_ns, *pos6 = CMD_STRUCT.unpack_from(raw, 0)
        if magic == HIL_CMD_MAGIC:
            if cmd_type == 0:
                return 0, int(seq_id), None
            return int(cmd_type), int(seq_id), np.array(pos6, dtype=np.float64)

    if raw.startswith(b"{"):
        try:
            obj = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None
        seq_id = int(obj.get("seq", 0))
        cmd_str = str(obj.get("cmd", "pos"))
        if cmd_str == "disable_torque":
            return 0, seq_id, None
        q_list = obj.get("q")
        if isinstance(q_list, list) and len(q_list) >= 6:
            return 1, seq_id, np.array(q_list[:6], dtype=np.float64)

    return None


def encode_state_datagram(
    seq_id: int,
    pos6: np.ndarray,
    vel6: np.ndarray,
    effort6: np.ndarray,
    as_json: bool = False,
) -> bytes:
    """打包 168 字节紧凑二进制 `HilUdpStatePacket` (或可选 JSON 状态帧) 发往 RK3568:19090。"""
    if as_json:
        payload = {
            "seq": int(seq_id),
            "pos": [round(float(x), 6) for x in pos6[:6]],
            "vel": [round(float(x), 6) for x in vel6[:6]],
            "effort": [round(float(x), 6) for x in effort6[:6]],
        }
        return json.dumps(payload, separators=(",", ":")).encode("utf-8")

    now_ns = time.monotonic_ns()
    return STATE_STRUCT.pack(
        HIL_STATE_MAGIC,
        0,
        int(seq_id),
        int(now_ns),
        float(pos6[0]),
        float(pos6[1]),
        float(pos6[2]),
        float(pos6[3]),
        float(pos6[4]),
        float(pos6[5]),
        float(vel6[0]),
        float(vel6[1]),
        float(vel6[2]),
        float(vel6[3]),
        float(vel6[4]),
        float(vel6[5]),
        float(effort6[0]),
        float(effort6[1]),
        float(effort6[2]),
        float(effort6[3]),
        float(effort6[4]),
        float(effort6[5]),
    )


class HilMujocoServer:
    """运行在 Y7000 上的 500Hz 硬实时步进 MuJoCo HIL 物理仿真服务端。"""

    def __init__(
        self,
        bind_ip: str = "0.0.0.0",
        cmd_port: int = 19091,
        target_ip: str = "192.168.10.100",
        state_port: int = 19090,
        physics_hz: int = 500,
        send_json: bool = False,
    ) -> None:
        self.bind_ip = bind_ip
        self.cmd_port = int(cmd_port)
        self.target_addr = (target_ip, int(state_port))
        self.dt = 1.0 / float(physics_hz)
        self.send_json = bool(send_json)

        self.sim = SO100TabletopSim(enable_cameras=False)
        self.sim.reset()

        # 备份标称执行器增益与偏置参数，用于真实模拟 `disable_torque` 断电重力下垂效果
        self._nominal_gainprm = self.sim.model.actuator_gainprm.copy()
        self._nominal_biasprm = self.sim.model.actuator_biasprm.copy()
        self.torque_enabled = True
        self.target_q6 = self.sim.get_joint_pos6().copy()

        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_sock.bind((self.bind_ip, self.cmd_port))
        self.rx_sock.setblocking(False)

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx_sock.setblocking(False)

        self.rx_cmd_count = 0
        self.tx_state_count = 0
        self.last_rx_seq = 0
        self._stop_event = threading.Event()

    def _set_actuator_torque_enable(self, enable: bool) -> None:
        if enable == self.torque_enabled:
            return
        self.torque_enabled = enable
        if enable:
            self.sim.model.actuator_gainprm[:] = self._nominal_gainprm
            self.sim.model.actuator_biasprm[:] = self._nominal_biasprm
        else:
            self.sim.model.actuator_gainprm[:] = 0.0
            self.sim.model.actuator_biasprm[:] = 0.0

    def _drain_latest_command(self) -> None:
        """非阻塞抽干内核 UDP 接收队列，仅采用最新到达的控制指令推进当前 2ms 物理步。"""
        while True:
            try:
                raw, _peer = self.rx_sock.recvfrom(1024)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break

            parsed = decode_command_datagram(raw)
            if parsed is None:
                continue
            cmd_type, seq_id, pos_des = parsed
            self.rx_cmd_count += 1
            self.last_rx_seq = seq_id

            if cmd_type == 0:
                self._set_actuator_torque_enable(False)
            elif pos_des is not None:
                self._set_actuator_torque_enable(True)
                self.target_q6 = np.clip(pos_des, SO100_JOINT_LIMITS[:, 0], SO100_JOINT_LIMITS[:, 1])

    def step_once(self) -> None:
        """执行一次 [抽干指令 -> 2ms MuJoCo 动力学步进 -> 回传 168B 状态帧] 完整闭环。"""
        self._drain_latest_command()

        if self.torque_enabled:
            self.sim.data.ctrl[:6] = self.target_q6
        else:
            self.sim.data.ctrl[:6] = 0.0

        mujoco.mj_step(self.sim.model, self.sim.data)

        pos6 = self.sim.get_joint_pos6()
        vel6 = self.sim.get_joint_vel6()
        effort6 = self.sim.data.actuator_force[:6].astype(np.float64).copy()

        self.tx_state_count += 1
        pkt = encode_state_datagram(
            seq_id=self.tx_state_count,
            pos6=pos6,
            vel6=vel6,
            effort6=effort6,
            as_json=self.send_json,
        )
        try:
            self.tx_sock.sendto(pkt, self.target_addr)
        except OSError:
            pass

    def serve(self, duration_sec: float = 0.0, verbose: bool = True) -> None:
        if verbose:
            mode_str = "JSON" if self.send_json else "Binary(72B/168B)"
            print(
                f"[HIL MuJoCo Server] 启动成功 ({mode_str}) | "
                f"监听指令 UDP {self.bind_ip}:{self.cmd_port} -> "
                f"回传状态 UDP {self.target_addr[0]}:{self.target_addr[1]}"
            )

        t_start = time.perf_counter()
        next_tick = t_start
        last_log = t_start

        try:
            while not self._stop_event.is_set():
                now = time.perf_counter()
                if duration_sec > 0.0 and (now - t_start) >= duration_sec:
                    break

                self.step_once()
                next_tick += self.dt
                sleep_s = next_tick - time.perf_counter()
                if sleep_s > 0.0002:
                    time.sleep(sleep_s)
                elif sleep_s < -0.020:
                    next_tick = time.perf_counter()

                if verbose and (now - last_log) >= 2.0:
                    q_deg = np.degrees(self.sim.get_joint_pos6()[:3])
                    print(
                        f"  [HIL 统计] tx_state={self.tx_state_count} | rx_cmd={self.rx_cmd_count} | "
                        f"torque={self.torque_enabled} | J1..J3(deg)=[{q_deg[0]:6.1f}, {q_deg[1]:6.1f}, {q_deg[2]:6.1f}]"
                    )
                    last_log = now
        except KeyboardInterrupt:
            if verbose:
                print("\n[HIL MuJoCo Server] 收到退出信号，已停止仿真服务。")

    def stop(self) -> None:
        self._stop_event.set()

    def close(self) -> None:
        self.stop()
        self.rx_sock.close()
        self.tx_sock.close()
        self.sim.close()


def run_hil_loopback_self_test() -> None:
    """在本地 127.0.0.1 模拟 RK3568 C++ `HilUdpBackend` 与 `HilMujocoServer` 字节级互通闭环验证。"""
    test_cmd_port = 29091
    test_state_port = 29090

    board_rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    board_rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    board_rx_sock.bind(("127.0.0.1", test_state_port))
    board_rx_sock.settimeout(0.5)

    board_tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    server = HilMujocoServer(
        bind_ip="127.0.0.1",
        cmd_port=test_cmd_port,
        target_ip="127.0.0.1",
        state_port=test_state_port,
        physics_hz=500,
    )

    desired_q = np.array([0.35, 0.50, 0.75, 0.30, -0.25, 0.015], dtype=np.float64)
    latest_pos = np.zeros(6, dtype=np.float64)
    received_packets = 0

    try:
        for seq in range(1, 161):
            # 构造与 C++ HilUdpCommandPacket 100% 一致的 72 字节小端报文
            cmd_pkt = CMD_STRUCT.pack(
                HIL_CMD_MAGIC,
                1,
                seq,
                time.monotonic_ns(),
                *desired_q.tolist(),
            )
            board_tx_sock.sendto(cmd_pkt, ("127.0.0.1", test_cmd_port))
            server.step_once()

            raw_state, _ = board_rx_sock.recvfrom(512)
            assert len(raw_state) == 168, f"状态包字节数不匹配: {len(raw_state)} != 168"
            unpacked = STATE_STRUCT.unpack(raw_state)
            assert unpacked[0] == HIL_STATE_MAGIC
            latest_pos = np.array(unpacked[4:10], dtype=np.float64)
            received_packets += 1

        # 测试紧急卸力指令 (command_type = 0)
        disable_pkt = CMD_STRUCT.pack(HIL_CMD_MAGIC, 0, 161, time.monotonic_ns(), 0, 0, 0, 0, 0, 0)
        board_tx_sock.sendto(disable_pkt, ("127.0.0.1", test_cmd_port))
        server.step_once()
        assert not server.torque_enabled, "服务端未能正确响应 command_type=0 紧急卸力报文！"
    finally:
        server.close()
        board_rx_sock.close()
        board_tx_sock.close()

    tracking_err = float(np.max(np.abs(latest_pos[:5] - desired_q[:5])))
    assert received_packets == 160 and tracking_err < 0.08, f"HIL 闭环跟踪误差过大: {tracking_err:.4f} rad"
    print("[HIL MuJoCo Server 自检 100% 通过]")
    print(f"  - HilUdpCommandPacket 尺寸 : {CMD_STRUCT.size} Bytes (Magic=0x{HIL_CMD_MAGIC:08X} 'HILC')")
    print(f"  - HilUdpStatePacket   尺寸 : {STATE_STRUCT.size} Bytes (Magic=0x{HIL_STATE_MAGIC:08X} 'HILS')")
    print(f"  - 160 步闭环最大关节跟踪残差: {tracking_err:.5f} rad")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Y7000 千兆网 HIL MuJoCo 硬件在环物理仿真服务端")
    parser.add_argument("--bind-ip", type=str, default="0.0.0.0", help="本地绑定 IP (默认 0.0.0.0，覆盖 192.168.10.1)")
    parser.add_argument("--cmd-port", type=int, default=19091, help="接收 RK3568 电机控制指令 UDP 端口 (默认 19091)")
    parser.add_argument("--rk3568-ip", type=str, default="192.168.10.100", help="RK3568 控制板目标 IP (默认 192.168.10.100)")
    parser.add_argument("--state-port", type=int, default=19090, help="回传仿真状态至 RK3568 的 UDP 端口 (默认 19090)")
    parser.add_argument("--hz", type=int, default=500, help="底层物理步进与状态广播频率 (默认 500Hz)")
    parser.add_argument("--send-json", action="store_true", help="使用可读 JSON 文本替代默认 168B 二进制状态包")
    parser.add_argument("--duration", type=float, default=0.0, help="限时运行秒数 (0 表示常驻运行)")
    parser.add_argument("--self-test", action="store_true", help="执行本机 72B/168B 二进制闭环协议联调自检")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.self_test:
        run_hil_loopback_self_test()
        return

    server = HilMujocoServer(
        bind_ip=args.bind_ip,
        cmd_port=args.cmd_port,
        target_ip=args.rk3568_ip,
        state_port=args.state_port,
        physics_hz=args.hz,
        send_json=args.send_json,
    )
    try:
        server.serve(duration_sec=args.duration, verbose=True)
    finally:
        server.close()


if __name__ == "__main__":
    main()
