#!/usr/bin/env bash
# ==============================================================================
# 《从零构建具身智能》KickPi K1 Mini (RK3568) 板端部署环境一键体检脚本
# 运行上下文: [Board-RK3568]$ bash check_rk3568_ready.sh
# 检查项目:
#   1. Linux 6.12 LTS 内核版本与原生 PREEMPT_RT 硬实时抢占激活状态
#   2. 四核 Cortex-A55 CPU 调频策略是否锁定为 performance 模式
#   3. V4L2 相机设备 (/dev/video* 及 udev 符号链接 /dev/cam_*)
#   4. 机械臂串口总线 (/dev/ttyACM*, /dev/ttyUSB*, /dev/so100_*) 及 latency_timer
#   5. 工业 SocketCAN 接口 (can0) 在线状态
#   6. 千兆直连网口对宿主机 Y7000 (192.168.10.1) 的 Ping 往返微秒级延迟探测
#   7. 当前用户实时调度优先级权限 (ulimit -r / SCHED_FIFO) 与用户组权限
# ==============================================================================

set -u

PASS_COUNT=0
WARN_COUNT=0
FAIL_COUNT=0

HOST_HIL_IP="${1:-192.168.10.1}"

print_pass() {
    printf "  \033[1;32m[PASS]\033[0m %s\n" "$1"
    PASS_COUNT=$((PASS_COUNT + 1))
}

print_warn() {
    printf "  \033[1;33m[WARN]\033[0m %s\n" "$1"
    WARN_COUNT=$((WARN_COUNT + 1))
}

print_fail() {
    printf "  \033[1;31m[FAIL]\033[0m %s\n" "$1"
    FAIL_COUNT=$((FAIL_COUNT + 1))
}

echo "========================================================================"
echo "  RK3568 具身智能边缘控制小脑 (500Hz 硬实时闭环) 环境就绪体检"
echo "========================================================================"

# ------------------------------------------------------------------------------
# 1. 检查内核 PREEMPT_RT 硬实时抢占标志
# ------------------------------------------------------------------------------
echo "[1/7] 检查内核版本与 PREEMPT_RT 硬实时抢占标志"
KERNEL_REL="$(uname -r)"
KERNEL_VER="$(uname -v)"
echo "      当前内核: ${KERNEL_REL} (${KERNEL_VER})"

IS_RT=0
if [[ -f /sys/kernel/realtime ]] && [[ "$(cat /sys/kernel/realtime 2>/dev/null)" == "1" ]]; then
    IS_RT=1
elif echo "${KERNEL_VER} ${KERNEL_REL}" | grep -q "PREEMPT_RT"; then
    IS_RT=1
fi

if [[ "${IS_RT}" -eq 1 ]]; then
    print_pass "内核已开启原生 PREEMPT_RT 硬实时抢占"
else
    print_fail "内核未启用 PREEMPT_RT！请合并 rk3568_embodied_robot_linux612.fragment 重新编译内核"
fi

# ------------------------------------------------------------------------------
# 2. 检查 CPU 调频器 (Governor) 是否处于 performance 模式
# ------------------------------------------------------------------------------
echo "[2/7] 检查四核 Cortex-A55 CPU 频率调节器 (scaling_governor)"
GOV_FILES=(/sys/devices/system/cpu/cpu*/cpufreq/scaling_governor)
if [[ -e "${GOV_FILES[0]}" ]]; then
    NON_PERF=0
    for gf in "${GOV_FILES[@]}"; do
        gov="$(cat "${gf}" 2>/dev/null || echo "unknown")"
        cpu_name="$(basename "$(dirname "$(dirname "${gf}")")")"
        if [[ "${gov}" != "performance" ]]; then
            print_warn "${cpu_name} 当前调频模式为 '${gov}' (建议执行: echo performance | sudo tee ${gf})"
            NON_PERF=$((NON_PERF + 1))
        fi
    done
    if [[ "${NON_PERF}" -eq 0 ]]; then
        print_pass "全部 CPU 核心均已锁定为 performance 最高主频无抖动模式"
    fi
else
    print_warn "未检测到 cpufreq sysfs 节点，可能已在设备树中固定主频运行"
fi

# ------------------------------------------------------------------------------
# 3. 检查 V4L2 视觉相机节点
# ------------------------------------------------------------------------------
echo "[3/7] 检查 V4L2 免驱 USB 相机节点 (/dev/video* & /dev/cam_*)"
shopt -s nullglob
VIDEO_DEVS=(/dev/video*)
if [[ "${#VIDEO_DEVS[@]}" -gt 0 ]]; then
    print_pass "检测到 V4L2 视频设备: ${VIDEO_DEVS[*]}"
else
    print_warn "未检测到 /dev/video* 设备（若当前仅运行无相机状态闭环或 HIL 模式可忽略）"
fi

for symlink_cam in /dev/cam_wrist /dev/cam_top; do
    if [[ -e "${symlink_cam}" ]]; then
        target="$(readlink -f "${symlink_cam}")"
        print_pass "udev 相机固定映射已生效: ${symlink_cam} -> ${target}"
    else
        print_warn "未找到固定相机符号链接 ${symlink_cam}（接入相机后请部署 99-embodied-robot.rules）"
    fi
done

# ------------------------------------------------------------------------------
# 4. 检查机械臂 USB 串口总线 (/dev/ttyACM*, /dev/ttyUSB*, /dev/so100_*)
# ------------------------------------------------------------------------------
echo "[4/7] 检查机械臂串口舵机总线与 USB 低延迟参数"
SERIAL_DEVS=(/dev/ttyACM* /dev/ttyUSB*)
if [[ "${#SERIAL_DEVS[@]}" -gt 0 ]]; then
    print_pass "检测到物理 USB 串口设备: ${SERIAL_DEVS[*]}"
else
    print_warn "未检测到 /dev/ttyACM* 或 /dev/ttyUSB*（HIL 仿真联调模式下无需接入物理串口）"
fi

if [[ -e /dev/so100_follower ]]; then
    print_pass "SO-100 从臂固定串口已就绪: /dev/so100_follower -> $(readlink -f /dev/so100_follower)"
else
    print_warn "未检测到 /dev/so100_follower 固定符号链接"
fi

FTDI_TIMERS=(/sys/bus/usb-serial/devices/*/latency_timer)
for lt in "${FTDI_TIMERS[@]}"; do
    val="$(cat "${lt}" 2>/dev/null || echo "unknown")"
    if [[ "${val}" == "1" ]]; then
        print_pass "FTDI 串口低延迟定时器已优化: ${lt} = 1 ms"
    else
        print_warn "FTDI latency_timer 当前为 ${val} ms (高于 2ms 控制周期，请检查 udev 规则)"
    fi
done
shopt -u nullglob

# ------------------------------------------------------------------------------
# 5. 检查 SocketCAN 接口 (can0)
# ------------------------------------------------------------------------------
echo "[5/7] 检查工业关节电机 SocketCAN 接口 (can0)"
if ip link show can0 >/dev/null 2>&1; then
    CAN_STATE="$(ip -br link show can0 | awk '{print $2}')"
    if [[ "${CAN_STATE}" == "UP" ]]; then
        print_pass "can0 接口在线且处于 UP 状态"
    else
        print_warn "检测到 can0 接口但状态为 ${CAN_STATE} (激活命令: sudo ip link set can0 up type can bitrate 1000000)"
    fi
else
    print_warn "当前未接入 can0 设备（使用 STS3215 串口舵机或 HIL UDP 模式时可忽略）"
fi

# ------------------------------------------------------------------------------
# 6. 检查千兆直连网口与宿主机 Y7000 (192.168.10.1) 往返微秒延迟
# ------------------------------------------------------------------------------
echo "[6/7] 检查千兆有线专网 (${HOST_HIL_IP}) 连通性与微秒级 RTT 延迟"
if command -v ping >/dev/null 2>&1; then
    PING_OUT="$(ping -c 5 -i 0.2 -W 1 "${HOST_HIL_IP}" 2>&1 || true)"
    if echo "${PING_OUT}" | grep -q "rtt min/avg/max"; then
        RTT_LINE="$(echo "${PING_OUT}" | grep "rtt min/avg/max")"
        AVG_MS="$(echo "${RTT_LINE}" | awk -F'/' '{print $5}')"
        AVG_US="$(awk -v ms="${AVG_MS}" 'BEGIN { printf "%.0f", ms * 1000 }')"
        if [[ "${AVG_US}" -lt 800 ]]; then
            print_pass "宿主机 ${HOST_HIL_IP} 千兆直连正常，平均 RTT = ${AVG_MS} ms (~${AVG_US} us < 800 us)"
        else
            print_warn "宿主机 ${HOST_HIL_IP} 可达，但平均 RTT = ${AVG_MS} ms (~${AVG_US} us) 偏高，请确认未误走 Wi-Fi 网桥"
        fi
    else
        print_warn "无法 ping 通宿主机 ${HOST_HIL_IP}（若当前处于板端独立离线闭环模式可忽略）"
    fi
else
    print_warn "系统未安装 ping 工具，跳过网络 RTT 检测"
fi

# ------------------------------------------------------------------------------
# 7. 检查实时线程调度权限 (ulimit -r) 与设备访问用户组
# ------------------------------------------------------------------------------
echo "[7/7] 检查 POSIX SCHED_FIFO 实时优先级配额 (ulimit -r) 与用户组"
RTPRIO_LIMIT="$(ulimit -r 2>/dev/null || echo "0")"
if [[ "${EUID}" -eq 0 ]] || [[ "${RTPRIO_LIMIT}" == "unlimited" ]] || [[ "${RTPRIO_LIMIT}" -ge 80 ]]; then
    print_pass "当前会话允许申请高优先级实时线程 (ulimit -r = ${RTPRIO_LIMIT})"
else
    print_fail "当前用户实时调度配额不足 (ulimit -r = ${RTPRIO_LIMIT} < 80)！请在 /etc/security/limits.d/99-realtime.conf 中添加 '@realtime - rtprio 95' 与 '@realtime - memlock unlimited'"
fi

USER_GROUPS="$(id -Gn)"
for req_grp in dialout video; do
    if echo " ${USER_GROUPS} " | grep -q " ${req_grp} "; then
        print_pass "当前用户已加入 '${req_grp}' 硬件访问组"
    else
        print_warn "当前用户未加入 '${req_grp}' 组 (建议执行: sudo usermod -aG ${req_grp} \$USER)"
    fi
done

echo "========================================================================"
printf "体检汇总: \033[1;32m%d 通过\033[0m | \033[1;33m%d 警告\033[0m | \033[1;31m%d 失败\033[0m\n" \
    "${PASS_COUNT}" "${WARN_COUNT}" "${FAIL_COUNT}"
echo "========================================================================"

if [[ "${FAIL_COUNT}" -gt 0 ]]; then
    exit 1
fi
exit 0
