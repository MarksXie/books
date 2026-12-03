#!/bin/sh
# ==============================================================================
# KickPi K1 Mini (RK3568) 原厂系统硬件参数与引脚逆向摸底脚本
# 用途：在【尚未刷机的板载原厂 Linux 系统】中以 root 权限执行本脚本，
#       一键导出二进制设备树 FDT、GPIO 占用表、Pinctrl 复用状态、电源树电压与外设列表。
# 用法：
#   chmod +x extract_board_hwinfo.sh
#   sudo ./extract_board_hwinfo.sh
# 然后将生成的 kickpi_hw_probe.tar.gz 拷回 Ubuntu 26.04 笔记本反编译分析。
# ==============================================================================

set -e

OUT_DIR="/tmp/kickpi_hw_probe"
rm -rf "${OUT_DIR}"
mkdir -p "${OUT_DIR}"

echo "[1/7] 导出当前运行内核的原始二进制设备树 (/sys/firmware/fdt) ..."
if [ -f /sys/firmware/fdt ]; then
    cp /sys/firmware/fdt "${OUT_DIR}/vendor_running.dtb"
    echo "      -> 已保存至 vendor_running.dtb"
fi

echo "[2/7] 采集内核版本、启动参数 (cmdline) 与 CPU/内存布局 ..."
uname -a > "${OUT_DIR}/kernel_cmdline_mem.txt"
cat /proc/cmdline >> "${OUT_DIR}/kernel_cmdline_mem.txt"
free -h >> "${OUT_DIR}/kernel_cmdline_mem.txt"
lscpu >> "${OUT_DIR}/kernel_cmdline_mem.txt" 2>/dev/null || cat /proc/cpuinfo >> "${OUT_DIR}/kernel_cmdline_mem.txt"

echo "[3/7] 挂载 debugfs 并导出全板 GPIO 实时电平与驱动申请表 ..."
mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
if [ -f /sys/kernel/debug/gpio ]; then
    cat /sys/kernel/debug/gpio > "${OUT_DIR}/debugfs_gpio.txt"
fi

echo "[4/7] 导出 Rockchip Pinctrl 引脚复用与上下拉硬件寄存器映射 ..."
for f in /sys/kernel/debug/pinctrl/*/pinmux-pins /sys/kernel/debug/pinctrl/*/pinconf-pins; do
    if [ -f "$f" ]; then
        fname=$(echo "$f" | tr '/' '_')
        cat "$f" > "${OUT_DIR}/${fname}.txt"
    fi
done

echo "[5/7] 导出极其关键的 PMIC (RK809) 与板载 Regulator 供电树电压真值表 ..."
if [ -f /sys/kernel/debug/regulator/regulator_summary ]; then
    cat /sys/kernel/debug/regulator/regulator_summary > "${OUT_DIR}/regulator_summary.txt"
fi

echo "[6/7] 采集存储分区 (eMMC/SD)、网卡 PHY、I2C、USB 与 SDIO Wi-Fi 设备 ID ..."
lsblk -o NAME,MAJ:MIN,SIZE,RO,TYPE,MOUNTPOINT,PARTLABEL,PARTUUID > "${OUT_DIR}/storage_lsblk.txt" 2>/dev/null || true
ip -d link > "${OUT_DIR}/network_links.txt" 2>/dev/null || true
dmesg | grep -iE "rk809|gmac|eth|phy|mdio|mmc|sdio|usb|hdmi|vop|wlan|wifi|bt|ttyS" > "${OUT_DIR}/dmesg_key_peripherals.txt" || true

# 扫描 SDIO 总线上的板载 Wi-Fi 模组 Vendor ID 与 Device ID
for dev in /sys/bus/sdio/devices/*; do
    if [ -d "$dev" ]; then
        echo "${dev}: vendor=$(cat ${dev}/vendor 2>/dev/null) device=$(cat ${dev}/device 2>/dev/null)" >> "${OUT_DIR}/sdio_wifi_ids.txt"
    fi
done

echo "[7/7] 打包全部硬件逆向摸底数据 ..."
tar -czf /tmp/kickpi_hw_probe.tar.gz -C /tmp kickpi_hw_probe
echo "=================================================================="
echo " 采集完成！数据包位于: /tmp/kickpi_hw_probe.tar.gz"
echo " 请在 Ubuntu 26.04 笔记本上使用 scp 拉取该压缩包："
echo "   scp root@<开发板IP>:/tmp/kickpi_hw_probe.tar.gz ~/rk3568-ws/hw-probe/"
echo " 然后在笔记本上反编译 DTB："
echo "   dtc -I dtb -O dts -o vendor_running.dts vendor_running.dtb"
echo "=================================================================="
