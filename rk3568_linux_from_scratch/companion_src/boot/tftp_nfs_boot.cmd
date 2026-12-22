# ==============================================================================
# U-Boot 千兆网口 TFTP + NFS 极速热调试引导脚本源码 (tftp_nfs_boot.cmd)
# 编译为二进制 boot.scr 的命令（在 Ubuntu 26.04 宿主机执行）：
#   mkimage -C none -A arm64 -T script -d tftp_nfs_boot.cmd boot.scr
#
# 将生成的 boot.scr 放入破冰 TF 卡的第 1 分区根目录，U-Boot 上电后将自动执行本脚本！
# ==============================================================================

echo "=========================================================="
echo " [KickPi K1 Mini] Starting TFTP + NFS Hot-Debug Boot Flow "
echo "=========================================================="

# 1. 配置点对点调试网络参数（与 Ubuntu 26.04 宿主机有线网口对应）
setenv ipaddr 192.168.10.100
setenv serverip 192.168.10.1
setenv netmask 255.255.255.0

# 2. 定义要拉取的文件名与宿主机 NFS 共享根文件系统绝对路径
#    请将 YOUR_USER 替换为您在 Ubuntu 26.04 笔记本上的实际用户名
setenv kernel_file Image
setenv fdt_file rk3568-kickpi-k1-mini.dtb
setenv nfsroot_path /home/YOUR_USER/rk3568-ws/rootfs-busybox

# 3. 确认安全无冲突的 DRAM 物理加载地址（详见 CONVENTIONS.md 内存规划表）
setenv kernel_addr_r 0x02080000
setenv fdt_addr_r    0x0a100000
setenv ramdisk_addr_r 0x0a200000

# 4. 通过千兆网口从宿主机 TFTP 服务端拉取最新编译的内核与设备树
echo "-> Fetching Kernel (${kernel_file}) to ${kernel_addr_r} ..."
if tftp ${kernel_addr_r} ${kernel_file}; then
    echo "   [OK] Kernel loaded."
else
    echo "   [ERROR] Failed to download Kernel via TFTP! Check Ethernet cable & tftpd-hpa."
    exit 1
fi

echo "-> Fetching DTB (${fdt_file}) to ${fdt_addr_r} ..."
if tftp ${fdt_addr_r} ${fdt_file}; then
    echo "   [OK] DTB loaded."
else
    echo "   [ERROR] Failed to download DTB via TFTP!"
    exit 1
fi

# 5. 组装内核启动命令行参数 (bootargs)
#    nfsvers=3,tcp : 显式指定 NFSv3 TCP 传输，兼容所有阶段极简环境
#    ip=192.168.10.100:192.168.10.1:192.168.10.1:255.255.255.0:k1-mini:eth0:off : 内核态静态配置网卡
setenv bootargs "earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 root=/dev/nfs rw nfsroot=${serverip}:${nfsroot_path},nfsvers=3,tcp ip=${ipaddr}:${serverip}:${serverip}:${netmask}:k1-mini:eth0:off rootwait net.ifnames=0"

echo "-> Booting Mainline Linux Kernel via booti ..."
# 6. 使用 ARM64 专用启动指令 booti 跳转至内核（第二个参数 '-' 表示不使用独立 initramfs）
booti ${kernel_addr_r} - ${fdt_addr_r}
