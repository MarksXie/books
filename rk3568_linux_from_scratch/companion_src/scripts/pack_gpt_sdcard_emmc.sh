#!/bin/bash
# ==============================================================================
# KickPi K1 Mini (RK3568B2) 纯手工标准 GPT 完整系统镜像铸造脚本
# 执行环境：Ubuntu 26.04 LTS (x86_64) 宿主机（需 sudo 权限运行 losetup 与 mount）
#
# 本脚本完全透明地展示第 12 章讲述的每一个磁盘字节与扇区操作：
#   - 0 ~ 32KB       (扇区 0 ~ 63)      : GPT 分区表头
#   - 32KB ~ 8MB     (扇区 64 起)       : idbloader.img (DDR TPL + U-Boot SPL)
#   - 8MB ~ 16MB     (扇区 16384 起)    : u-boot.itb    (TF-A BL31 + U-Boot Proper)
#   - 16MB ~ 272MB   (扇区 32768 ~ 557055): 第 1 分区 boot (ext4, 256MB, Legacy Bootable)
#   - 272MB ~ 末尾   (扇区 557056 起)   : 第 2 分区 rootfs (ext4, 承载完整 Ubuntu ARM64)
# ==============================================================================

set -euo pipefail

WS_DIR="${WS_DIR:-${HOME}/rk3568-ws}"
OUT_IMG="${WS_DIR}/out/kickpi-k1-mini-ubuntu-mainline.img"
IMG_SIZE_MB=4096   # 默认生成 4GB 镜像（烧入 8G/16G/32G eMMC 后首次启动可自动扩容）

IDBLOADER="${WS_DIR}/out/idbloader.img"
[[ -f "${IDBLOADER}" ]] || IDBLOADER="${WS_DIR}/u-boot/idbloader.img"
UBOOT_ITB="${WS_DIR}/out/u-boot.itb"
[[ -f "${UBOOT_ITB}" ]] || UBOOT_ITB="${WS_DIR}/u-boot/u-boot.itb"
KERNEL_IMG="${WS_DIR}/linux/arch/arm64/boot/Image"
DTB_FILE="${WS_DIR}/linux/arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb"
ROOTFS_DIR="${WS_DIR}/rootfs-ubuntu"

# 固定根分区 PARTUUID（与 extlinux.conf 和 /etc/fstab 严格一致）
ROOT_PARTUUID="614e0000-0000-4b53-8000-1d28000054a9"

if [[ $EUID -ne 0 ]]; then
    echo "[错误] 请使用 sudo 运行本脚本（需要映射 loop 回环块设备并保留 rootfs 文件属主）："
    echo "       sudo WS_DIR=${WS_DIR} bash $0"
    exit 1
fi

for f in "${IDBLOADER}" "${UBOOT_ITB}" "${KERNEL_IMG}" "${DTB_FILE}"; do
    if [[ ! -f "$f" ]]; then
        echo "[错误] 找不到必需的构建产物: $f"
        exit 1
    fi
done

mkdir -p "$(dirname "${OUT_IMG}")"
rm -f "${OUT_IMG}"

echo "==> [步骤 1/6] 创建 ${IMG_SIZE_MB}MB 稀疏空白镜像文件 (不瞬间占满物理硬盘) ..."
truncate -s "${IMG_SIZE_MB}M" "${OUT_IMG}"

echo "==> [步骤 2/6] 使用 sgdisk 写入符合 Rockchip BootROM 规范的 GPT 分区表 ..."
sgdisk -Z "${OUT_IMG}"
# 分区 1 (boot): 起始扇区 32768 (16MB)，结束扇区 557055 (共 256MB)，开启属性位 2 (Legacy BIOS Bootable) 供 U-Boot 搜索
sgdisk -n 1:32768:557055 -c 1:boot   -t 1:8300 -A 1:set:2 "${OUT_IMG}"
# 分区 2 (rootfs): 起始扇区 557056 (272MB) 至镜像末尾预留 64 扇区给 GPT 备份头，固定唯一 PARTUUID
sgdisk -n 2:557056:0     -c 2:rootfs -t 2:8305 -u 2:${ROOT_PARTUUID} "${OUT_IMG}"

echo "==> [步骤 3/6] 将主线 Bootloader 精确烧写至前 16MB 裸扇区偏移处 ..."
# 扇区 64 (32KB): idbloader.img；conv=notrunc 极其关键，防止 dd 截断刚创建的 4GB 镜像！
dd if="${IDBLOADER}" of="${OUT_IMG}" bs=512 seek=64    conv=notrunc,fsync status=progress
# 扇区 16384 (8MB): u-boot.itb
dd if="${UBOOT_ITB}" of="${OUT_IMG}" bs=512 seek=16384 conv=notrunc,fsync status=progress

echo "==> [步骤 4/6] 映射回环块设备 (losetup -Pf) 并格式化 ext4 文件系统 ..."
LOOP_DEV=$(losetup -Pf --show "${OUT_IMG}")
trap 'umount -R /mnt/rk_Pack_boot /mnt/rk_Pack_root 2>/dev/null || true; losetup -d "${LOOP_DEV}" 2>/dev/null || true' EXIT

mkfs.ext4 -F -L "boot"   "${LOOP_DEV}p1"
mkfs.ext4 -F -L "rootfs" "${LOOP_DEV}p2"

echo "==> [步骤 5/6] 填充第 1 分区 (boot: Image + DTB + extlinux.conf) ..."
mkdir -p /mnt/rk_Pack_boot /mnt/rk_Pack_root
mount "${LOOP_DEV}p1" /mnt/rk_Pack_boot
mkdir -p /mnt/rk_Pack_boot/extlinux
cp "${KERNEL_IMG}" /mnt/rk_Pack_boot/Image
cp "${DTB_FILE}"   /mnt/rk_Pack_boot/rk3568-kickpi-k1-mini.dtb

cat <<EOF > /mnt/rk_Pack_boot/extlinux/extlinux.conf
default KickPi-K1-Mini-Ubuntu-Mainline
timeout 20
menu title KickPi K1 Mini Mainline Boot Menu

label KickPi-K1-Mini-Ubuntu-Mainline
    menu label Ubuntu LTS ARM64 (Mainline Linux 6.12 LTS)
    linux /Image
    fdt /rk3568-kickpi-k1-mini.dtb
    append earlycon=uart8250,mmio32,0xfe660000 console=ttyS2,1500000n8 console=tty1 root=PARTUUID=${ROOT_PARTUUID} rootfstype=ext4 rootwait rw
EOF
sync
umount /mnt/rk_Pack_boot

echo "==> [步骤 6/6] 使用 rsync -aHAX 完整拷入 Ubuntu ARM64 根文件系统 (保留全部权限、软硬链接与能力位) ..."
mount "${LOOP_DEV}p2" /mnt/rk_Pack_root
rsync -aHAX --info=progress2 "${ROOTFS_DIR}/" /mnt/rk_Pack_root/
sync
umount /mnt/rk_Pack_root

losetup -d "${LOOP_DEV}"
trap - EXIT
rmdir /mnt/rk_Pack_boot /mnt/rk_Pack_root

echo "=================================================================="
echo " [成功] 完整可启动 GPT 镜像已生成: ${OUT_IMG}"
echo "   - 刷入 TF 卡命令: sudo dd if=${OUT_IMG} of=/dev/sdX bs=4M status=progress conv=fsync"
echo "   - 刷入板载 eMMC : rkdeveloptool wl 0 ${OUT_IMG}"
echo "=================================================================="
