# 《从零构建 RK3568 主线 Linux 完整系统：KickPi K1 Mini 全栈实战指南》

> **纯手工独立组件拼装 · 上游主线（Mainline）源码 · 零黑盒脚本 · 每一步底层原理深度拆解**

本指南专为拥有 **KickPi K1 Mini（Rockchip RK3568B2）** 开发板、并以 **x86_64 架构 Ubuntu 26.04 LTS** 作为开发宿主机的开发者打造。我们将彻底抛弃瑞芯微（Rockchip）官方庞大臃肿的黑盒一键编译 SDK（`build.sh`），从最底层的芯片上电复位向量开始，使用原生交叉编译工具链，亲手一块块锻造并拼装出完整的现代主线 Linux 操作系统。

---

## 一、 核心技术栈锚定（全书统一基准）

| 层级 / 组件 | 采用方案与源码分支 | 产物文件 | 存储物理位置 / 角色 |
| :--- | :--- | :--- | :--- |
| **开发宿主机** | Ubuntu 26.04 LTS (`x86_64`) | `aarch64-linux-gnu-gcc` 等 | 交叉编译、TFTP/NFS 服务端、`chroot` 定制与 USB 烧录 |
| **一级引导 (TPL)** | Rockchip `rkbin` DDR 初始化固件 | `rk3568_ddr_1560MHz_v1.21.bin` | 打包进 `idbloader.img`（负责 LPDDR4 内存训练与初始化） |
| **二级引导 (SPL)** | Denx 主线 U-Boot SPL (`v2025.01+`) | `u-boot-spl.bin` | 打包进 `idbloader.img`，烧录于偏移 **`64` 扇区 (`0x40`, 32KB)** |
| **EL3 安全固件** | 主线 Trusted Firmware-A (`TF-A v2.12+`) | `bl31.elf` | 打包进 `u-boot.itb`（提供 ARMv8 EL3 安全监控与 PSCI 多核电源管理） |
| **三级引导 (Bootloader)** | Denx 主线 U-Boot Proper (`v2025.01+`) | `u-boot.itb` (FIT Image) | 烧录于偏移 **`16384` 扇区 (`0x4000`, 8MB)**，支持网口 TFTP 与 `extlinux` |
| **操作系统内核** | Kernel.org 主线 **Linux 6.12 LTS** | `Image` + `rk3568-kickpi-k1-mini.dtb` | 存放于第 1 分区 (`boot`, `ext4`/FAT) 或通过 TFTP 加载至内存 |
| **阶段一 Rootfs** | 纯手搓主线 **BusyBox (`1.37+`)** + `glibc` | `initramfs.cpio.gz` / NFS 目录 | 验证内核启动闭环，彻底揭秘 `PID 1` 与虚拟文件系统挂载机制 |
| **阶段二 Rootfs** | 纯手工 `debootstrap` **Ubuntu 24.04/26.04 LTS (`arm64`)** | 完整 `ext4` 根文件系统分区 | 存放于第 2 分区 (`rootfs`)，含 `systemd`、APT、SSH、Mesa GPU 栈 |
| **外设覆盖深度** | 全功能主线驱动 + 外部无线 `.ko` 移植 | 内核模块 `/lib/modules/6.12.x/` | CPU 调频/温控、RK809 电源/RTC/音频、eMMC/TF、千兆网口、USB2/3、GPIO/I2C/SPI/PWM、VOP2 HDMI + Panfrost GPU、Wi-Fi/BT |

---

## 二、 RK3568 全链路启动与调试架构图

```mermaid
flowchart LR
    ROM["芯片内部 Maskrom\n(固化于 SoC ROM)"] -->|"轮询 SPI -> eMMC -> SD\n加载 0x40 扇区至 SRAM"| TPL["rkbin DDR TPL\n(初始化外部 LPDDR4)"]
    TPL -->|"返回 BootROM 后\n继续加载 SPL"| SPL["主线 U-Boot SPL\n(解析 0x4000 扇区 FIT)"]
    SPL -->|"加载至安全内存并跳转 EL3"| BL31["主线 TF-A (BL31)\n(初始化 PSCI 服务)"]
    BL31 -->|"降权切换至 EL2 非安全态"| UBOOT["主线 U-Boot Proper\n(点亮网口/存储，解析 extlinux)"]
    UBOOT -->|"传入 DTB 物理地址\n跳转至 Image 入口"| KERNEL["主线 Linux 6.12 LTS\n(驱动全板硬件外设)"]
    KERNEL -->|"挂载 Rootfs\n执行 /sbin/init"| USER["用户空间 PID 1\n(阶段1 BusyBox / 阶段2 Ubuntu)"]
```

---

## 三、 全书章节导航

请在开始动手前先通读 **[CONVENTIONS.md](CONVENTIONS.md)**，熟悉本手册统一的环境变量、目录布局、终端提示符区分规范与硬件安全红线。

### 第一部分：底层摸底、工具链与主线引导程序构建
- **[第 1 章：RK3568 启动链路全景与原厂硬件逆向摸底](chapters/01_第1章_启动链路全景与原厂硬件逆向摸底.md)**
  芯片启动状态机、存储扇区物理偏移真相、1.5M 波特率串口连接，以及在刷机前从原厂系统反编译 `/sys/firmware/fdt` 与 `debugfs` 提取全板 GPIO/供电真值表。
- **[第 2 章：Ubuntu 26.04 交叉编译环境与工具链精讲](chapters/02_第2章_Ubuntu26.04交叉编译环境与工具链精讲.md)**
  x86_64 到 AArch64 交叉编译本质、全套构建依赖包逐个拆解、开源烧录工具 `rkdeveloptool` 源码编译与 `udev` 免 root 规则配置。
- **[第 3 章：从零构建主线 Bootloader（rkbin + TF-A + U-Boot）](chapters/03_第3章_构建主线Bootloader_rkbin与TF-A与U-Boot.md)**
  提取 DDR 固件、编译主线 TF-A 生成 `bl31.elf`、裁剪适配主线 U-Boot，并通过 `binman` 与手工 `mkimage` 双视角拆解 `idbloader.img` 和 `u-boot.itb` 的合成过程。
- **[第 4 章：TF 卡安全破冰启动与 U-Boot 底层交互探秘](chapters/04_第4章_TF卡安全破冰启动与U-Boot底层交互探秘.md)**
  在不触碰板载原厂 eMMC 的前提下，手工用 `sgdisk` 与 `dd` 制作 GPT 破冰启动 TF 卡，逐行解读串口首屏启动日志，玩转 U-Boot 硬件探测命令。
- **[第 5 章：TFTP 与 NFS 千兆网口极速热调试环境搭建](chapters/05_第5章_TFTP与NFS千兆网口极速热调试环境搭建.md)**
  科学规划物理内存加载地址（防踩踏覆盖），在 Ubuntu 26.04 上搭建 TFTP + NFSv3/v4 服务，实现“改完代码 5 秒内开发板跑上新内核/设备树”的极速工作流。

### 第二部分：主线内核、从零手写设备树与最小系统闭环
- **[第 6 章：主线 Linux 内核裁剪与最小启动设备树手写](chapters/06_第6章_主线Linux内核裁剪与最小启动设备树手写.md)**
  精读 `rk3568.dtsi`，对照原理图与第 1 章真值表从零手写 `rk3568-kickpi-k1-mini.dts`（CPU 调频、RK809 PMIC 全电源轨电压红线、eMMC/TF、UART2），完成主线 Linux 6.12 LTS 编译。
- **[第 7 章：第一阶段 Rootfs —— 纯手搓 BusyBox 揭秘 PID 1](chapters/07_第7章_第一阶段Rootfs_纯手搓BusyBox揭秘PID1.md)**
  深入 `kernel_init()` 源码，交叉编译 BusyBox，用 `readelf` 手工剥离拷贝 `glibc` 动态链接库，手写 `inittab` 与 `rcS`，以 `initramfs` 与 NFS 双模式首次进入自制 Linux Shell。
- **[第 8 章：核心外设全调通（千兆网口、USB 2.0/3.0、GPIO 与工业总线）](chapters/08_第8章_核心外设全调通_千兆网口与USB与GPIO总线.md)**
  攻克 RTL8211F 千兆以太网 RGMII 延时校准、USB2/USB3 `combphy` 高速 PHY 与 VBUS 供电使能、板载心跳灯 LED、`libgpiod` 字符设备引脚换算、TSADC 温控及 I2C/SPI/PWM。

### 第三部分：完整 Ubuntu 构建、多媒体无线进阶与 eMMC 量产固化
- **[第 9 章：第二阶段 Rootfs —— 手工构建完整 Ubuntu ARM64 系统](chapters/09_第9章_第二阶段Rootfs_手工构建完整Ubuntu_ARM64系统.md)**
  使用 `debootstrap --foreign` + `qemu-aarch64-static` + `chroot` 从零构建纯净 Ubuntu LTS 根文件系统，配置 `systemd` 串口终端、网络、SSH、APT 源并安装主线内核模块。
- **[第 10 章：多媒体进阶 —— VOP2 HDMI 高清显示、Panfrost 开源 GPU 与音频](chapters/10_第10章_多媒体进阶_VOP2_HDMI显示与Panfrost开源GPU及音频.md)**
  手写 `VOP2` 与 `DW-HDMI` OF-Graph 显示管道，激活主线开源 `Panfrost` 驱动点亮 Mali-G52 硬件 3D 加速（实测 `kmscube` 满帧与 Weston 桌面），调通 RK809 I2S/ALSA 声卡。
- **[第 11 章：无线破局 —— 板载 Wi-Fi/BT 上电时序与外部模块移植](chapters/11_第11章_无线破局_板载Wi-Fi与蓝牙上电时序与外部模块移植.md)**
  编写 `mmc-pwrseq` 与 32.768kHz 时钟唤醒 SDIO 无线芯片，详解针对主线 Linux 6.12 交叉编译 Out-of-Tree `.ko` 无线驱动、部署 `/lib/firmware` 并用 `nmcli` / `bluetoothctl` 联网。
- **[第 12 章：量产级 GPT 镜像手工封装与 eMMC Maskrom 烧录固化](chapters/12_第12章_量产级GPT镜像手工封装与eMMC_Maskrom烧录固化.md)**
  纯手工用 `truncate` + `sgdisk` + `losetup` 铸造带首次启动自动扩容功能的单文件 GPT 系统镜像，详解 Maskrom 协议并用 `rkdeveloptool` 烧录固化至板载 eMMC 独立冷启动。

---

## 四、 配套工程源码目录（`companion_src/`）索引

为方便您直接对照或复制到 Ubuntu 26.04 笔记本上使用，所有关键源码与参考脚本均已整理在 `companion_src/` 目录下：

- [`companion_src/dts/rk3568-kickpi-k1-mini.dts`](companion_src/dts/rk3568-kickpi-k1-mini.dts)：带详尽中文硬件映射注释的完整主线板级设备树参考文件。
- [`companion_src/configs/kickpi_k1_mini_linux612.fragment`](companion_src/configs/kickpi_k1_mini_linux612.fragment)：主线 Linux 6.12 LTS 内核驱动配置增量片段。
- [`companion_src/boot/extlinux.conf`](companion_src/boot/extlinux.conf)：U-Boot 标准 `extlinux` 引导菜单配置文件。
- [`companion_src/boot/tftp_nfs_boot.cmd`](companion_src/boot/tftp_nfs_boot.cmd)：U-Boot 千兆网口 TFTP + NFS 极速热调试引导脚本。
- [`companion_src/busybox_skel/`](companion_src/busybox_skel/)：阶段一 BusyBox 根文件系统的 `/etc/inittab`、`/etc/init.d/rcS` 与 `/etc/fstab` 骨架文件。
- [`companion_src/scripts/extract_board_hwinfo.sh`](companion_src/scripts/extract_board_hwinfo.sh)：在板载原厂系统中一键提取反编译 DTB 与全板 GPIO/电源状态的硬件摸底脚本。
- [`companion_src/scripts/pack_gpt_sdcard_emmc.sh`](companion_src/scripts/pack_gpt_sdcard_emmc.sh)：纯手工创建 GPT 分区并封装 Bootloader、Boot 与 Ubuntu Rootfs 的镜像生成脚本。
