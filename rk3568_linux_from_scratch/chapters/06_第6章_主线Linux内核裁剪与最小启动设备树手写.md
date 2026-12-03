# 第 6 章：主线 Linux 内核裁剪与最小启动设备树手写

万事俱备，本章我们将直捣整个操作系统的心脏——拉取 **Kernel.org 官方上游主线 Linux 6.12 LTS（长期支持版）** 源码，深入剖析 ARM64 设备树（Device Tree）继承体系，结合第 1 章建立的《硬件关键参数真值表》，**从空白文件开始逐节点手写 `rk3568-kickpi-k1-mini.dts` 的最小核心骨架**，并完成内核精准裁剪与交叉编译！

在开始前，请确保当前终端已加载交叉编译环境变量：
```bash
[Host-Ubuntu]$ source ~/rk3568-ws/env.sh
```

---

## 6.1 步骤一：获取主线 Linux 6.12 LTS 源码并读懂目录架构

### 1. 为什么要选主线 Linux 6.12 LTS？
Linux 社区每年发布约 5 个主线大版本，其中每年年底选定一个 **LTS（Long Term Support，长期维护版）**。Linux 6.12 LTS 不仅完整合入了 RK3568 的 **VOP2 显示控制器、DW-HDMI、Naneng USB3/PCIe Combo PHY、RK809 PMIC/Codec 以及 Panfrost Mali-G52 开源 GPU 驱动**，而且代码极其现代规范，没有厂商 BSP 内核中数十万行未经审查的私有魔改补丁。

### 2. 克隆源码（含国内高速镜像加速技巧）

```bash
[Host-Ubuntu]$ cd ${RK_WS}
# 官方上游主线稳定版仓库（若直连 git.kernel.org 较慢，可替换为清华 TUNA 镜像: https://mirrors.tuna.tsinghua.edu.cn/git/linux-stable.git）
[Host-Ubuntu]$ git clone --depth=1 --branch linux-6.12.y \
    https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git linux
[Host-Ubuntu]$ cd ${RK_WS}/linux
```

### 3. 精读 RK3568 主线设备树的“三层继承金字塔”
为什么我们手写一块新开发板的设备树只需要几百行，而不是两万行？打开 `arch/arm64/boot/dts/rockchip/` 目录，您会发现上游内核采用了极其精妙的 **C 预处理器 `#include` 三层分离架构**：

```mermaid
flowchart TD
    L1["第 1 层: rk356x.dtsi (芯片家族共性层)\n定义 RK3566/RK3568 共有的 4×Cortex-A55、GICv3 中断、\nCRU 时钟树、UART0~9、I2C0~5、SPI、MMC、VOP2 寄存器基址\n注意: 所有外设默认均为 status = \"disabled\"!"]
    L2["第 2 层: rk3568.dtsi (具体芯片差异层)\n#include \"rk356x.dtsi\"\n补充 RK3568 独有而 RK3566 没有的硬件:\n双千兆 MAC (gmac0)、USB3 Host、PCIe 3.0 控制器与 CPU 2.0GHz OPP 表"]
    L3["第 3 层: rk3568-kickpi-k1-mini.dts (我们手写的板级层!)\n#include \"rk3568.dtsi\"\n描述 PCB 电路板外部连线: PMIC 芯片供电轨、IO 电压域、\n具体引出了哪几个口并将其改为 status = \"okay\""]

    L1 --> L2 --> L3
```

**核心设计哲学**：
- `.dtsi`（Device Tree Source Include）描述的是 **SoC 硅片内部固定不变的事实**（例如 `uart2` 的寄存器物理基地址永远是 `0xfe660000`，中断号永远是 `GIC_SPI 118`），全部默认关闭（`status = "disabled"`）。
- `.dts`（Board Device Tree Source）描述的是 **KickPi 硬件工程师画在 PCB 电路板上的连线**！通过 `&节点标签 { ... };` 语法引用并唤醒硅片里的控制器。

---

## 6.2 步骤二：从零手写 `rk3568-kickpi-k1-mini.dts`（最小核心系统版）

为了让复杂问题简单化，我们遵循嵌入式 Bring-up 的黄金法则——**“先最小闭环，再逐步叠加”**。
在本章的第一版设备树中，我们只写入**让 Linux 内核安全跑起来并访问存储所必需的 5 大核心模块**（千兆网口、USB、HDMI、GPU 与 Wi-Fi 将在第 8、10、11 章逐块追加；若您想直接查看最终完整版，可随时对照 [`companion_src/dts/rk3568-kickpi-k1-mini.dts`](../companion_src/dts/rk3568-kickpi-k1-mini.dts)）。

我们在 `arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dts` 创建文件，并**逐段理解每一行代码的硬件生死意义**：

### 模块 1：头文件、板卡身份标识与早期串口绑定
```dts
// SPDX-License-Identifier: (GPL-2.0+ OR MIT)
/dts-v1/;

#include <dt-bindings/gpio/gpio.h>
#include <dt-bindings/pinctrl/rockchip.h>
#include "rk3568.dtsi"

/ {
	model = "KickPi K1 Mini (RK3568B2 Mainline)";
	compatible = "kickpi,k1-mini", "rockchip,rk3568";

	aliases {
		mmc0 = &sdhci;      /* 强制将板载 eMMC 固定为 /dev/mmcblk0 */
		mmc1 = &sdmmc0;     /* 强制将外置 TF 卡固定为 /dev/mmcblk1 */
	};

	chosen: chosen {
		stdout-path = "serial2:1500000n8";
	};
```
**逐属性原理解析**：
- `compatible = "kickpi,k1-mini", "rockchip,rk3568";`：字符串列表**从左到右由具体到通用**。内核启动最早期会扫描 `compatible` 匹配平台级初始化代码——它不认识我们自创的 `"kickpi,k1-mini"` 没关系，向右退一步立刻匹配上 `"rockchip,rk3568"`！
- **`aliases`（防分区漂移神器！）**：现代 Linux 内核采用异步并行探测（Async Probe）存储控制器。如果不写 `aliases`，有时没插 TF 卡时 eMMC 叫 `mmcblk0`，插了 TF 卡重启后 TF 卡抢先初始化完变成了 `mmcblk0`、eMMC 变成了 `mmcblk1`！写死 `mmc0 = &sdhci` 后，无论插不插卡，板载 eMMC 永远雷打不动叫 `/dev/mmcblk0`！
- `stdout-path = "serial2:1500000n8"`：`serial2` 是 `rk356x.dtsi` 中预先为 `&uart2` 定义好的别名，告诉内核默认把控制台绑定到 `UART2`、波特率 `1.5Mbps`、8 位数据无校验 1 停止位。

### 模块 2：主板级输入母线与 RK809-5 PMIC 电源树（最高安全红线区！）

> [!CAUTION]
> **动笔前必查**：请打开第 1 章导出的 `~/rk3568-ws/hw-probe/regulator_summary.txt` 与 `vendor_running.dts`，逐项核对 `DCDC_REG1~5`、`LDO_REG1~9` 及 `&pmu_io_domains` 的电压值是否与下方标准参考设计完全一致！

继续在同一文件的根节点 `/` 内写入主供电母线，并在根节点外启用 `&i2c0` 挂载独立 CPU 降压芯片（`vdd_cpu`）与 **RK809-5 PMIC**：

```dts
	dc_5v: dc-5v-regulator {
		compatible = "regulator-fixed";
		regulator-name = "dc_5v";
		regulator-always-on;
		regulator-boot-on;
		regulator-min-microvolt = <5000000>;
		regulator-max-microvolt = <5000000>;
	};

	vcc3v3_sys: vcc3v3-sys-regulator {
		compatible = "regulator-fixed";
		regulator-name = "vcc3v3_sys";
		regulator-always-on;
		regulator-boot-on;
		regulator-min-microvolt = <3300000>;
		regulator-max-microvolt = <3300000>;
		vin-supply = <&dc_5v>;
	};

	vcc3v3_sd: vcc3v3-sd-regulator {
		compatible = "regulator-fixed";
		regulator-name = "vcc3v3_sd";
		regulator-always-on;
		regulator-boot-on;
		regulator-min-microvolt = <3300000>;
		regulator-max-microvolt = <3300000>;
		vin-supply = <&vcc3v3_sys>;
	};
}; /* 根节点 '/' 到此闭合，下方均为对 rk3568.dtsi 已有节点的引用扩充 */
```

接着配置 CPU 四核调频供电引用与 `&i2c0`（RK809-5 PMIC 及 `&pmu_io_domains`）：
- **`regulator-always-on` 的生死意义**：Linux 内核启动到末尾（`late_initcall` 阶段）有一个极其冷酷的清理机制——**`regulator_init_complete()`**！它会遍历全板所有电源轨，如果发现某路电源（比如给内存供电的 `vcc_ddr` 或给总线供电的 `vdd_logic`）没有任何具体设备驱动显式声明引用它，且没标 `regulator-always-on`，内核会以为这路电闲置没用，**当场发 I2C 指令命令 RK809 把内存电源关掉**！板子会在启动到最后一秒瞬间断电猝死！因此，核心系统电源轨必须严格标注 `regulator-always-on;`！
- **`&pmu_io_domains`（IO 电压域配置）**：RK3568 的外围引脚分为 `vccio1 ~ vccio7` 七个独立供电组。硬件上某组引脚外接了 `1.8V` 还是 `3.3V`，软件上**必须**通过 `&pmu_io_domains` 如实填入寄存器通知芯片内部电平转换器！
  - 若硬件接 `1.8V` 而软件错配成 `3.3V`：信号失真甚至长期过压损伤内部耐压管；
  - 若硬件接 `3.3V` 而软件错配成 `1.8V`：内部启动过压保护钳位，导致该组引脚（如千兆网口 RGMII）完全收不到高速信号！

### 模块 3：点亮 UART2 串口、板载 eMMC (`&sdhci`) 与 TF 卡槽 (`&sdmmc0`)

```dts
&uart2 {
	status = "okay";
};

/* 板载 eMMC 5.1 控制器：8位数据线 + Data Strobe 硬件选通，工作在 200MHz HS200 高速模式 */
&sdhci {
	bus-width = <8>;
	max-frequency = <200000000>;
	non-removable;
	pinctrl-names = "default";
	pinctrl-0 = <&emmc_bus8 &emmc_clk &emmc_cmd &emmc_datastrobe>;
	vmmc-supply = <&vcc_3v3>;   /* eMMC 闪存颗粒阵列核心供电 3.3V */
	vqmmc-supply = <&vcc_1v8>;  /* eMMC IO 信号线固定电平 1.8V */
	status = "okay";
};

/* 外置 MicroSD (TF) 卡槽：4位数据线，支持 UHS-I SDR104 高速卡自动切 1.8V 信号 */
&sdmmc0 {
	bus-width = <4>;
	cap-sd-highspeed;
	cd-gpios = <&gpio0 RK_PA4 GPIO_ACTIVE_LOW>; /* 卡插入检测脚：插卡接地拉低 */
	disable-wp;                                 /* MicroSD 卡座无机械写保护开关，必须禁用 */
	pinctrl-names = "default";
	pinctrl-0 = <&sdmmc0_bus4 &sdmmc0_clk &sdmmc0_cmd &sdmmc0_det>;
	sd-uhs-sdr104;
	vmmc-supply = <&vcc3v3_sd>;
	vqmmc-supply = <&vccio_sd>; /* 连接 RK809 LDO5，支持从 3.3V 动态降压至 1.8V 进入高速模式 */
	status = "okay";
};
```

> **实操落地指令**：在工程实践中，您可以直接将我们为您精心校对好完整电源树与外设节点的 [`companion_src/dts/rk3568-kickpi-k1-mini.dts`](../companion_src/dts/rk3568-kickpi-k1-mini.dts) 拷入内核目录，然后将其加入同目录的 `Makefile` 中：

```bash
[Host-Ubuntu]$ cp /path/to/companion_src/dts/rk3568-kickpi-k1-mini.dts \
    ${RK_WS}/linux/arch/arm64/boot/dts/rockchip/

# 将我们的新设备树注册进 Rockchip ARM64 设备树 Makefile，使其随 make dtbs 一并编译
[Host-Ubuntu]$ echo 'dtb-$(CONFIG_ARCH_ROCKCHIP) += rk3568-kickpi-k1-mini.dtb' >> \
    ${RK_WS}/linux/arch/arm64/boot/dts/rockchip/Makefile
```

先单独编译一次设备树，检验我们的 `.dts` 语法与引脚引用是否 **零错误通过**：
```bash
[Host-Ubuntu]$ cd ${RK_WS}/linux
[Host-Ubuntu]$ make defconfig
[Host-Ubuntu]$ make rockchip/rk3568-kickpi-k1-mini.dtb
```
看到输出 **`DTC     arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb`** 且没有任何语法报错，说明您亲手部署的主线板级设备树已编译成功！

---

## 6.3 步骤三：精准配置并交叉编译主线 Linux 6.12 LTS 内核

### 1. 为什么要叠加配置片段而不是直接用默认 `defconfig`？
ARM64 主线内核只有一个大一统的默认配置文件 `arch/arm64/configs/defconfig`——它要同时照顾高通、三星、英伟达、苹果 M 系列、瑞芯微等几十家芯片厂商！因此：
1. 许多 RK3568 的专属驱动（如 `CONFIG_SND_SOC_RK817` 声卡、`CONFIG_DRM_PANFROST` GPU 或 `CONFIG_ROCKCHIP_IODOMAIN`）在默认 `defconfig` 中要么没开，要么被设为了 `=m` 模块；
2. **生死关键点**：在第 7 章未装模块前，以及使用 NFS 挂载根文件系统时，**PMIC 电源驱动、IO 电压域驱动、eMMC/SD 存储驱动、千兆以太网驱动（`DWMAC_ROCKCHIP` + `REALTEK_PHY`）以及 `CONFIG_ROOT_NFS` 必须静态编译进内核镜像（`=y`）**！如果它们是 `.ko` 模块（`=m`），内核还没挂载上根文件系统，去哪里读 `.ko` 模块来挂载根文件系统呢？这就陷入了“先有鸡还是先有蛋”的死锁！

### 2. 使用内核官方 `merge_config.sh` 合成黄金 `.config`

将配套仓库中的 [`companion_src/configs/kickpi_k1_mini_linux612.fragment`](../companion_src/configs/kickpi_k1_mini_linux612.fragment) 拷入内核目录并执行官方合并脚本：

```bash
[Host-Ubuntu]$ cd ${RK_WS}/linux
[Host-Ubuntu]$ make ARCH=arm64 defconfig
[Host-Ubuntu]$ ./scripts/kconfig/merge_config.sh -m .config \
    /path/to/companion_src/configs/kickpi_k1_mini_linux612.fragment
[Host-Ubuntu]$ make ARCH=arm64 olddefconfig
```

**参数与原理精讲**：
- `merge_config.sh -m .config xxx.fragment`：内核源码自带的配置合并器，自动以我们的增量片段覆盖默认 `.config` 中的同名选项（`-m` 表示仅做文本合并暂不触发交互询问）。
- `make ARCH=arm64 olddefconfig`：让 `Kconfig` 引擎根据合并后的开关，自动解析并开启所有底层隐藏依赖项（例如开启了 `DRM_PANFROST`，自动帮您勾上 `DRM_SCHED` 与 `IOMMU_IO_PGTABLE_LPAE`），绝不遗漏任何一个前置条件！
- *(若您想打开可视化菜单浏览，可随时运行 `make ARCH=arm64 menuconfig`，按 `/` 键可搜索任意宏名称。)*

### 3. 全核火力全开编译内核镜像、设备树与内核模块

```bash
[Host-Ubuntu]$ make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
    Image dtbs modules -j${JOBS}
```

**三大编译目标详解**：
- `Image`：生成位于 `arch/arm64/boot/Image` 的未压缩 ARM64 标准内核可执行镜像（约 `32MB ~ 38MB`，由 U-Boot 的 `booti` 指令专门引导；另有压缩版 `Image.gz`，在千兆 TFTP 和高速 eMMC 下直接使用 `Image` 省去了单核 CPU 解压耗时，启动更快）。
- `dtbs`：编译全部已注册的设备树，产出 `arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb`（约 `68KB`）。
- `modules`：编译所有标记为 `=m` 的动态内核模块（`.ko`），留待第 9 章一键安装进 Ubuntu 根文件系统。

### 4. 部署至 TFTP 目录立即试飞验证！
编译完成后（现代多核笔记本通常仅需 3 ~ 6 分钟），将新鲜出炉的 `Image` 和 `.dtb` 软链接（或复制）到第 5 章搭建的 `tftpboot/` 目录：

```bash
[Host-Ubuntu]$ cp ${RK_WS}/linux/arch/arm64/boot/Image ${RK_WS}/tftpboot/
[Host-Ubuntu]$ cp ${RK_WS}/linux/arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb ${RK_WS}/tftpboot/
```

现在，打开 `picocom` 串口，按下 KickPi K1 Mini 的复位键（Reset）！
第 5 章放在 TF 卡里的 `boot.scr` 会自动通过网口把这两份文件拉进内存并执行 `booti`！2 秒后，您将激动地在串口看到主线 Linux 6.12 内核飞速刷出初始化日志：
```text
[    0.000000] Booting Linux on physical CPU 0x0000000000 [0x412fd050]
[    0.000000] Linux version 6.12.x (yourname@ubuntu) (aarch64-linux-gnu-gcc ...)
[    0.000000] Machine model: KickPi K1 Mini (RK3568B2 Mainline)
[    0.000000] earlycon: uart8250 at MMIO32 0x00000000fe660000 (options '')
...
[    0.124510] smp: Bringing up secondary CPUs ...
[    0.128932] smp: Brought up 1 node, 4 CPUs
...
[    1.852310] Kernel panic - not syncing: VFS: Unable to mount root fs ...
```

**看到最后这行 `Kernel panic: Unable to mount root fs` 不要慌——此时您应该起立鼓掌！**
因为：
1. `Machine model: KickPi K1 Mini (RK3568B2 Mainline)` 证明内核完美识别了您手写的设备树！
2. `smp: Brought up 1 node, 4 CPUs` 证明主线内核通过第 3 章编译的主线 `TF-A BL31` 成功唤醒了全部 4 颗 Cortex-A55 核心！
3. 它之所以在最后一步停下，仅仅是因为 `~/rk3568-ws/rootfs-busybox` 目录此时还是空的，内核跑完了自己的全部初始化流程，正在急切地等待用户空间的第一个进程 **`PID 1`**！

---

## 6.4 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| U-Boot 打印完 `Starting kernel ...` 后串口彻底死寂，一行字都不出 | 忘加 `earlycon=uart8250,mmio32,0xfe660000` 启动参数，或 `fdt_addr_r` 地址设得离 `kernel_addr_r` 太近被 `36MB` 大内核覆盖踩坏了！ | 严格核对 `kernel_addr_r=0x02080000`、`fdt_addr_r=0x0a100000`（间隔超过 `128MB`），确保 `bootargs` 带有 `earlycon` |
| 内核打印到 `rk808-regulator` 后板子突然掉电重启 | 某路关键供电轨缺少 `regulator-always-on`，或某路电压值与板卡硬件不符 | 对照第 1 章导出的原厂 `regulator_summary.txt` 逐路核对最小/最大微伏数值 |

内核引擎已经成功点火！下一章，我们就来亲手搓出阶段一的 **BusyBox 根文件系统**，揭开内核态切入用户态 `PID 1` 的神秘面纱，敲响自制系统的第一个 Shell 命令！
