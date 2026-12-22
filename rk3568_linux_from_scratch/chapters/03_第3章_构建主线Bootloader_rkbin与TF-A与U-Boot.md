# 第 3 章：从零构建主线 Bootloader（rkbin + TF-A + Denx U-Boot）

本章我们将迎来整个硬核之旅的第一次源码锻造实战：完全不依赖任何厂商 SDK 脚本，独立获取并拼装出能点亮 KickPi K1 Mini 内存、CPU 安全态、存储与串口的主线引导程序——**`idbloader.img`** 与 **`u-boot.itb`**（以及合体单文件 **`u-boot-rockchip.bin`**）。

在开始前，请确保当前终端已加载我们在第 2 章编写的环境配置：
```bash
[Host-Ubuntu]$ source ~/rk3568-ws/env.sh
```

---

## 3.1 引导固件拼装全景图：三块源码如何严丝合缝咬合？

主线 Denx U-Boot 为 RK3568 引入了极其优雅的自动化打包器 **`binman`**。但要真正掌控底层，您必须看清这三块原料是如何被锻造成两个烧录镜像的：

```mermaid
flowchart TB
    subgraph Raw["三大独立原材料"]
        DDR["1. rkbin 仓库\nrk3568_ddr_1560MHz_v1.21.bin\n(闭源 TPL: 初始化 LPDDR4)"]
        BL31["2. 主线 TF-A 源码编译\nbuild/rk3568/release/bl31/bl31.elf\n(开源 EL3 安全监控与 PSCI)"]
        UB["3. 主线 Denx U-Boot 源码编译\nu-boot-spl.bin + u-boot-nodtb.bin + u-boot.dtb"]
    end

    subgraph Output["最终生成的引导镜像 (位于 u-boot/ 目录)"]
        IDB["idbloader.img\n(= RKNS 头部签名 + DDR TPL + u-boot-spl.bin)\n烧写偏移: 64 扇区 (32KB)"]
        ITB["u-boot.itb (FIT 多组件镜像)\n(= u-boot-nodtb.bin + bl31 分段 + u-boot.dtb)\n烧写偏移: 16384 扇区 (8MB)"]
        ALL["u-boot-rockchip.bin\n(= idbloader.img + 0填充对齐 + u-boot.itb)\n一键单文件烧写偏移: 64 扇区 (32KB)"]
    end

    DDR --> IDB
    UB --> IDB & ITB
    BL31 --> ITB
    IDB & ITB --> ALL
```

---

## 3.2 步骤一：获取第一块拼图 —— `rkbin`（DDR 初始化固件与 MiniLoader）

### 1. 为什么要做这一步？为什么只有它没法从 C 源码编译？
现代高速内存（LPDDR4 / LPDDR4X 运行在 `1560MHz`，等效数据传输率 `3120 MT/s`）对 PCB 走线等长、信号反射和温度漂移极其敏感。每次芯片上电时，内存控制器（DMC）都必须运行一套复杂的模拟电路**信号完整性训练算法（Read/Write Leveling、Eye Training 眼图校准、ZQ 阻抗校准）**，其中涉及内存颗粒厂商与瑞芯微签有保密协议（NDA）的物理层（PHY）寄存器参数。因此，全球所有主线发行版（包括 Debian 官方、Armbian、Fedora）在 RK3568 上均统一使用瑞芯微官方发布在 GitHub `rkbin` 仓库中的几十 KB 二进制 blob 作为 TPL（Tertiary Program Loader）。

同时，`rkbin` 仓库中还包含我们在第 12 章 USB Maskrom 刷写 eMMC 时必需的握手引导程序 `MiniLoader`！

### 2. 操作步骤与参数详解

```bash
[Host-Ubuntu]$ cd ${RK_WS}
[Host-Ubuntu]$ git clone --depth=1 https://github.com/rockchip-linux/rkbin.git
[Host-Ubuntu]$ ls -lh ${RK_WS}/rkbin/bin/rk35/rk3568_ddr_1560MHz_v*.bin
```

**参数与文件解读**：
- `--depth=1`：`rkbin` 历史提交中包含大量历史芯片二进制更新，体积数 GB；加上 `--depth=1` 浅克隆只拉取最新快照，仅需百余 MB，几秒下完！
- 查看输出的文件列表（例如 `rk3568_ddr_1560MHz_v1.21.bin` 或仓库内最新尾号版本）：
  - **`rk3568`**：适用于全系 RK3568 及工业/商业级改进版 **RK3568B2**（两者内存控制器硬件完全一致，自动识别 DDR4 / LPDDR4 / LPDDR4X 颗粒及 2GB/4GB/8GB 容量）；
  - **`1560MHz`**：RK3568 标准最高内存工作主频。

我们顺手用 `rkbin` 自带的 `boot_merger` 合成一份第 12 章 USB 刷机备用的 `MiniLoader`（或查看仓库已有的配置）：
```bash
[Host-Ubuntu]$ cd ${RK_WS}/rkbin
[Host-Ubuntu]$ ./tools/boot_merger RKBOOT/RK3568MINIALL.ini
[Host-Ubuntu]$ cp rk356x_loader_v*.bin ${RK_WS}/out/MiniLoaderAll.bin
```
- **原理说明**：`RKBOOT/RK3568MINIALL.ini` 定义了将 DDR 初始化固件与 USB Bulk 协议接收端（`usbplug`）合二为一，生成的 `MiniLoaderAll.bin` 专供后续 USB OTG 线刷使用，先存入 `out/` 目录备用。

> [!NOTE]
> **检验 DDR 固件默认串口波特率**：瑞芯微出厂的 `rk3568_ddr_1560MHz_v*.bin` 默认已开启 **`UART2_M0`、`1500000` 波特率**输出，与 KickPi K1 Mini 的硬件设计 100% 吻合，因此无需使用 `ddrbin_tool` 修改内部参数，直接原样使用即可！

---

## 3.3 步骤二：编译第二块拼图 —— 主线 Trusted Firmware-A (`BL31`)

### 1. 为什么要自己从主线源码编译 TF-A？
虽然 `rkbin` 里也有一份瑞芯微多年前预编译好的闭源 `rk3568_bl31_v*.elf`，但我们坚持从 **ARM 官方上游主线 Trusted Firmware-A（TF-A）** 源码编译开源版 `bl31.elf`：
1. 代码完全透明可审计，完美遵循最新主线 Linux 内核的 SMCCC / PSCI 标准；
2. 彻底消除瑞芯微旧版闭源 BL31 与新版主线内核在 SIP 调用或睡眠唤醒寄存器上的潜在兼容隐患。

### 2. 拉取主线 TF-A 并交叉编译（逐参数拆解）

```bash
[Host-Ubuntu]$ cd ${RK_WS}
# 注：官方 git.trustedfirmware.org 主站近年受 AWS WAF 限制易返回 HTTP 202 导致克隆失败，推荐使用官方实时同步的 GitHub 镜像：
[Host-Ubuntu]$ git clone --depth=1 https://github.com/TrustedFirmware-A/trusted-firmware-a.git
[Host-Ubuntu]$ cd ${RK_WS}/trusted-firmware-a

# 注意：编译 TF-A 时需临时取消外部 ARCH 变量（TF-A 内部使用 PLAT 识别架构，主线 v2.11+ 已内置兼容新版 binutils 的 RWX 段检测）
[Host-Ubuntu]$ env -u ARCH make \
    CROSS_COMPILE=aarch64-linux-gnu- \
    PLAT=rk3568 \
    DEBUG=0 \
    bl31 -j${JOBS}
```

**每一个参数的底层含义拆解**：
- `env -u ARCH`：**关键细节！** 我们在 `env.sh` 中为 Linux 内核设置了 `ARCH=arm64`，但 TF-A 的 `Makefile` 内部期望 `ARCH=aarch64`（根据 `PLAT=rk3568` 自动推导）。如果外部传入了 `ARCH=arm64`，TF-A 会报错找不到 `include/arch/arm64` 目录！使用 `env -u ARCH` 在单条命令内临时屏蔽外部 `ARCH`，干净优雅！
- `PLAT=rk3568`：指定目标 SoC 平台源码位于 `plat/rockchip/rk3568/`（内含 RK3568 的 PMU 电源域唤醒逻辑、安全定时器与默认 `1500000` 波特率的 `UART2` 控制台驱动）。
- `DEBUG=0`：构建 `release` 发布版（减少冗余调试体积，仅输出关键的 `NOTICE: BL31: v2.x` 启动横幅）。
- **工具链 RWX 警告避坑提醒**：GNU Binutils 2.39+ 默认对同时具有读/写/执行（RWX）属性的裸机内存段发出警告，主线 TF-A v2.11+ 已在 `Makefile` 内自动追加兼容标志；**切勿在命令行写 `TF_LDFLAGS=...`**（GNU Make 命令行赋值会硬覆盖内部所有 `TF_LDFLAGS += ...` 链接参数导致链接崩溃！仅当构建旧版 TF-A 报错时才在 `make` 参数中用 `LDFLAGS="--no-warn-rwx-segments"` 追加）。
- `bl31`：指定编译目标仅为 ARMv8 64 位所需的 `BL31`（EL3 Runtime Firmware）阶段。

### 3. 验证编译产物与内存段布局
```bash
[Host-Ubuntu]$ ls -lh build/rk3568/release/bl31/bl31.elf
[Host-Ubuntu]$ aarch64-linux-gnu-readelf -l build/rk3568/release/bl31/bl31.elf
```
**预期输出解读**：
您不仅会看到生成的 `bl31.elf`（约 `500KB` 含符号信息，实际加载段不足 `150KB`），通过 `readelf -l` 还能亲眼看到它的 `LOAD` 段物理入口地址 `PhysAddr` 位于 **`0x00040000`**（正好落在我们在 `CONVENTIONS.md` 中强调的前 `2MB` DRAM 安全保留区内，`0x00000000 ~ 0x001fffff`），以及位于 `0xfdcc0000` 附近的 PMU SRAM 休眠唤醒驻留代码段！

---

## 3.4 步骤三：裁剪与编译第三块拼图 —— Denx 主线 U-Boot

### 1. 为什么要做这一步？主线 U-Boot 为何需要最小设备树配置？
U-Boot 早已不是二十年前靠无数 `#define` 宏硬编码硬件地址的古老引导器了。现代主线 Denx U-Boot 全面采用了与 Linux 内核一脉相承的**驱动模型（Driver Model, DM）+ 设备树（`u-boot.dtb`）**架构！

在主线 U-Boot 源码树中，官方提供了通用的瑞芯微评估板配置 `evb-rk3568_defconfig`（包含 UART2 串口、SDHCI 板载 eMMC、SDMMC0 TF 卡槽）。但为了在第 5 章支持**使用 K1 Mini 的千兆网口通过 TFTP 极速拉取内核**，我们不仅要让 U-Boot 跑起来，还要确保 U-Boot 阶段就能正确复位并识别 K1 Mini 板载的 `RTL8211F` 千兆网卡！

### 2. 拉取 Denx 主线 U-Boot 稳定版源码
```bash
[Host-Ubuntu]$ cd ${RK_WS}
[Host-Ubuntu]$ git clone --depth=1 --branch v2025.01 https://source.denx.de/u-boot/u-boot.git
[Host-Ubuntu]$ cd ${RK_WS}/u-boot
```
*(注：若欧洲 `source.denx.de` 拉取较慢，可直接替换为完全同步的官方 GitHub 镜像 `https://github.com/u-boot/u-boot.git`，同样指定 `--branch v2025.01` 或最新正式发布标签。)*

### 3. 为 KickPi K1 Mini 定制 U-Boot 设备树与网络驱动配置
现代主线 U-Boot（v2024.04+）已采用 `dts/upstream/` 目录直接同步上游 Linux 内核设备树。在 `evb-rk3568_defconfig` 基础上，我们检查并补充启用千兆网口驱动（DesignWare GMAC + Realtek PHY）及网络启动命令：

先生成基础 `.config`：
```bash
[Host-Ubuntu]$ cd ${RK_WS}/u-boot
[Host-Ubuntu]$ make ARCH=arm CROSS_COMPILE=aarch64-linux-gnu- evb-rk3568_defconfig
```
> **为什么这里写 `ARCH=arm` 而不是 `ARCH=arm64`？**
> 这是 U-Boot 与 Linux 内核在目录组织上的一个重要历史差异：在 Linux 内核源码中，32 位 ARM 在 `arch/arm/`，64 位 ARM 在独立的 `arch/arm64/`；而在 **U-Boot 源码树中，32 位和 64 位 ARM 共用同一个 `arch/arm/` 目录**（64 位具体架构由 `.config` 内的 `CONFIG_ARM64=y` 决定）！

接下来，为了在 U-Boot 阶段激活 KickPi K1 Mini 的 `GMAC0` 千兆网口（假设第 1 章您核实的网口为 `gmac0`，复位引脚为 `GPIO3_PC2`，若您的板卡修订版引脚不同请据实微调），我们创建一个 U-Boot 专属的附加设备树文件 `arch/arm/dts/rk3568-evb1-v10-u-boot.dtsi`（U-Boot 构建系统会自动将同名 `-u-boot.dtsi` 叠加进主设备树中，无需污染上游源码！）：

```bash
[Host-Ubuntu]$ cat << 'EOF' >> arch/arm/dts/rk3568-evb1-v10-u-boot.dtsi

/* KickPi K1 Mini: Enable GMAC0 + RTL8211F PHY for U-Boot TFTP Hot-Debugging */
&gmac0 {
	assigned-clocks = <&cru SCLK_GMAC0_RX_TX>, <&cru SCLK_GMAC0>;
	assigned-clock-parents = <&cru SCLK_GMAC0_RGMII_SPEED>;
	assigned-clock-rates = <0>, <125000000>;
	clock_in_out = "output";
	phy-mode = "rgmii";
	pinctrl-names = "default";
	pinctrl-0 = <&gmac0_miim &gmac0_tx_bus2 &gmac0_rx_bus2 &gmac0_rgmii_clk &gmac0_rgmii_bus>;
	tx_delay = <0x30>;
	rx_delay = <0x10>;
	status = "okay";
};

&rgmii_phy0 {
	reset-assert-us = <20000>;
	reset-deassert-us = <100000>;
	reset-gpios = <&gpio3 RK_PC2 GPIO_ACTIVE_LOW>;
};
EOF
```

同时，使用 U-Boot 自带的 `./scripts/config` 工具精准开启瑞芯微 GMAC 与 Realtek PHY 驱动开关，并用 `olddefconfig` 自动补齐依赖项：

```bash
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_DM_ETH_PHY
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_DWC_ETH_QOS
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_DWC_ETH_QOS_ROCKCHIP
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_PHY_REALTEK
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_CMD_TFTPPUT
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_CMD_PING
[Host-Ubuntu]$ ./scripts/config --enable CONFIG_CMD_DHCP
[Host-Ubuntu]$ make ARCH=arm CROSS_COMPILE=aarch64-linux-gnu- olddefconfig
```

**参数级精讲**：
- `CONFIG_DWC_ETH_QOS` + `CONFIG_DWC_ETH_QOS_ROCKCHIP`：RK3568 内置的是新一代 Synopsys DWC Ethernet QoS 控制器及瑞芯微时钟/RGMII 胶水层（老款 RK3399 使用的 `CONFIG_ETH_DESIGNWARE` / `CONFIG_GMAC_ROCKCHIP` 不支持 `rockchip,rk3568-gmac`）。
- `CONFIG_PHY_REALTEK`：驱动板载 `RTL8211F` 物理层收发器芯片，负责双绞线千兆自动协商。

### 4. 执行全自动联编与 FIT 镜像组装！
现在，我们将步骤一获取的 `ROCKCHIP_TPL`（DDR 固件）和步骤二编译出的 `BL31`（安全固件）作为环境变量喂给 U-Boot 的 `make`：

```bash
[Host-Ubuntu]$ DDR_BIN=$(ls ${RK_WS}/rkbin/bin/rk35/rk3568_ddr_1560MHz_v*.bin | sort -V | tail -n 1)
[Host-Ubuntu]$ BL31_ELF="${RK_WS}/trusted-firmware-a/build/rk3568/release/bl31/bl31.elf"

[Host-Ubuntu]$ echo "Using TPL : ${DDR_BIN}"
[Host-Ubuntu]$ echo "Using BL31: ${BL31_ELF}"

[Host-Ubuntu]$ make ARCH=arm \
    CROSS_COMPILE=aarch64-linux-gnu- \
    ROCKCHIP_TPL="${DDR_BIN}" \
    BL31="${BL31_ELF}" \
    -j${JOBS}
```

### 5. 预期输出验证与底层手工命令揭秘（彻底拆穿 `binman` 黑盒）

编译完成后，检查 `u-boot` 根目录下生成的三个黄金文件：
```bash
[Host-Ubuntu]$ ls -lh idbloader.img u-boot.itb u-boot-rockchip.bin
[Host-Ubuntu]$ cp idbloader.img u-boot.itb u-boot-rockchip.bin ${RK_WS}/out/
```

您会看到：
1. **`idbloader.img`**（约 `200KB ~ 350KB`）；
2. **`u-boot.itb`**（约 `1.0MB ~ 1.3MB`）；
3. **`u-boot-rockchip.bin`**（约 `9.2MB`）。

**底层刨根问底：`binman` 在刚才编译的最后 1 秒究竟替我们执行了什么？**
如果不依靠 `binman`，纯手工打包 `idbloader.img` 其实就是下面这两条 `mkimage` 命令（您可以通过 `mkimage -l idbloader.img` 亲自验证它的头部结构！）：
```bash
# [原理展示，无需重复执行] 手工将 DDR TPL 与 U-Boot SPL 加上 RK3568 专有头部签名 RKNS 并合并：
mkimage -n rk3568 -T rksd -d "${DDR_BIN}:spl/u-boot-spl.bin" idbloader-manual.img
```
- `-n rk3568`：告诉 `mkimage` 使用 RK3568 的新一代 BootROM 头部格式（魔数 `RKNS` + SHA256 完整性哈希，不同于老款 RK3399 的 `RK33` RC4 加密头）。
- `-T rksd`：镜像类型为 Rockchip SD/eMMC 通用引导格式。
- `-d "TPL:SPL"`：冒号分隔，前面是第一阶段加载进 SRAM 初始化内存的 TPL，后面是紧接着加载的 `u-boot-spl.bin`！

而用 `dumpimage -l u-boot.itb`（`u-boot-tools` 提供）查看 `u-boot.itb` 内部：
```bash
[Host-Ubuntu]$ dumpimage -l u-boot.itb
```
您会清晰地看到它是一个符合设备树语法的多合一 **FIT（Flattened Image Tree）容器**，里面整整齐齐装着：
- `Image 0 (uboot)`：加载地址 `0x00a00000`；
- `Image 1 (atf-1)`：`BL31` 主代码段，加载地址 `0x00040000`（入口点）；
- `Image 2 (atf-2)` / `(atf-3)`：`BL31` 的 PMU SRAM 段；
- `Image 3 (fdt-1)`：U-Boot 自身的硬件设备树 `rk3568-evb1-v10.dtb`！

至于为什么 `u-boot-rockchip.bin` 足足有 `9.2MB`？因为 `binman` 把 `idbloader.img` 放在文件开头（对应磁盘第 `64` 扇区），中间填满空白 `0x00` 一直垫到偏移 `8MB - 32KB`（对应磁盘第 `16384` 扇区），再接上 `u-boot.itb`！这样您既可以分开刷 `idbloader.img`（`seek=64`）+ `u-boot.itb`（`seek=16384`），也可以单文件一把刷入 `u-boot-rockchip.bin`（`seek=64`），两者在磁盘上落下的每一个比特完全等价！

---

## 3.5 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| 编译 U-Boot 末尾报错 `Image 'simple-bin' is missing external blobs and is non-functional: rockchip-tpl` | 忘记传 `ROCKCHIP_TPL=` 参数，或 `${DDR_BIN}` 变量路径为空，导致 `binman` 生成了残缺不可启动的空壳镜像！ | 检查 `echo ${DDR_BIN}` 确认文件存在，重新执行带 `ROCKCHIP_TPL` 与 `BL31` 的 `make` 命令 |
| 编译 U-Boot 报错 `fatal error: openssl/evp.h: No such file or directory` 或 `gnutls/gnutls.h` 缺失 | 漏装了宿主机侧加密头文件库 | 执行 `sudo apt install -y libssl-dev libgnutls28-dev` |
| 编译 TF-A 报错 `Makefile:xxx: include/arch/arm64/arch_helpers.S: No such file` | 终端环境中残留着 `ARCH=arm64` 干扰了 TF-A 构建系统 | 在 `make` 前加上 `env -u ARCH` 临时清除 `ARCH` 变量 |

恭喜您！现在 `${RK_WS}/out/` 目录下已经静静躺着由您亲手用上游源码锻造出的完整 Bootloader 固件。下一章，我们将把它们写入一张普通 MicroSD（TF）卡，在不伤及板载原厂 eMMC 分毫的前提下，首次点亮并接管 KickPi K1 Mini！
