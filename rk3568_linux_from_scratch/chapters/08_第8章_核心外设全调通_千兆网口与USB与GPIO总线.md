# 第 8 章：核心外设全调通（千兆网口、USB 2.0/3.0、GPIO 与工业总线）

在第 6、7 章中，我们用最小设备树点亮了 CPU、电源、串口与 eMMC/TF 存储，跑起了手搓的 BusyBox 系统。现在，我们要让这块 KickPi K1 Mini 从“能开机的裸板”进化为**接口全通的工业级网关与控制主机**！

本章我们将逐一剖析并在 `rk3568-kickpi-k1-mini.dts` 中激活**千兆以太网（GMAC + RTL8211F）、USB 2.0 OTG + USB 3.0 Host（含高速组合 PHY 原理）、板载 GPIO 心跳状态灯、现代 `libgpiod` 字符设备编号换算、芯片硬件温控（TSADC）以及 I2C/SPI/PWM 总线**（所有代码已完整收录于 [`companion_src/dts/rk3568-kickpi-k1-mini.dts`](../companion_src/dts/rk3568-kickpi-k1-mini.dts)）。

---

## 8.1 攻克第一关：千兆以太网（GMAC + RTL8211F）与 RGMII 相位校准

### 1. 底层硬件原理：MAC、MDIO 与 RGMII 到底是什么关系？
初学者看网卡设备树往往一头雾水：为什么既有 `&gmac0`，又有 `&mdio0`，还有一堆延时参数？其实千兆有线网络由两颗芯片协同完成：
- **MAC 层（位于 RK3568 芯片内部，即 `&gmac0`）**：负责以太网数据帧打包与 DMA 内存搬运；
- **PHY 层（板载独立芯片 `Realtek RTL8211F`，挂在 `&mdio0` 上）**：负责把数字信号调制到网线 8 芯双绞线上。

两者之间通过两组物理连线对话：
1. **低速管理总线 `MDIO`（2 根线：`MDC` 时钟 + `MDIO` 数据）**：就像 I2C 一样，RK3568 通过它读写 `RTL8211F` 内部寄存器（查询网线插没插、协商到了 `100M` 还是 `1000M`）。
2. **高速数据总线 `RGMII`（12 根线：`125MHz` 双沿采样时钟 + 4 发 + 4 收 + 控制线）**：在千兆模式下，`125MHz` 时钟的上升沿和下降沿同时传数据（DDR 双倍速率），每个比特窗口仅有 **`4 纳秒（ns）`**！如果时钟边沿正好撞在数据跳变沿上，就会出现**“能握手显示 1000Mbps，但 `ping` 疯狂丢包或一跑大流量就断流”**的经典疑难杂症！

### 2. 设备树节点精讲（对照第 1 章真值表填入）

```dts
&gmac0 {
	/* 1. 时钟源绑定：由 RK3568 内部 CRU 输出 125MHz 参考时钟给 PHY */
	assigned-clocks = <&cru SCLK_GMAC0_RX_TX>, <&cru SCLK_GMAC0>;
	assigned-clock-parents = <&cru SCLK_GMAC0_RGMII_SPEED>, <&cru CLK_MAC0_2TOP>;
	assigned-clock-rates = <0>, <125000000>;
	clock_in_out = "output";

	/* 2. 物理层接口模式与引脚复用组 */
	phy-handle = <&rgmii_phy0>;
	phy-mode = "rgmii";
	pinctrl-names = "default";
	pinctrl-0 = <&gmac0_miim &gmac0_tx_bus2 &gmac0_rx_bus2 &gmac0_rgmii_clk &gmac0_rgmii_bus>;

	/* 3. RTL8211F 硬件复位引脚与三段严格时序 (单位：微秒 us) */
	snps,reset-gpio = <&gpio3 RK_PC2 GPIO_ACTIVE_LOW>;
	snps,reset-active-low;
	snps,reset-delays-us = <0 20000 100000>;

	/* 4. RGMII 发送与接收时钟相位内部延迟线校准值 */
	tx_delay = <0x30>;
	rx_delay = <0x10>;
	status = "okay";
};

&mdio0 {
	rgmii_phy0: ethernet-phy@0 {
		compatible = "ethernet-phy-ieee802.3-c22";
		reg = <0x0>; /* RTL8211F 硬件地址配置脚决定的 PHY 地址 (通常为 0x0 或 0x1) */
	};
};
```

**参数级深度拆解**：
- **`snps,reset-delays-us = <0 20000 100000>`**：翻开 `RTL8211F` 官方数据手册第 7.4 节 Power-On Sequence，明确要求复位脚 `PHYRSTB` 必须保持低电平至少 `10ms`（此处给 `20,000us = 20ms` 留足余量），释放拉高后内部晶振与稳压电路需要至少 `50ms ~ 72ms` 才能响应 `MDIO` 读写（此处给 `100,000us = 100ms`）！如果把最后一段改小成 `1000`，内核读 PHY ID 会读回全 `0xffff` 导致网卡探测失败！
- **`phy-mode = "rgmii"` + `tx_delay` / `rx_delay`**：
  - 当 `phy-mode` 写为 `"rgmii"` 时，表示由 **RK3568 SoC 内部的延迟线**根据 `tx_delay = <0x30>` 和 `rx_delay = <0x10>` 来把时钟信号推迟约 `2ns` 对准数据眼图中心（请填入第 1 章从原厂 DTB 中抄出的精确校准值）；
  - 若某块板子未做 SoC 端延迟，也可改为 `phy-mode = "rgmii-id"`（Internal Delay），让 `RTL8211F` 芯片自己开启内部 `2ns` 硬件延迟（此时需去掉 `tx_delay`/`rx_delay`）。
- **再次提醒 IO 电压域**：`GMAC0` 引脚属于 **`vccio6`** 电源域！请确保 `&pmu_io_domains` 中的 `vccio6-supply`（`1.8V` 或 `3.3V`）与第 1 章核对的原厂配置完全一致！

### 3. 重编 DTB 并无缝切换至第 5 章 NFS 根文件系统模式！
现在内核已经拥有了千兆网卡能力！在宿主机重编 `.dtb` 拷入 `tftpboot/`：
```bash
[Host-Ubuntu]$ cd ${RK_WS}/linux
[Host-Ubuntu]$ make rockchip/rk3568-kickpi-k1-mini.dtb
[Host-Ubuntu]$ cp arch/arm64/boot/dts/rockchip/rk3568-kickpi-k1-mini.dtb ${RK_WS}/tftpboot/
```
重启开发板，这次不再需要敲手动命令，**第 5 章放在 TF 卡里的 `boot.scr` 会自动接管**——U-Boot 拉完内核后，Linux 内核自己点亮 `eth0`，直接通过千兆网线挂载笔记本上的 `~/rk3568-ws/rootfs-busybox` 作为根目录 `/`！

在开发板上查看网卡状态：
```bash
[Board-RK3568]# dmesg | grep -i dwmac
[Board-RK3568]# ip addr show eth0
```
看到 `rk_gmac-dwmac fe2a0000.ethernet eth0: Link is Up - 1Gbps/Full`，说明内核态千兆网卡与 NFS 根文件系统已全线贯通！

---

## 8.2 攻克第二关：USB 2.0 OTG + USB 3.0 Host 与高速组合 PHY (`combphy`)

### 1. 为什么要配那么多节点？看懂 RK3568 的 USB 矩阵架构
许多开发者在 RK3568 上配 USB 时发现“插 USB 2.0 鼠标能认，插 USB 3.0 U 盘没反应，或者干脆一插 U 盘灯都不亮”。这是因为一个物理 USB 3.0 接口背后实际上由 **三层硬件模块** 并联驱动：

```mermaid
flowchart LR
    VBUS["1. 外部 5V 电源开关管\n(vcc5v0_usb_host / otg)\n受控于 GPIO 引脚"] -->|"提供 5V 供电"| PORT["物理 USB 3.0 接口\n(9 根金属触点)"]
    U2["2. USB 2.0 差分对 (D+/D-)\nehci/ohci 或 dwc3 控制器\n<-> usb2phy0/1"] <-->|"480Mbps 高速/全速兼容"| PORT
    U3["3. USB 3.0 超高速差分对 (SSTX/SSRX)\nusb_host0/1_xhci (DWC3)\n<-> Naneng combphy0/1"] <-->|"5Gbps SuperSpeed"| PORT
```

1. **缺了第 1 块（`vcc5v0_usb_host` GPIO 供电开关）**：USB 口没有 5V 输出，插上 U 盘或无线鼠标接收器根本不通电！
2. **缺了第 2 块（`&usb2phy0/1`）**：USB 2.0 设备无法枚举。
3. **缺了第 3 块（`&combphy0/1` 高速串行组合 PHY）**：RK3568 有三路可复用的 Naneng Combo PHY（`combphy0` 可选 USB3/SATA0，`combphy1` 可选 USB3/SATA1，`combphy2` 可选 PCIe2.0/SATA2）。如果不把 `&combphy0` 和 `&combphy1` 设为 `status = "okay"`，USB 3.0 的超高速通道处于断路状态，插上 USB 3.0 U 盘只会降级跑在 `480M` USB 2.0 模式下！

### 2. 设备树配置要点与上板实测验证
检查 `rk3568-kickpi-k1-mini.dts` 中 `vcc5v0_usb_host`（如 `GPIO0_PA6`）与 `vcc5v0_usb_otg`（如 `GPIO0_PA5`）是否与第 1 章导出的 `debugfs_gpio.txt` 一致，确保 `&combphy0`、`&combphy1`、`&usb2phy0/1` 及 `&usb_host0/1_xhci` 均为 `"okay"`。

重编 `.dtb` 重启开发板，将一个 **USB 3.0 U 盘** 插入 KickPi K1 Mini 的蓝色 USB 3.0 Host 接口，观察串口弹出日志：
```text
[   18.421056] usb 4-1: new SuperSpeed USB device number 2 using xhci-hcd
[   18.458912] usb-storage 4-1:1.0: USB Mass Storage device detected
[   18.610422] sd 0:0:0:0: [sda] 60063744 512-byte logical blocks: (30.8 GB/28.6 GiB)
```
**关键验证标志**：看到 **`new SuperSpeed USB device`**（以及执行 `cat /sys/bus/usb/devices/4-1/speed` 输出 **`5000`**，单位 Mbps，而不是 `480`），证明 `5Gbps` USB 3.0 超高速链路与 VBUS 5V 供电已 100% 满血激活！

---

## 8.3 攻克第三关：板载心跳灯、现代 `libgpiod` 引脚操控与温控/总线

### 1. 板载状态心跳灯（`gpio-leds`）动态切换玩法
在我们的设备树中，板载指示灯绑定了 `linux,default-trigger = "heartbeat";`。系统一启动进入内核，板子上的绿灯就会像心脏跳动一样呈“咚-咚——咚-咚——”双闪节律跳动（且 CPU 负载越高跳得越快，一旦死机灯就停跳，是最直观的硬件存活监控器！）。

在开发板终端，您还可以通过 `/sys/class/leds/` 动态改变它的触发源（比如改成磁盘读写闪烁或手动开关）：
```bash
# 查看当前支持的所有硬件触发器（方括号 [] 括起的是当前生效项）
[Board-RK3568]# cat /sys/class/leds/kickpi:green:work/trigger

# 改为当读写板载 eMMC (mmc0) 时闪烁（做硬盘指示灯）！
[Board-RK3568]# echo mmc0 > /sys/class/leds/kickpi:green:work/trigger

# 改为纯手动控制开关：灭灯 (0) 与 亮灯 (1)
[Board-RK3568]# echo none > /sys/class/leds/kickpi:green:work/trigger
[Board-RK3568]# echo 1 > /sys/class/leds/kickpi:green:work/brightness
```

### 2. 告别废弃的 `/sys/class/gpio`：掌握主线标准 `gpiochip` 字符设备计算法
在主线 Linux 6.x 内核中，古老的 `/sys/class/gpio/export` 整数编号接口已被官方正式标记为 **Deprecated（废弃移除）**！因为全局整数引脚号在动态加载扩展芯片时会发生漂移，且进程崩溃后不会自动释放引脚。
现代主线内核全面采用基于 `/dev/gpiochip0 ~ /dev/gpiochip4` 的字符设备接口（配合用户态 `gpiod` 工具集，将在下一章 Ubuntu 中直接 `apt install gpiod` 使用）。

**RK3568 40-Pin 扩展排针精确换算公式（永久受用）**：
RK3568 共有 5 个独立的 GPIO 控制器，严格对应 `/dev/gpiochip0` 到 `/dev/gpiochip4`（每个控制器固定管理 `32` 根引脚，组内偏移号为 `0 ~ 31`）：
$$\text{控制器内偏移 Line} = (\text{Group 字母序} \times 8) + \text{Pin 序号}$$
*(其中字母序：`A = 0`，`B = 1`，`C = 2`，`D = 3`)*

**实战举例**：假设您原理图上看到 40-Pin 排针引出了 **`GPIO3_B5`**，想用 `gpioset` 拉高它点亮一个外接继电器，该填几号芯片、几号偏移？
- `GPIO3` $\longrightarrow$ 控制器为 **`gpiochip3`**；
- `B5` $\longrightarrow$ `B` 对应 `1`，所以偏移 `Line = 1 × 8 + 5 = 13`！
- 执行命令即为：`gpioset -c gpiochip3 13=1`！一秒心算，分毫不差！

### 3. 验证芯片硬件温度传感器（`TSADC`）与 CPU 动态调频（`CPUFreq`）
在开发板终端读取 RK3568 硅片内部实时摄氏温度与四核实时运行频率：
```bash
# 读取 CPU 核心实时温度（输出单位为毫摄氏度，如 42500 代表 42.5°C）
[Board-RK3568]# cat /sys/class/thermal/thermal_zone0/temp

# 读取 CPU0 支持的全部主频档位（408MHz ~ 1992MHz）与当前频率
[Board-RK3568]# cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_available_frequencies
[Board-RK3568]# cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq
```
当芯片温度超过安全阈值（`115°C`）时，我们在设备树 `&tsadc` 中配置的 `rockchip,hw-tshut-mode` 甚至能在软件死锁的情况下由纯硬件电路直接复位芯片保护硅片不烧毁！

### 4. 按需启用 40-Pin 上的扩展 `I2C` / `SPI` / `PWM`
若您在 40-Pin 排针上外接了 OLED 屏幕（如接在 `I2C3_M0`）或舵机（如接在 `PWM14_M0`），只需在 `rk3568-kickpi-k1-mini.dts` 末尾追加短短 5 行即可唤醒对应总线（默认生成 `/dev/i2c-3` 或 `/sys/class/pwm/pwmchipX`）：
```dts
&i2c3 {
	pinctrl-names = "default";
	pinctrl-0 = <&i2c3m0_xfer>;
	status = "okay";
};
```

---

## 8.4 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| `dmesg` 报 `dwmac4: Master AXI performs any burst length` 后报 `No PHY found` | 1. `snps,reset-gpio` 引脚号或有效电平写反，导致 `RTL8211F` 一直处于死复位状态；<br>2. `&mdio0` 下的 `reg = <0x0>` 与硬件实际 PHY 地址（可能为 `0x1`）不符 | 核对第 1 章 `vendor_running.dts` 中 `mdio` 子节点的 `reg` 值与 `reset-gpio` |
| 插上 USB 鼠标/U 盘串口毫无反应，U 盘灯也不亮 | `vcc5v0_usb_host` 的 `gpio` 使能脚与板卡原理图不匹配，或漏写了 `enable-active-high;`！**特别注意**：在 `regulator-fixed` 绑定规范中，高电平使能除了 GPIO 标志外，**必须显式写上 `enable-active-high;` 属性**，否则内核默认按低电平使能拉低该引脚！ | 检查设备树中 `vcc5v0_usb_host` 和 `vcc5v0_usb_otg` 均包含 `enable-active-high;` 属性 |

核心硬件外设大军已全部臣服于您的主线内核麾下！但 `5MB` 的 BusyBox 毕竟没有 `apt` 包管理器、没有 `systemd` 服务管理、也没有 Mesa OpenGL 图形库。下一章，我们将迈入第二阶段 Rootfs——**亲手从零构建一套血统纯正、功能完备的现代 Ubuntu ARM64 LTS 操作系统**！
