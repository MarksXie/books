# 第 10 章：多媒体进阶 —— VOP2 HDMI 高清显示、Panfrost 开源 GPU 与音频

如果说串口和网口代表了嵌入式系统的“理性骨骼”，那么高清显示、3D 硬件加速图形与音频则赋予了它“感官灵魂”。
许多使用瑞芯微旧版官方 BSP 内核的开发者最痛苦的回忆，莫过于与闭源二进制图形库 `libmali.so` 搏斗——不仅跟系统标准 `Mesa` 库疯狂打架，升个软件版本就直接黑屏崩溃。

而在我们亲手打造的**纯上游主线 Linux 6.12 LTS + Ubuntu ARM64** 体系下，您将体验到前所未有的清爽与优雅：**RK3568 的 `VOP2` 显示处理器、`DW-HDMI` 发射器、Mali-G52 `Panfrost` 3D GPU 驱动以及 `RK809` 声卡驱动，100% 全部原生合入主线内核与开源 Mesa 图形栈！不需要一行闭源二进制 `.so` 脏补丁，即可跑满 1080p@60Hz 硬件 OpenGL ES 3.1 加速与 Wayland 现代图形界面！**

---

## 10.1 攻克第一关：主线 `VOP2` + `DW-HDMI` 高清显示流水线

### 1. 底层硬件架构图解：一帧画面是如何从内存走到 HDMI 屏幕的？
在 RK3568 芯片内部，GPU 并不直接连显示器！画面输出由两大独立硬件 IP 串联完成：

```mermaid
flowchart LR
    MEM["DRAM 显存帧缓冲\n(Framebuffer / DRM GEM)"] -->|"经 vop_mmu 地址翻译\n喂入图层窗口"| VOP["VOP2 显示处理器 (vop@fe040000)\n含 VP0 (最高4K) / VP1 (2K) / VP2\n负责图层叠加、缩放与色彩空间转换"]
    VOP -->|"内部视频端口路由\nvp0_out_hdmi -> hdmi_in_vp0"| HDMI["DW-HDMI 控制器 (hdmi@fe0a0000)\n调制 TMDS 差分信号 +\n通过 DDC I2C 读取显示器 EDID"]
    HDMI -->|"hdmi_out_con -> hdmi_con_in"| CON["板载物理 HDMI Type-A 座\n输出画面与数字音频"]
```

**为什么主线设备树不用瑞芯微 BSP 的 `route_hdmi`，而要用 `ports` / `endpoint`（OF-Graph）？**
上游 Linux 内核制定了统一的媒体与显示拓扑描述标准（Open Firmware Graph Binding）：把每个硬件模块看作电路板上的积木，用成对的 `remote-endpoint = <&对方端点>;` 双向指针把数据流向画出来！
- RK3568 的 `VOP2` 有三个输出口：`vp0`（支持高达 `4096×2304@60Hz`）、`vp1`（支持 `2048×1536`）、`vp2`（支持 `1920×1080`）。因此我们把 **`vp0`** 连接到 **HDMI**，以获得完整的 1080p/2K/4K 输出能力！

### 2. 设备树显示管道逐行精讲（对应 [`rk3568-kickpi-k1-mini.dts`](../companion_src/dts/rk3568-kickpi-k1-mini.dts)）

检查设备树中与显示相关的四个环环相扣的节点：

```dts
#include <dt-bindings/soc/rockchip,vop2.h>

/ {
	/* 第 4 环：终端物理 HDMI 母座 */
	hdmi-con {
		compatible = "hdmi-connector";
		type = "a";
		port {
			hdmi_con_in: endpoint {
				remote-endpoint = <&hdmi_out_con>;
			};
		};
	};
};

/* 第 1 环：启用 VOP2 处理器与它的 IOMMU 内存映射单元 */
&vop {
	/* 将高精度视频专用锁相环 PLL_HPLL 与 PLL_VPLL 分配给像素时钟 DCLK，才能分频出精准的 148.5MHz (1080p60) */
	assigned-clocks = <&cru DCLK_VOP0>, <&cru DCLK_VOP1>;
	assigned-clock-parents = <&pmucru PLL_HPLL>, <&cru PLL_VPLL>;
	status = "okay";
};

&vop_mmu {
	status = "okay"; /* 绝对不能漏！不开启 IOMMU，VOP2 无法读取离散物理内存页，直接报 DRM bind 失败 */
};

/* 第 2 环：从 VOP2 的 VP0 端口拉出一根虚拟排线连向 HDMI 输入端 */
&vp0 {
	vp0_out_hdmi: endpoint@ROCKCHIP_VOP2_EP_HDMI0 {
		reg = <ROCKCHIP_VOP2_EP_HDMI0>;
		remote-endpoint = <&hdmi_in_vp0>;
	};
};

/* 第 3 环：启用 DW-HDMI 发射器，提供 0.9V 与 1.8V 模拟 PHY 供电，并首尾两端对接 */
&hdmi {
	avdd-0v9-supply = <&vdda0v9_image>; /* 来自 RK809 LDO1 (0.9V) */
	avdd-1v8-supply = <&vcca1v8_image>; /* 来自 RK809 LDO9 (1.8V) */
	status = "okay";
};

&hdmi_in {
	hdmi_in_vp0: endpoint {
		remote-endpoint = <&vp0_out_hdmi>;
	};
};

&hdmi_out {
	hdmi_out_con: endpoint {
		remote-endpoint = <&hdmi_con_in>;
	};
};
```

> **模拟供电必查细节**：仔细看 `&hdmi` 里的 `avdd-0v9-supply` 和 `avdd-1v8-supply`！DW-HDMI 内部的高速差分串行器（SerDes PHY）依靠 RK809 的 `LDO_REG1`（`0.9V`）和 `LDO_REG9`（`1.8V`）供电。如果漏写了这两个属性，内核虽不报错，但 HDMI 接口完全没有电信号输出，显示器会一直提示“无信号（No Signal）”！

### 3. 上板验证原生 KMS 显示输出（`modetest` 彩条测试）

将 HDMI 显示器连上 KickPi K1 Mini，启动第 9 章构建的 Ubuntu 系统。一开机您就会看到显示器瞬间点亮，左上角出现四只小企鹅或清晰的 Linux 终端登录文字（`tty1`）！

在开发板终端安装并运行 Linux DRM 官方底层检测工具 `modetest`：
```bash
[Board-RK3568]# sudo apt install -y libdrm-tests
[Board-RK3568]# modetest -M rockchip -c
```
**预期输出解读**：
- `-M rockchip` 指定打开瑞芯微主线 DRM 驱动 `/dev/dri/card0`；
- `-c`（Connectors）会打印出通过 HDMI DDC I2C 总线从您的显示器内部读取到的全部支持分辨率列表（EDID），如 `1920x1080 60.00Hz`、`3840x2160 60.00Hz` 且状态为 `connected`！
- 您还可以敲 `sudo modetest -M rockchip -s <Connector_ID>:1920x1080` 直接在屏幕上打出全屏标准 SMPTE 硬件彩条（按回车恢复终端）！

---

## 10.2 攻克第二关：点亮 Mali-G52 2EE 开源 3D GPU 驱动 `Panfrost`

### 1. 底层芯片架构冷知识：为什么 RK3568 的 GPU 连闭源固件都不需要？
ARM Mali GPU 家族分为多代微架构：
- 较新的 RK3588（搭载 Mali-G610，属于第 3 代 **Valhall / CSF 架构**）内部塞了一颗微控制器，必须加载 ARM 闭源固件 `mali_csffw.bin` 才能由主线 `Panthor` 驱动工作；
- 而我们的 **RK3568B2 搭载的是 Mali-G52 2EE，属于经典的 Bifrost 架构（Job Manager 硬件调度）**！主线内核中的 **`Panfrost`** 驱动通过纯寄存器直接调度它的几何与片段着色器核心，**甚至连任何外部闭源固件都不需要**！只要设备树启用 `&gpu` 且内核编入 `panfrost.ko`，装上 Ubuntu 原生 `Mesa` 库即刻满血起飞！

### 2. 检查设备树 `&gpu` 节点与内核日志验证
在我们的 `rk3568-kickpi-k1-mini.dts` 中，GPU 节点简洁至极：
```dts
&gpu {
	mali-supply = <&vdd_gpu>; /* 绑定 RK809 DCDC_REG2，支持 Panfrost devfreq 自动变频调压! */
	status = "okay";
};
```
在开发板上检查内核是否已自动加载 `panfrost` 模块并创建渲染设备节点 `/dev/dri/renderD128`：
```bash
[Board-RK3568]# dmesg | grep -i panfrost
[Board-RK3568]# ls -l /dev/dri/
```
**预期输出**：
```text
[    4.812304] panfrost fde60000.gpu: clock rate = 200000000
[    4.815620] panfrost fde60000.gpu: mali-g52 id 0x7402 major 0x1 minor 0x0 status 0x0
[    4.816110] panfrost fde60000.gpu: features: 00000000,00000df7, issues: 00000000,00000400
[    4.821045] [drm] Initialized panfrost 1.2.0 for fde60000.gpu on minor 1
```
同时 `/dev/dri/` 下同时出现了两个节点：
- **`card0`**（对应 `VOP2` 显示控制器，负责把图送到屏幕）；
- **`renderD128`**（对应 `Mali-G52 GPU`，负责硬件 3D 渲染加速）！

### 3. 安装开源 `Mesa` 图形栈，实测 `kmscube` 满帧 60FPS 与 Weston 桌面！

在开发板 Ubuntu 中一键安装标准开源 Mesa OpenGL ES / GBM 驱动、性能测试基准与轻量级 Wayland 桌面合成器 `weston`：

```bash
[Board-RK3568]# sudo apt install -y \
    libegl-mesa0 libgles2 libgbm1 mesa-utils mesa-utils-bin \
    kmscube glmark2-es2-drm weston
```

#### 测试 1：无桌面直接裸跑硬件 3D 旋转立方体（`kmscube`）
无需启动臃肿的 Xorg 或 GNOME 桌面，直接通过现代 Linux `DRM + GBM + EGL + OpenGL ES` 零拷贝渲染管道在 HDMI 显示器上全屏运行 3D 立方体：
```bash
[Board-RK3568]# kmscube
```
**观察显示器与串口输出**：
- HDMI 显示器上会出现丝滑无比的全屏彩色平滑着色 3D 旋转立方体！
- 串口打印的关键身份认证信息：
  - `GL_VENDOR:   Mesa`
  - **`GL_RENDERER: Mali-G52 (Panfrost)`**（注意！如果这里显示 `llvmpipe`，说明没走 GPU 硬加速而在用 CPU 软渲染；显示 **`Mali-G52 (Panfrost)`** 证明 100% 跑在硬件 GPU 着色器核心上！）
  - `GL_VERSION:  OpenGL ES 3.1 Mesa 24.x`
  - 帧率稳定锁死显示器垂直同步满帧 **`60.00 fps`**，而此时打开另一个 SSH 窗口敲 `htop` 看 CPU 占用率——**不到 `3%`！**（按 `Ctrl+C` 停止）。

#### 测试 2：一键启动丝滑的现代 Wayland 图形界面（`Weston`）
如果您插上了 USB 鼠标和键盘，想体验图形窗口系统，只需一行命令启动 Wayland 官方参考合成器 `weston`：
```bash
[Board-RK3568]# export XDG_RUNTIME_DIR=/tmp/xdg
[Board-RK3568]# mkdir -p "${XDG_RUNTIME_DIR}" && chmod 700 "${XDG_RUNTIME_DIR}"
[Board-RK3568]# weston --tty=1
```
不到 1 秒钟，HDMI 显示器秒进带顶栏时钟和图形终端图标的硬件加速桌面，拖动窗口如黄油般顺滑，整套系统内存占用仅 **`140MB`**！

---

## 10.3 攻克第三关：RK809 内置 Codec（I2S1 + ALSA）音频输出与静音开关破局

### 1. 硬件原理与设备树声卡拓扑
我们不需要额外买独立声卡芯片——第 6 章配置在 I2C0 上的电源管理芯片 **RK809-5 内部本身就集成了一颗高保真立体声 DAC/ADC 音频编解码器（在主线内核中与 `rk817_codec` 共用驱动 `snd_soc_rk817`）**！
- **控制通道**：通过 `I2C0` 设置音量和模拟开关通路；
- **数字音频流通道**：连接 RK3568 的 **`&i2s1_8ch`**（传输 `MCLK` 主时钟、`BCLK` 位时钟、`LRCK` 左右声道时钟与 `SDO0` 串行音频采样数据）。

在我们的设备树中，根节点下的 `rk809-sound`（`simple-audio-card`）已经将 CPU 侧 `&i2s1_8ch` 与 Codec 侧 `&rk809` 绑定在了一起，且 `&hdmi_sound` 提供了第二张通过 HDMI 线直传显示器音箱的数字声卡！

### 2. 验证声卡识别并解开“有驱动却没声音”的经典 ALSA 通路锁！

查看内核识别到的两张声卡：
```bash
[Board-RK3568]# aplay -l
```
您会看到：
- `card 0: Analog RK809`（对应板载 3.5mm 耳机孔 / 喇叭排针接口）；
- `card 1: rockchiphdmi0`（对应 HDMI 显示器内置音箱音频通道）。

> [!IMPORTANT]
> **90% 开发者必踩的 RK809 无声陷阱**：
> 主线 `rk817_codec` 驱动出于防上电爆音（Pop Noise）安全考虑，开机默认将内部模拟音频多路复用器 **`Playback Path`（播放通路开关）设为了 `OFF`（断开）**！如果您直接敲 `aplay` 播音乐，进度条正常走，但耳机孔里绝对静悄悄一点声音都没有！

执行下面这条 `amixer` 命令，将模拟播放通路切到 **`HP`（耳机 Headphone）** 或 **`SPK_HP`（扬声器+耳机同时输出）**，即可瞬间出声！

```bash
# 1. 查看 card 0 (RK809) 支持的通路选项 (OFF, RCV, SPK, HP, HP_NO_MIC, BT, SPK_HP)
[Board-RK3568]# amixer -c 0 sget 'Playback Path'

# 2. 打开耳机与喇叭输出通路！
[Board-RK3568]# amixer -c 0 sset 'Playback Path' 'SPK_HP'

# 3. 播放双声道正弦波/粉红噪声测试音 (-D plughw:0,0 自动完成采样率重采样适配)
[Board-RK3568]# speaker-test -D plughw:0,0 -c 2 -t wav -l 2
```
*(若您的 HDMI 显示器自带音箱，直接执行 `speaker-test -D plughw:1,0 -c 2 -t wav -l 2`，声音便会直接从显示器里清脆地传出：`Front Left ... Front Right`！)*

为了让每次重启都自动记住打开后的声卡通路状态，执行保存命令：
```bash
[Board-RK3568]# sudo alsactl store
```

---

## 10.4 常见踩坑与排错指南

| 故障现象 | 根本原因剖析 | 精准解决步骤 |
| :--- | :--- | :--- |
| `dmesg` 看到 `rockchip-drm display-subsystem: failed to bind fe0a0000.hdmi` 或屏幕无信号 | 1. 漏开了 `CONFIG_ROCKCHIP_VOP2=y` 或 `&vop_mmu` 未设为 `"okay"`；<br>2. HDMI 的 `I2C` DDC 引脚（`hdmitx_scl` / `hdmitx_sda`）被其他复用冲突占用无法读显示器 EDID | 检查 `dmesg \| grep -iE "drm\|vop\|hdmi"`，确认第 6 章配置片段中的所有 `DRM` 选项已编入并执行了 `modules_install` |
| 普通用户运行 `kmscube` 报错 `failed to open /dev/dri/renderD128: Permission denied` | 当前登录用户未加入 `render` 与 `video` 系统设备组 | 执行 `sudo usermod -aG video,render $USER` 并重新登录会话 |

高清显示、3D 硬件加速图形与双路音频已全部拿下！下一章，我们将攻克主线 Linux 移植领域公认最具挑战性的“最后一公里”——**唤醒板载 SDIO Wi-Fi 与 UART 蓝牙二合一无线模组，并掌握 Out-of-Tree 外部内核模块（`.ko`）交叉编译移植硬核绝技**！
