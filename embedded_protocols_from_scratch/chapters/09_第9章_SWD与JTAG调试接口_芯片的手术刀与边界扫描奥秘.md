# 第 9 章：SWD 与 JTAG 调试接口——芯片的手术刀与边界扫描奥秘

> **本章核心目标**：揭开“为什么插上几十块钱的 ST-Link 或 DAPLink，就能瞬间冻结正在狂奔的 CPU、在任意一行 C 代码打断点、偷看内存和寄存器，甚至把代码直接灌进芯片内部 Flash”的底层秘密；对比 **JTAG 菊花链（TAP 16 状态机 + 边界扫描）** 与 **ARM SWD 两线精简协议**，并掌握新手最实用的“SWD 锁死救砖术”。

---

## 9.1 生活直觉类比：给高速飞行的赛车装上“时间静止后门”

你有没有想过一个很酷的问题？
当你用 UART 给单片机发命令时，芯片必须**自己先跑着一段“串口接收程序”**才能听懂你说什么；如果某一天你的程序写崩了、卡死在 `while(1)` 或 HardFault 硬件异常里，串口就彻底变哑巴了。

那为什么这个时候，你按下 IDE 里的“Debug 暂停”或“重新下载程序”，**调试器依然能一巴掌把发疯的芯片拍停，甚至把它的内存掏出来检查一遍？**

答案是：几乎每一颗现代嵌入式芯片（MCU / SoC / FPGA / DSP）在硅片出厂时，都悄悄内置了一扇**不经过 CPU 软件、直接通往内部系统总线的“独立硬件后门”**！
- **JTAG** 像是电影院里的**老式精密总控室**：有独立的门禁（`TMS`）、节拍（`TCK`）、进线（`TDI`）和出线（`TDO`），还能把整排影厅（多颗芯片）串成一条长长的检修通道，甚至能挨个敲门测试每颗芯片脚有没有虚焊（边界扫描）；
- **SWD（Serial Wire Debug）** 则是 ARM 专门给引脚寸土寸金的单片机量身定制的**极简钥匙孔**：把 4~5 根线狠狠砍成只要 **2 根线（`SWCLK` + `SWDIO`）**，功能丝毫不弱，速度更快、抗干扰更好！

---

## 9.2 JTAG 深度透视：菊花链、TAP 16 状态机与边界扫描

**JTAG（Joint Test Action Group，联合测试行动组，IEEE 1149.1 标准）** 诞生于 1980 年代末，最早其实根本不是用来调试软件的，而是为了解决一个硬件痛点：**芯片封装越来越密（比如几百个藏在肚子底下的 BGA 锡球），万用表探针根本戳不到引脚，产线怎么测试 PCB 有没有虚焊或连锡短路？**

### 1. 五根核心信号线
| 信号名 | 方向 | 核心职责 |
| :--- | :--- | :--- |
| **`TCK`** | 调试器 → 芯片 | 同步测试时钟 |
| **`TMS`** | 调试器 → 芯片 | 测试模式选择（控制内部 **TAP 16 状态机** 往哪跳！） |
| **`TDI`** | 调试器 → 芯片 | 串行测试数据输入（指令与数据由此灌入） |
| **`TDO`** | 芯片 → 调试器 | 串行测试数据输出（**串联进下一颗芯片的 `TDI` 形成菊花链！**） |
| **`/TRST`** | 调试器 → 芯片 | 可选硬件复位（即便不接，只要拉高 `TMS=1` 连打 **5 个 `TCK` 时钟** 也能强制软复位！） |

![图 9-1 JTAG 菊花链架构 vs ARM SWD 两线精简调试协议包结构](../assets/images/ch09_swd_jtag_debug.svg)

### 2. 边界扫描（Boundary Scan）是怎么“不写一行代码测虚焊”的？
看**图 9-1 A**，JTAG 芯片在内部逻辑核心与每一个外部金属引脚之间，都偷偷塞进了一个微型锁存单元（**BSC，Boundary Scan Cell**），并把所有引脚的单元串成一条首尾相连的移位链。
在产线检测时，工程师通过 JTAG 把芯片切成 `EXTEST`（外测模式），**完全接管所有引脚的输出电平**：让芯片 A 的第 15 脚输出 `1`，然后顺着 JTAG 链把芯片 B 第 42 脚（PCB 上连着同一根走线）读回来——如果是 `1` 说明焊得稳稳当当；如果是 `0` 说明虚焊断路或对地短路！几百个 BGA 锡球几秒钟全部体检完毕！

### 3. TAP（Test Access Port）16 状态机精髓
整个 JTAG 只靠 `TMS` 一根线在每个 `TCK` 上升沿上的 `0` 或 `1`，驱动一个精巧的 16 状态有限状态机在两条主支路上切换：
- **`IR` 支路（Instruction Register 指令寄存器）**：先往里移入一条暗号命令（比如 `IDCODE` 读芯片身份、`BYPASS` 让不关心的芯片短路旁路加速、或 `EXTEST`）；
- **`DR` 支路（Data Register 数据寄存器）**：根据刚选好的指令，把具体的数据或地址移进移出。

```mermaid
stateDiagram-v2
    [*] --> TestLogicReset: 连续5拍 TMS=1
    TestLogicReset --> RunTestIdle: TMS=0
    RunTestIdle --> SelectDRScan: TMS=1
    SelectDRScan --> CaptureDR: TMS=0
    CaptureDR --> ShiftDR: TMS=0 (串行移位数据)
    ShiftDR --> Exit1DR: TMS=1
    Exit1DR --> UpdateDR: TMS=1 (生效!)
    UpdateDR --> RunTestIdle: TMS=0
    SelectDRScan --> SelectIRScan: TMS=1
    SelectIRScan --> ShiftIR: TMS=0→0 (切入指令移位)
    ShiftIR --> UpdateIR: TMS=1→1
    UpdateIR --> RunTestIdle: TMS=0
```

---

## 9.3 ARM SWD 深度透视：两根线如何完成全速在线调试？

对于一颗只有 20 脚、32 脚甚至 48 脚的 Cortex-M 单片机（如 STM32、nRF52、RP2040），硬生生占用 5 个 JTAG 调试脚实在太奢侈了。于是 ARM 推出了 **SWD（Serial Wire Debug）**——它与 JTAG 共享同一套片内 **CoreSight 调试内核（DAP: Debug Access Port）**，但把外部引脚压缩到了极致的 **2 根线**：
- **`SWCLK`**：调试器发出的单向同步时钟（典型 `1MHz ~ 10MHz+`）；
- **`SWDIO`**：双向半双工数据线（调试器与芯片轮流说话，中间隔着 **`Turnaround 换向周期`**）。
*(强烈建议板子上同时引出 **`GND`**、**`VTref/VCC`**（供调试器自动匹配 `1.8V/3.3V` 电平！**注意 VTref 通常只做参考输入而非供电**）以及 **`NRST`**（关键救砖脚）！)*

### 1. SWD 一次 32 位寄存器读/写包逐位拆解（对照图 9-1 B）
每一次读写操作，都由主机发起一个紧凑的 **8 位请求头（Header，LSB First）**：
```text
Bit0: Start (固定为 1)
Bit1: APnDP (0=访问调试端口 DP，1=访问内存总线访问端口 AP)
Bit2: RnW   (0=写 Write，1=读 Read)
Bit3~4: A[3:2] (目标寄存器偏移地址)
Bit5: Parity (Bit1~Bit4 这 4 位中 1 的个数偶校验!)
Bit6: Stop  (固定为 0)
Bit7: Park  (固定为 1，上拉停靠)
```
紧接着是：
1. **`Trn`（Turnaround 换向周期，默认 1 个时钟拍）**：主机立刻松开 `SWDIO` 变高阻，把麦克风递给目标芯片，避免两边短暂同时推挽短路；
2. **`ACK`（3 位应答，LSB First）**：
   - `0b001` = **`OK`**（一切顺利！）；
   - `0b010` = **`WAIT`**（目标总线正忙，待会重发）；
   - `0b100` = **`FAULT`**（出错了，需读 DP 状态寄存器清标志）。
3. **`Data`（32 位数据，LSB First）+ `Parity`（1 位偶校验）**：读写一个完整的 32 位字！

### 2. 调试器怎么通过两根线“冻结 CPU 并读写内存”？
答案就在 **`DP → AHB-AP`** 这条硬件暗道里：
- **`SW-DP`（Debug Port）**：负责处理 SWD 物理握手、切换 `JTAG/SWD` 模式以及读写控制状态；
- **`MEM-AP / AHB-AP`（Memory Access Port）**：**直接连在芯片内部的 AHB 系统总线上，拥有和 CPU 一模一样的内存读写权限！**
  - 当你想**烧录固件**时：调试器往 RAM 塞一小段极快的 Flash 编程算法，或者直接操控 Flash 控制器寄存器一页页写进去；
  - 当你想**暂停 CPU（Halt）**时：调试器直接通过 `AHB-AP` 往 Cortex-M 固定的核心调试寄存器 **`DHCSR`（地址 `0xE000_EDF0`）** 写入魔数密钥 **`0xA05F_0003`**，CPU 流水线在下一拍立刻原地冻结！
  - 当你想**打硬件断点**时：调试器把对应代码地址写进芯片的 **`FPB`（Flash Patch and Breakpoint）** 单元，CPU 取指撞上这个地址时自动停机！

---

## 9.4 绝招揭秘：从“JTAG 模式”切换成“SWD 模式”的 16 位暗号

因为 STM32 等芯片的 `PA13/PA14` 默认兼职 JTAG 与 SWD，芯片刚上电时处于 JTAG 兼容状态。调试器每次连接前，必须在 `SWDIO` 上发出一套**固定切换暗号序列**：
1. 连续发 **≥ 50 个 `1`**（确保总线复位）；
2. 发送固定的 16 位魔法切换字 **`0xE79E`（LSB First）**——相当于喊：“别用 JTAG 了，立刻切进 SWD 模式！”；
3. 再连续发 **≥ 50 个 `1`** + 至少 2 个 `0` 空闲拍；
4. 立刻发 `Read DPIDR (0x00)` 请求，如果芯片乖乖吐回 `0x1BA01477`（Cortex-M3）或 `0x2BA01477`（Cortex-M4）等身份 ID——恭喜，连接成功！

---

## 9.5 从零手搓：极简 C 语言 SWD 请求包生成与模式切换 (`Bit-Bang-C`)

```c
/* [Bit-Bang-C] 软件模拟 ARM SWD 模式切换暗号与 8-bit 请求头发送 */
#include <stdint.h>

extern void gpio_write(uint8_t pin, int level);
extern void gpio_mode_out(uint8_t pin);
extern void gpio_mode_in(uint8_t pin);
extern int  gpio_read(uint8_t pin);
extern void delay_us(uint32_t us);

#define PIN_SWCLK 1
#define PIN_SWDIO 2

static void swd_write_bit(int bit) {
    gpio_write(PIN_SWCLK, 0);
    gpio_write(PIN_SWDIO, bit ? 1 : 0);
    delay_us(1);
    gpio_write(PIN_SWCLK, 1); /* 上升沿采样 */
    delay_us(1);
}

static void swd_write_bits(uint32_t val, int count) {
    for (int i = 0; i < count; i++) {
        swd_write_bit((val >> i) & 0x01); /* LSB First! */
    }
}

/* 1. 发送标准 JTAG → SWD 魔法切换序列 */
void swd_jtag_to_swd_reset(void) {
    gpio_mode_out(PIN_SWDIO);
    for (int i = 0; i < 56; i++) swd_write_bit(1); /* ≥50 个 1 复位线路 */
    swd_write_bits(0xE79E, 16);                    /* JTAG-to-SWD 魔法切换字 */
    for (int i = 0; i < 56; i++) swd_write_bit(1); /* 再次复位进入 SWD 空闲 */
    swd_write_bits(0x00, 4);                       /* 补空闲低拍 */
}

/* 2. 拼装标准 8 位 SWD 请求头（含偶校验计算） */
uint8_t swd_make_header(int ap_ndp, int r_nw, uint8_t reg_addr) {
    uint8_t a2 = (reg_addr >> 2) & 0x01;
    uint8_t a3 = (reg_addr >> 3) & 0x01;
    uint8_t parity = (uint8_t)((ap_ndp ^ r_nw ^ a2 ^ a3) & 0x01);
    return (uint8_t)(
        (1U << 0)      | /* Start = 1 */
        (ap_ndp << 1)  | /* AP=1 / DP=0 */
        (r_nw << 2)    | /* Read=1 / Write=0 */
        (a2 << 3)      |
        (a3 << 4)      |
        (parity << 5)  | /* 偶校验 */
        (0U << 6)      | /* Stop = 0 */
        (1U << 7)        /* Park = 1 */
    );
}
```

---

## 9.6 双视角工程落地速览：MCU 调试器与 Linux `OpenOCD`

### `[Host-PC]$` 开源调试瑞士军刀 `OpenOCD` + `GDB` 常用命令行
无论你用 ST-Link、DAPLink（CMSIS-DAP）还是 J-Link，在 Linux/Windows 命令行下用 **OpenOCD** 一条命令就能搞定烧录、擦除与 GDB 远程断点调试：
```bash
# 1. 通过 DAPLink + SWD 一键把 firmware.elf 烧录进 STM32F4 并校验复位运行
[Host-PC]$ openocd -f interface/cmsis-dap.cfg -f target/stm32f4x.cfg \
           -c "program build/firmware.elf verify reset exit"

# 2. 当 SWD 引脚被误复用导致连不上时，强制采用“复位下连接”模式救砖擦除！
[Host-PC]$ openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
           -c "reset_config srst_only connect_assert_srst" \
           -c "init; reset halt; stm32f1x mass_erase 0; exit"
```

### `[Linux-Board]$` 在嵌入式 Linux 平台上玩转片上 JTAG
高端 SoC（如 RK3568、i.MX6、Zynq）上跑的 Linux 通常把调试脚引出到 20-Pin ARM JTAG 座子上，**甚至你可以反过来用树莓派/RK3568 的几个 GPIO 运行 OpenOCD 去给旁边的 STM32 烧程序（`linuxgpiod` 驱动）**，省下一个外部调试器！

### 附：常见调试排针引脚定义速查（20-Pin 标准 JTAG vs 10-Pin Cortex SWD）

| 信号角色 | 20-Pin 标准 ARM JTAG (2.54mm) | 10-Pin 精简 Cortex SWD (1.27mm) | 接线安全提示 |
| :--- | :--- | :--- | :--- |
| **`VTref` (参考电压)** | Pin 1 | Pin 1 | 接目标板 `VCC`（供调试器感知 1.8V/3.3V） |
| **`SWDIO / TMS`** | Pin 7 | Pin 2 | 双向核心数据线 / JTAG 状态切换 |
| **`SWCLK / TCK`** | Pin 9 | Pin 4 | 同步调试时钟线 |
| **`SWO / TDO`** | Pin 13 | Pin 6 | 可选 `SWO` 追踪输出 / JTAG 数据回传 |
| **`TDI`** | Pin 5 | Pin 8 (仅 JTAG 用) | JTAG 串行数据输入 |
| **`NRST` (系统复位)** | Pin 15 | Pin 10 | **极力推荐接上！** 救砖必备神器 |
| **`GND` (参考地)** | Pin 4, 6, 8, 10, 12, 14, 16, 18, 20 | Pin 3, 5, 9 | 至少可靠接通 1 根地线 |

### 彩蛋神器：`SWO` 单线调试打印 & 量产防抄板读保护 `RDP`
1. **SWO（Serial Wire Output）**：在 SWD 的两根线之外再多接 1 根 `SWO` 脚（如 STM32 的 `PB3`），就能开启 ARM CoreSight 里的 **`ITM` 追踪通道**，用高达数 Mbps 的速度实时把 `printf()` 日志吐进调试器——**不占用任何一组宝贵的 UART 串口，而且几乎不拖慢 CPU 实时控制环！**
2. **读保护 `RDP`（Readout Protection）**：产品正式量产发售前，为了防止竞争对手用 ST-Link 轻轻一点就把你的核心固件全盘偷走，工程师会开启芯片内部读保护锁：
   - **`Level 0`**：默认无保护，随意读写调试；
   - **`Level 1`**：锁定 Flash 禁止外部读出！调试器依然可以连上，但只要执行“降级回 Level 0”，芯片硬件会**自动瞬间抹空整片 Flash（自毁防盗）**；
   - **`Level 2`**：**永久熔断销毁 JTAG/SWD 物理调试口！** 不可逆转，一旦误开且没留 Bootloader 升级通道，该芯片就永远无法再通过调试器烧录！新手实验**绝对不要轻易触碰 Level 2！**

---

## 9.7 新手高频翻车现场与“SWD 救砖”Checklist

| 症状现象 | 90% 的真实原因 | 救砖与解决对策 |
| :--- | :--- | :--- |
| 刚写完一段代码烧进去，再点下载报 `No target connected`！ | 代码把 `PA13/PA14` 配成了普通 GPIO、误关 SWD 时钟、或进深睡休眠 | **Connect Under Reset 三步法**：按住 `NRST` → 点下载/擦除 → 瞬间松开！ |
| 接线 100% 正确但偶尔下载校验失败或断线 | 杜邦线太长（>20cm）、`SWCLK` 速率开太高（如 10MHz）、缺 GND | 缩短线长至 `<10cm`，把调试速率降到 `500kHz ~ 1MHz` 测试 |
| 目标板是 `1.8V` 芯片，接 `3.3V` ST-Link 不识别或烧 IO | 调试器电平不匹配！ | 必须选用带 `VTref` 电平自适应的调试器（如 J-Link / DAPLink-1.8V） |
| 烧录前报 `Readout Protection (RDP) Enabled` | 芯片开启了读保护锁 | 使用 STM32CubeProgrammer / OpenOCD 执行解除保护（会触发全片擦除） |
| 自己画板子只留了 `SWCLK/SWDIO`，没留 `NRST` | 忘记一旦代码误改 GPIO 将极难救砖！ | **硬件铁律**：PCB 上 SWD 测试点请务必保留 **5 脚：`VCC / GND / SWDIO / SWCLK / NRST`** |
