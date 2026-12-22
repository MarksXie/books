# 第 4 章：SPI 与 QSPI 全解——极速全双工与四种 CPOL/CPHA 模式透视

> **本章核心目标**：理解为什么一旦需要刷彩屏、读写 Flash 或高频读取 IMU 数据，工程师就会毫不犹豫投入 SPI 的怀抱；彻底揭开 `MOSI/MISO` 背后的“环形移位寄存器”本质、一张图永久记牢令人头疼的 `CPOL / CPHA` 四种模式，并进一步打通 **Dual/Quad SPI（QSPI）与 XIP 原地执行** 的高速秘密。

---

## 4.1 生活直觉类比：乐队指挥与“一拍交换一颗糖”

如果说 UART 像没有节拍器的对讲机、I2C 像礼貌缓慢的教室举手点名，那么 **SPI（Serial Peripheral Interface，串行外设接口）** 就是**交响乐团里的极速双人对传**！

想象你和朋友对面站着，你右手有一串 8 颗珠子（**主机发送字节**），他左手也有一串 8 颗珠子（**从机准备返回字节**）：
1. 你们俩中间有一根指挥棒（**`SCLK` 时钟线**）和一台扩音器（**`/CS` 片选线**）。
2. 当你喊一声“3 号同学，拉低你的 `/CS` 牌子，轮到你了！”，其他所有同学立刻闭嘴把耳朵捂上（引脚进入高阻态）。
3. 接下来，你每挥一下指挥棒（**1 个 `SCLK` 周期**），你就同时从 **`MOSI`** 线上塞给他 1 颗珠子，**同一瞬间**他从 **`MISO`** 线上塞给你 1 颗珠子！
4. 挥满 8 下，**你的 8 颗珠子全到了他手里，他的 8 颗珠子全到了你手里**——全双工零废话、没有地址头、没有 ACK 等候、不需要开漏上拉电阻，全靠强有力的**推挽输出**一路狂飙到 `10MHz ~ 80MHz+`！

---

## 4.2 物理接线与拓扑：四根线、菊花链与“一个萝卜一个坑”

标准 SPI 采用 **4 根核心信号线**（全为推挽输出，除未被选中的从机 `MISO` 须切为高阻态外）：

| 常见引脚名 | 别名（老手册/新规范） | 方向（主视角） | 核心职责 |
| :--- | :--- | :--- | :--- |
| **`SCLK`** | `SCK` / `CLK` | 主 → 从 | 同步时钟节拍器，**只能由主机产生** |
| **`MOSI`** | `SDI` / `COPI` / `DO` | 主 → 从 | **M**aster **O**ut **S**lave **I**n（主机发出、从机收进） |
| **`MISO`** | `SDO` / `CIPO` / `DI` | 从 → 主 | **M**aster **I**n **S**lave **O**ut（从机发出、主机收进） |
| **`/CS`** | `SS` / `NSS` / `CE` | 主 → 从 | **低电平有效片选**，拉低哪个芯片就选中哪个芯片 |

> [!TIP]
> **为什么有些老模块把引脚叫 `SDI / SDO` 容易接错？**
> `MOSI` 和 `MISO` 是**站在“主从关系”角度起的名字**，所以连接永远是 **直连**（`MOSI → MOSI`，`MISO → MISO`）；而 `SDI`（串行数据输入）和 `SDO`（串行数据输出）是**站在器件自己视角起的名字**，接主机时须交叉（主 `MOSI` → 从 `SDI`）。接线前花 5 秒看一眼手册箭头方向准没错！

*(行业备注：近年来部分国际组织推荐使用更中性的 `COPI / CIPO`（Controller/Peripheral）替代 `MOSI / MISO`，但目前 99% 的芯片手册与开发板丝印仍沿用 `MOSI / MISO`。)*

### 两种典型多设备拓扑（见图 4-1 A / B）
1. **独立片选拓扑（绝对主流）**：`SCLK`、`MOSI`、`MISO` 三根线所有从机共享，但**每个从机必须独占一根主机 `/CS` 引脚**。想跟 Flash 说话就只拉低 `/CS1`（此时 `/CS2` 保持高电平，LCD 屏的 `MISO` 必须老老实实处于高阻态 `Hi-Z`，避免跟 Flash 撞车短路！）。缺点很明显：挂 10 个外设就要白白耗掉 10 根片选线。
2. **菊花链拓扑（Daisy-Chain）**：只用 **1 根共享 `/CS`**，把主机 `MOSI` 接进 Slave1，Slave1 的输出再接进 Slave2，最后一片再连回主机 `MISO`，像糖葫芦一样串成一条巨型移位寄存器！缺点是更新最后一片的数据也必须把前面所有片子重新推一遍；典型应用是级联 LED 恒流驱动芯片（如 `74HC595`、点阵屏驱动）或多片同步采样 ADC。

> [!IMPORTANT]
> **关于 SPI 的“全双工交换铁律”！**
> 哪怕你只想从 Flash 里“读”1 个字节，SPI 主机也**必须**往线上“发”1 个无意义的哑字节（Dummy Byte，通常是 `0xFF` 或 `0x00`），因为**没有发送动作就不会产生 `SCLK` 时钟，没有时钟从机就永远吐不出数据！** 同理，当你只想往屏幕“写”1 个像素时，主机也会同时把 `MISO` 上的垃圾字节悄悄收进来（直接丢弃即可）。

![图 4-1 SPI 拓扑结构与四种 CPOL CPHA 工作模式采样边沿全图鉴](../assets/images/ch04_spi_topology_and_4modes.svg)

---

## 4.3 彻底攻克新手噩梦：一张图永久记牢四种 `CPOL / CPHA` 模式

几乎每一个初次接触 SPI 的初学者，都会被数据手册上写的 `SPI Mode 0`、`Mode 3`、`CPOL=1, CPHA=1` 搞得云里雾里。**其实你根本不需要死背表格，只要死死记牢下面两句大白话**：

1. **`CPOL`（Clock Polarity，时钟极性）** = **“指挥棒没挥动（空闲）的时候，是垂在下面还是举在上面？”**
   - `CPOL = 0`：空闲时 `SCLK` 保持 **低电平 (`0`)**；有效脉冲先变高、后回低（第 1 边沿是上升沿 ↑，第 2 边沿是下降沿 ↓）。
   - `CPOL = 1`：空闲时 `SCLK` 保持 **高电平 (`1`)**；有效脉冲先变低、后回高（第 1 边沿是下降沿 ↓，第 2 边沿是上升沿 ↑）。

2. **`CPHA`（Clock Phase，时钟相位）** = **“是在时钟每拍子的第 1 个边沿拍照采样，还是第 2 个边沿拍照采样？”**
   - `CPHA = 0`：在 **第 1 个跳变沿** 采样锁存数据！（因此数据必须在 `/CS` 拉低后**提前就摆好第一位**，等到第 2 个边沿再切换成下一位。）
   - `CPHA = 1`：在 **第 2 个跳变沿** 采样锁存数据！（第 1 个边沿才开始把数据推出来切换，等第 2 个边沿稳稳拍下！）

把 `CPOL` 和 `CPHA` 像二进制两位那样组合起来（对照**图 4-1 C**）：

| SPI 模式 | `CPOL` | `CPHA` | 空闲 `SCLK` | 采样边沿（锁存读取） | 数据切换边沿 | 常见代表器件 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Mode 0** | `0` | `0` | 低 (`0`) | **上升沿 ↑（第 1 沿）** | 下降沿 ↓ | **绝对主流（~80%）**：W25Qxx Flash、SD 卡、多数传感器 |
| **Mode 1** | `0` | `1` | 低 (`0`) | 下降沿 ↓（第 2 沿） | 上升沿 ↑ | 少数 DAC、专用 ADC 与部分无线射频芯片 |
| **Mode 2** | `1` | `0` | 高 (`1`) | 下降沿 ↓（第 1 沿） | 上升沿 ↑ | 少数工业隔离芯片 |
| **Mode 3** | `1` | `1` | 高 (`1`) | **上升沿 ↑（第 2 沿）** | 下降沿 ↓ | **第二主流**：W25Qxx Flash（兼容 Mode 0/3）、部分 IMU |

> [!TIP]
> **神级发现：为什么很多 Flash 芯片手册写着“同时支持 Mode 0 和 Mode 3”？**
> 看看上表的采样边沿一栏就恍然大悟了！**Mode 0 和 Mode 3 全都是在 `上升沿 ↑` 采样、`下降沿 ↓` 切换数据**——唯一的区别仅仅是空闲时 `SCLK` 停在低还是高！反过来说，如果你把 `Mode 0` 的从机误配成了 `Mode 1`，就会导致采样恰好踩在对方切换数据的瞬间，或者**所有收到的字节稳定左移/右移整整 1 位**（比如 `0xAA` 读成 `0x55`）！

---

## 4.4 硬核原理进阶：高速 SPI 走线延迟、无 ACK 风险与 QSPI/XIP 飞跃

### 1. 为什么 SPI 到了 `40MHz ~ 80MHz` 突然读不准了？——回环延迟预算
在低速（`1MHz`，周期 `1000ns`）下，PCB 走线那几纳秒的延迟可以完全忽略。但当 SPI 飙升到 **`50MHz`** 时，整个时钟周期只有 **`20ns`**，半个周期（数据切换沿到对面采样沿的窗口）仅仅只有 **`10ns`！**

把光速折算到 FR4 电路板上，信号每走 `15cm` 耗时 `1ns`。来回一趟真实物理耗时包含：
$$t_{\text{loop}} = t_{\text{pcb\_sclk}} + t_{co(\text{slave})} + t_{\text{pcb\_miso}} + t_{su(\text{master})} \le \frac{T_{\text{SCLK}}}{2}$$
举个实际例子：如果外部 Flash 芯片的时钟到输出延迟 $t_{co} = 8\text{ ns}$，主机建立时间 $t_{su} = 3\text{ ns}$，光是芯片本身就已经吃掉了 `11ns` > 半个周期 `10ns`！所以哪怕 PCB 走线短到 `0mm`，在半周期采样下也必然读错！**工程解决办法**有二：
- 在高频 SoC（如 STM32H7、ESP32、RK3568）的硬件 SPI 控制器里开启 **“延迟采样 / Sample Shift”**，把主机自己的 `MISO` 采样点往后挪半个周期甚至若干纳秒；
- 把 SPI 时钟源端串接一颗 **`22Ω ~ 33Ω` 阻尼匹配电阻**，压制高频过冲振铃，同时让 `SCLK` 与 `MOSI/MISO` 尽量等长并紧贴完整地平面回流。

### 2. SPI 没有硬件 `ACK`，怎么保证数据没传错？
SPI 协议层连最基础的“你收到没？”都没有！**就算你把从机芯片直接从插座上拔了，主机发出去的数据也不会报错，只是会在 `MISO` 上因为浮空或上拉而永远读回全 `0xFF` 或全 `0x00`！** 因此，工程上通常在应用层加上两道防线：
1. **读固定身份 ID**：上电先发 `WHO_AM_I` 或 `JEDEC ID (0x9F)` 命令（如 W25Q128 必然返回 `0xEF 0x40 0x18`），验明正身；
2. **加 CRC 校验**：SD 卡 SPI 模式与各类工业传感器，会在数据包末尾附带 `CRC8` / `CRC16`。

### 3. 从 SPI 到 Dual SPI / Quad SPI（QSPI）与 XIP 魔法
普通 SPI 一拍只传 `1 bit`，当单片机想从外部 Flash 启动大型图形界面（如 LVGL 几百 KB 的图片与字体）时，速度还是不够爽。于是工程师做了一次极其暴力的扩容——**QSPI（Quad SPI）**：
- 把原本单向的 `MOSI (IO0)`、`MISO (IO1)` 改为双向线，再把 Flash 原本闲置的写保护 `/WP (IO2)` 和保持 `/HOLD (IO3)` 征用过来，凑成 **`4 根并行双向数据线 IO0~IO3`**！
- **每 1 个时钟拍子一口气吐出 4 个比特（半字节）**，速率直接暴涨 **4 倍**！如果再叠加 **DDR / DTR（双边沿采样，上升沿和下降沿各传 4 bit）**，配合 `133MHz` 时钟，单颗小到米粒的 8 脚 Flash 就能爆发出 **`133 MB/s`** 的恐怖带宽！（如今还有进一步扩到 8 线数据的 **Octal SPI / OSPI**。）
- **XIP（eXecute In Place，芯片内原地执行）**：高端 MCU（ESP32、STM32H7/U5、RP2040）内部的 QSPI 控制器甚至能把外部 Flash 直接**内存映射**到 CPU 地址空间（例如 `0x9000_0000`）。当你用指针去读那个地址，硬件自动偷偷发一段 QSPI 读指令把代码拉进 Cache 执行——让你用几块钱的外部 Flash 实现跟昂贵片内 Flash 一样的“原地跑代码”体验！

---

## 4.5 从零手搓：极简 C 语言软件模拟 SPI (`Bit-Bang-C`)

下面展示最经典的 **SPI Mode 0（`CPOL=0, CPHA=0`：空闲低，上升沿采样，下降沿换数据）** 全双工单字节交换函数。细品这 15 行代码，你会发现整个 SPI 控制器内部其实就是一个简洁到极致的移位循环！

```c
/* [Bit-Bang-C] 软件模拟 SPI Mode 0 (CPOL=0, CPHA=0) 全双工单字节交换 */
#include <stdint.h>

extern void gpio_write(uint8_t pin, int level);
extern int  gpio_read(uint8_t pin);
extern void delay_us(uint32_t us);

#define PIN_SCLK  1
#define PIN_MOSI  2
#define PIN_MISO  3
#define PIN_CS    4
#define SPI_DLY() delay_us(1)

/* 发起通信：拉低片选（Mode 0 空闲 SCLK 必须先稳在 0） */
void soft_spi_cs_low(void)  { gpio_write(PIN_SCLK, 0); gpio_write(PIN_CS, 0); SPI_DLY(); }
void soft_spi_cs_high(void) { gpio_write(PIN_CS, 1);   SPI_DLY(); }

/* 核心：同时发出 tx_byte 并收进 1 字节返回（MSB First！） */
uint8_t soft_spi_transfer_mode0(uint8_t tx_byte) {
    uint8_t rx_byte = 0;

    for (int i = 0; i < 8; i++) {
        /* 1. 在 SCLK 仍为低电平（切换窗口）时，提前把最高位摆上 MOSI */
        gpio_write(PIN_MOSI, (tx_byte & 0x80) ? 1 : 0);
        tx_byte <<= 1;
        SPI_DLY();

        /* 2. 拉高 SCLK 制造上升沿（第 1 沿）：双方同时锁存采样！ */
        gpio_write(PIN_SCLK, 1);
        rx_byte <<= 1;
        if (gpio_read(PIN_MISO)) {
            rx_byte |= 0x01;
        }
        SPI_DLY();

        /* 3. 拉低 SCLK（第 2 沿）：准备进入下一位切换窗口 */
        gpio_write(PIN_SCLK, 0);
    }
    return rx_byte;
}

/* 实战应用示例：读取 W25Q128 Flash 的 3 字节 JEDEC ID（命令 0x9F） */
void w25q128_read_id(uint8_t id[3]) {
    soft_spi_cs_low();
    (void)soft_spi_transfer_mode0(0x9F); /* 发命令，丢弃返回垃圾 */
    id[0] = soft_spi_transfer_mode0(0xFF); /* 发哑字节 0xFF 换回厂商 ID 0xEF */
    id[1] = soft_spi_transfer_mode0(0xFF); /* 换回存储类型 0x40 */
    id[2] = soft_spi_transfer_mode0(0xFF); /* 换回容量 0x18 (16MB) */
    soft_spi_cs_high();
}
```

---

## 4.6 双视角工程落地速览：MCU 与嵌入式 Linux

### `[MCU-STM32]` HAL 库配置 SPI Mode 0 并读取 JEDEC ID
```c
SPI_HandleTypeDef hspi1;

void spi1_init_mode0(void) {
    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;   /* CPOL = 0 */
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;    /* CPHA = 0 (第1沿采样) */
    hspi1.Init.NSS               = SPI_NSS_SOFT;       /* 强烈建议软件控 CS! */
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    HAL_SPI_Init(&hspi1);
}

/* 提示：硬件 NSS 在 STM32 上多帧连续发送极易出错，工程 99% 用普通 GPIO 手动拉低/拉高 CS！ */
uint8_t cmd[4] = {0x9F, 0xFF, 0xFF, 0xFF};
uint8_t rx[4]  = {0};
HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);
HAL_SPI_TransmitReceive(&hspi1, cmd, rx, 4, 100);
HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
/* 正常 rx[1..3] 应为 0xEF, 0x40, 0x18 */
```
*(刷 LCD 彩屏秘诀：绝对不要用 `HAL_SPI_Transmit` 逐像素死等，务必启用 **DMA + 双缓冲**，让 CPU 专心算下一帧画面！)*

### `[Linux-Board]$` 在嵌入式 Linux 中使用 `spidev` 用户态接口
Linux 的 SPI 控制器在设备树绑定 `spidev`（通用用户态透传驱动）后，会出现在 `/dev/spidevX.Y`（其中 `X` 是总线编号，`Y` 是片选编号）：

```bash
# 1. 查看系统已暴露的 SPI 用户态节点
[Linux-Board]$ ls -l /dev/spidev*

# 2. 使用内核自带测试工具 spidev_test 在 1MHz、Mode 0 下做 MOSI-MISO 短接回环测试
[Linux-Board]$ spidev_test -D /dev/spidev0.0 -s 1000000 -v -p "\x9F\xFF\xFF\xFF"

# 3. 观察实际挂载在某条 SPI 总线上的内核设备（如 Flash 已走 mtd 驱动而非 spidev）
[Linux-Board]$ ls /sys/bus/spi/devices/
```

> **提示**：对于板载 SPI Flash，Linux 正常会直接交给 `spi-nor` + `MTD` 子系统管理（表现为 `/dev/mtd0`）；对于 SPI 彩屏，则直接对接 `DRM/TinyDRM` 显示框架；只有需要自定义用户态协议的冷门传感器/ADC，才用 `spidev` + `ioctl(fd, SPI_IOC_MESSAGE(1), &tr)` 进行全双工收发。

---

## 4.7 新手高频翻车现场与排错 Checklist

| 症状现象 | 90% 的真实原因 | 快速排查与解决对策 |
| :--- | :--- | :--- |
| 读回数据全是 `0xFF` 或 `0x00` | `/CS` 没拉低、电源/GND 漏接、`MISO` 断线或从机还在复位态 | 逻辑分析仪确认 `/CS` 在 `SCLK` 翻转期间稳稳处于低电平 |
| 读出的 ID 永远正好差 2 倍（如 `0xAA` 变 `0x55`） | `CPHA` 配反（Mode 0 与 Mode 1 混用） | 核对数据手册时序图确认采样边沿，改用 Mode 0 或 Mode 3 |
| 杜邦线接 LCD 屏满屏花屏/雪花 | SPI 时钟开太高（如 40MHz），长线振铃串扰严重 | 先降到 `2MHz` 验证逻辑，再逐步提速；缩短连线并多接几根地线 |
| `DMA` 发送完立刻拉高 `/CS` 导致末字节丢失 | DMA 搬运完只是把数据塞进了 FIFO，移位器还没真正吐完！ | 必须等 `TXE` 且 `BSY`（Busy 标志）清零后再拉高 `/CS` |
| 挂两个 SPI 设备时相互干扰读出乱码 | 未选中的从机 `MISO` 没进高阻态，或两根 `/CS` 同时被拉低 | 检查代码确保互斥拉低 `/CS`；确认从机是否合规支持三态输出 |
| 一不小心把 `SPI` 的 `MOSI`/`MISO` 交叉接了 | 混淆了 `MOSI/MISO`（直连）与 `SDI/SDO`（交叉）命名 | 核对芯片引脚表上的 I/O 方向箭头（主出→从入，从出→主入） |
