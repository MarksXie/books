# 嵌入式接口协议核心术语速查词典

本词典收录全书最常出现的核心英文缩写与工程概念，采用**“英文缩写 + 中文全称 + 大白话解释 + 典型场景”**四栏排版，方便阅读过程中随时翻查。

| 缩写 / 术语 | 英文全称 | 通俗大白话解释 | 典型出现章节 / 场景 |
| :--- | :--- | :--- | :--- |
| **ACK / NACK** | Acknowledge / Not Acknowledge | 收件人回传的“收到！”（应答）或“没收到/别再发了！”（非应答）确认信号。 | I2C 每字节第 9 位、CAN 应答槽、SWD 响应包 |
| **Active-Low** | Active-Low Signal | 低电平有效：平时保持高电平睡觉，拉成低电平时才开始干活，常写作 `/CS` 或 `RST_N`。 | SPI 片选、芯片复位引脚 |
| **Arbitration** | Bus Arbitration | 总线仲裁：多个设备同时想说话时，不吵架、不丢数据的“礼貌抢麦”裁判规则。 | I2C 多主仲裁、CAN 非破坏性逐位仲裁 |
| **Asynchronous** | Asynchronous Communication | 异步通信：没有专门的时钟线，双方各自盯着自己的手表按约定节奏收发数据。 | UART 串口、1-Wire 单总线 |
| **Baud Rate** | Baud Rate | 波特率：每秒钟信号状态（符号）变化的次数；常见二进制数字通信中 1 Baud = 1 bps。 | UART（9600 / 115200 / 1500000） |
| **Bit-Banging** | Bit-Banging (Software Emulation) | 软件模拟时序：不用芯片自带的硬件通信外设，纯靠 CPU 代码手动控制 GPIO 翻高翻低与微秒延时来凑出协议波形。 | 透视原理、引脚紧张时临时扩展 I2C/SPI/1-Wire |
| **Bit Stuffing** | Bit Stuffing | 位填充：连续出现太多相同的 `0` 或 `1` 时，硬件强行塞入一个反向比特，防止接收方久等不到跳变而时钟跑偏。 | CAN（连 5 个同位插反位）、USB（连 6 个 `1` 插 `0`） |
| **BRS** | Bit Rate Switch | 比特率切换：CAN-FD 特有开关，允许在仲裁完后的“数据段”瞬间把传输速率拉高数倍。 | CAN-FD 高速电机/传感器通信 |
| **Bus Capacitance** | Bus Capacitance ($C_b$) | 总线寄生电容：PCB 走线、排线与芯片引脚像无数个迷你小水杯一样蓄电，会拖慢上升沿速度。 | I2C 上拉电阻计算、高速 PCB 设计 |
| **CAN-FD** | CAN with Flexible Data-Rate | 可变速率 CAN：经典 CAN 的升级版，单帧有效载荷从 8 字节扩至 64 字节，数据段速率可达 2~8 Mbps。 | 新能源汽车、机器人关节、工业 PLC |
| **Clock Stretching** | Clock Stretching | 时钟拉伸：I2C 从机一时忙不过来时，主动把 `SCL` 时钟线死死拉低，逼迫主机暂停等待。 | I2C 慢速传感器与 EEPROM |
| **CMOS** | Complementary Metal-Oxide-Semiconductor | 互补金属氧化物半导体逻辑：现代绝大多数低功耗芯片采用的电平与电路工艺，高低阈值对称性好。 | 1.8V / 3.3V / 5V 现代 MCU 与 SoC |
| **Common-Mode** | Common-Mode Noise / Rejection | 共模干扰/抑制：两条线同时被外界电磁场抬高或压低相同幅度，差分接收器通过“相减”把噪声抵消掉。 | RS-485、CAN、USB 抗干扰本质 |
| **CPOL / CPHA** | Clock Polarity / Clock Phase | 时钟极性（空闲时高还是低）与时钟相位（第 1 个边沿还是第 2 个边沿采样），两两组合出 SPI 的 4 种模式。 | SPI 主从对接核心配置项 |
| **CRC** | Cyclic Redundancy Check | 循环冗余校验：给数据包算出的高强度“防伪校验码”，能查出绝大多数单比特与突发传输错误。 | CAN、USB、SD 卡、Modbus-RTU |
| **Crosstalk** | Signal Crosstalk | 串扰：两根信号线靠得太近，一根线上信号剧烈跳变时，通过电磁耦合把“假脉冲”传染到隔壁线上。 | 高速排线、并行总线、SPI/I2S 长线 |
| **CTS / RTS** | Clear To Send / Request To Send | UART 硬件流控信号线：发数据前先问对方“缓冲区空了吗”，避免高速串口发太快丢字节。 | 高速蓝牙/Wi-Fi 模组 UART 通信 |
| **Dead Time** | Dead-Time Insertion | 死区时间：互补 PWM 驱动上下两个 MOS 管切换时，刻意留出几百纳秒“同时关闭”的保险间隙，防止电源直通炸管。 | 电机 FOC 驱动、逆变器、开关电源 |
| **Differential** | Differential Signaling | 差分信号：用两根反着走的线传递信号，靠“两线电压差”而非“相对地线的电压”判断 0 和 1。 | RS-485、CAN、USB、以太网、HDMI |
| **DMA** | Direct Memory Access | 直接内存访问：让硬件外设不经过 CPU 搬运，直接把收发的数据批量读写进内存，极大解放算力。 | 高速 UART/SPI/I2S/ADC 采集 |
| **Dominant / Recessive** | Dominant / Recessive State | 显性 / 隐性：CAN 总线中的“霸道态”（逻辑 0，压差约 2V）与“谦让态”（逻辑 1，压差 0V）；只要有节点发显性，总线就是显性。 | CAN / CAN-FD 总线仲裁与错误帧 |
| **DTS / DT** | Device Tree Source | 设备树：嵌入式 Linux 里用来向内核描述硬件接线（哪个引脚是 I2C、波特率多少、地址是多少）的“硬件户口本”。 | Linux 驱动适配与外设使能 |
| **Duty Cycle** | Duty Cycle | 占空比：PWM 一个完整周期里，高电平所占的时间比例（如 50% 就是一半高一半低）。 | 调光 LED、直流电机调速、舵机控制 |
| **Endpoint** | USB Endpoint | 端点：USB 设备内部真正负责收发数据的“逻辑邮箱号”，每个设备必有用于控制枚举的端点 0（EP0）。 | USB 协议栈与固件开发 |
| **Enumeration** | USB Enumeration | 枚举：USB 设备刚插上电脑时，主机与设备之间完成“查户口、读简历、发工牌地址、选工作档位”的全套握手过程。 | USB 识别与驱动匹配 |
| **ESD** | Electrostatic Discharge | 静电放电：干燥天气人体或外物带的数千伏瞬间高压脉冲，能轻易击穿裸露芯片引脚。 | 户外接口、USB/CAN/RS-485 防护 |
| **FIFO** | First-In, First-Out Buffer | 先进先出缓冲队列：外设硬件自带的小蓄水池，允许先囤积若干字节再一次通知 CPU 取走，减少中断次数。 | UART/SPI/I2S/CAN 控制器 |
| **Full-Duplex** | Full-Duplex | 全双工：双向两车道，同一瞬间既能发数据又能收数据，互不耽误。 | UART（独立 TX/RX）、SPI（独立 MOSI/MISO） |
| **Ground Bounce** | Ground Bounce | 地弹：大量引脚瞬间同时拉低灌入大电流时，地线寄生电感会导致芯片内部“假地”电压短暂飙升。 | 高速并行总线、大电流开关电路 |
| **Half-Duplex** | Half-Duplex | 半双工：单车道双向通行，能发也能收，但同一时刻只能有一方说话。 | RS-485、I2C、1-Wire、SWD、USB 2.0 |
| **Hold Time** | Hold Time ($t_h$) | 保持时间：时钟采样边沿刚刚过去之后，数据线还必须继续稳住不能立刻翻脸的最短时间。 | 同步总线（SPI、I2C、SDRAM）时序检查 |
| **I2S** | Inter-IC Sound | 集成电路内置音频总线：专门用于芯片间高速连续流式传输数字音频 PCM 数据的同步接口。 | 麦克风、音频 Codec、功放与声卡 |
| **Impedance** | Characteristic Impedance ($Z_0$) | 特征阻抗：高频信号沿着传输线奔跑时感受到的“等效阻力”（如 CAN/485 为 120Ω、USB 为 90Ω），失配会产生反射。 | 差分线、高速时钟线、PCB 叠层 |
| **Jitter** | Clock Jitter | 时钟抖动：时钟跳变边沿相对于理想时刻的微小随机晃动，在音频里会直接恶化信噪比与听感。 | I2S 高保真音频、高速串行通信 |
| **JTAG** | Joint Test Action Group | 联合测试行动组标准调试接口（IEEE 1149.1），支持多芯片串联菊花链调试与硬件边界扫描。 | FPGA、ARM、SoC 调试与产线测板 |
| **LSB / MSB** | Least / Most Significant Bit | 最低有效位（最右边代表 1 的位）/ 最高有效位（最左边权值最大的位）；协议必须规定先发哪一头。 | UART（LSB 先）、I2C/I2S（MSB 先） |
| **MCLK** | Master Clock | 主时钟：I2S 音频系统中常提供给 Codec 芯片内部滤波与 PLL 的基准高频时钟（通常为采样率的 256 倍）。 | 音频 Codec 与数字功放 |
| **NRZI** | Non-Return-to-Zero Inverted | 反向不归零编码：USB 物理层编码规则——遇到数据 `0` 就翻转差分状态，遇到数据 `1` 就保持不变。 | USB 1.x / 2.0 物理层 |
| **Open-Drain** | Open-Drain Output | 开漏输出：芯片引脚内部只有负责“拉低到地”的下管 MOS，没有“推高”的上管，必须外接上拉电阻才能输出高电平。 | I2C、1-Wire、复位线、中断线共享 |
| **Oversampling** | Oversampling | 过采样：UART 接收端常用 16 倍于波特率的高频时钟去反复偷看线路，抓准起始沿并只取每位正中央采样以抗毛刺。 | UART 硬件接收器核心机制 |
| **Overshoot / Ringing** | Overshoot & Ringing | 过冲与振铃：信号跃变冲过目标电压后像弹弓皮筋一样来回震荡，通常由走线过长与阻抗失配引起。 | 高速 SPI、长导线方波 |
| **Parasitic Power** | Parasitic Power Supply | 寄生供电：1-Wire 器件甚至不接电源线，趁总线空闲高电平时靠内部小电容“偷电存粮”，维持低电平时段的自身运行。 | DS18B20 两线极简接法 |
| **PCM** | Pulse Code Modulation | 脉冲编码调制：把连续的模拟声波按固定频率切片拍照（采样）并用整数记录幅度（量化）得到的原始数字音频。 | I2S、WAV 文件、ALSA 声卡 |
| **Pull-Up / Down** | Pull-Up / Pull-Down Resistor | 上拉 / 下拉电阻：在信号线空闲没人管时，轻轻把它牵引到电源（高）或地（低），防止悬空乱跳。 | I2C、1-Wire、按键输入、USB 速度识别 |
| **Push-Pull** | Push-Pull Output | 推挽输出：引脚内部上下两颗 MOS 管轮流工作，既能主动把线“推”到高电平，也能主动“拉”到低电平，驱动能力强。 | SPI、UART、普通 LED 输出 |
| **PWM** | Pulse Width Modulation | 脉冲宽度调制：保持频率不变，靠调整一个周期内高电平占的比例（占空比），来等效模拟电压或传递控制量。 | 舵机控制、调光、电机调速 |
| **QSPI** | Quad Serial Peripheral Interface | 四线 SPI：把传统单向数据线扩展成 4 根双向并行数据线（IO0~IO3），配合 DDR 双沿采样实现极高读取带宽。 | NOR Flash 存储、高速彩屏 |
| **Rise Time** | Rise Time ($t_r$) | 上升时间：信号从低电平幅值的 10%（或 30%）爬升到 90%（或 70%）所花费的时间，决定协议上限速度。 | I2C 总线速度校验、示波器诊断 |
| **Repeated Start** | Repeated Start (`Sr`) | 重复起始条件：I2C 主机不发 STOP 释放总线，直接再发一次 START 切换读写方向，防止其他主机中途插队。 | I2C 读寄存器标准组合时序 |
| **Setup Time** | Setup Time ($t_{su}$) | 建立时间：在时钟采样边沿到来之前，数据线必须提前稳稳准备好的最短时间，违背会导致采到错误旧值或亚稳态。 | SPI、I2C、并行总线时序收敛 |
| **Simplex** | Simplex Communication | 单工通信：单向广播喇叭，永远只能 A 发 B 收，反向不能传。 | 传统红外遥控、单向 LED 指示、PWM |
| **Slew Rate** | Slew Rate | 压摆率：输出电压变化的陡峭程度；太陡易产生电磁辐射和振铃，太缓则限制最高通信速率。 | CAN、RS-485 低辐射收发器 |
| **SWD** | Serial Wire Debug | 串行线调试：ARM 推出的极简两线调试协议（`SWCLK` + `SWDIO`），完美替代引脚众多的 JTAG 用于单片机烧录与断点调试。 | STM32 / RP2040 / Cortex-M 全系 |
| **Synchronous** | Synchronous Communication | 同步通信：带一根专门的时钟线当“节拍器”，收发双方听同一声鼓点读写每一位，速率远超异步通信。 | SPI、I2C、I2S、SWD、JTAG |
| **TAP** | Test Access Port | 测试访问端口：JTAG 协议核心的 16 状态有限状态机，只靠 `TMS` 一根线在时钟边沿上的 `0/1` 序列就能指挥全部调试动作。 | JTAG 芯片调试与边界扫描 |
| **TDM** | Time Division Multiplexing | 时分复用：把一帧时钟时间切分成多个“座位”，让 4/8/16 路音频通道轮流在同一根数据线上跑。 | 阵列麦克风、多声道车机功放 |
| **Termination** | Termination Resistor | 终端匹配电阻：焊在高速或长距离差分总线最两端、阻值等于线缆特征阻抗（如 120Ω）的“吸波海绵”，消除信号反射。 | CAN / CAN-FD、RS-485 |
| **TTL** | Transistor-Transistor Logic | 晶体管-晶体管逻辑：早期经典 5V 数字电平标准，如今工程界常泛指“未经升压/反相的芯片引脚原生单端电平（3.3V/5V）”。 | USB-TTL 模块、UART TTL 接口 |
| **Wired-AND** | Wired-AND Logic | 线与逻辑：多个开漏输出直接并在一根带上拉电阻的线上，只要有任意一个人拉低，整条线就是低电平；全员放手才恢复高电平。 | I2C 总线仲裁、多源低有效中断 |
| **XIP** | eXecute In Place | 芯片内原地执行：CPU 可以直接像读内存一样从外部 QSPI Flash 中取指令运行代码，无需先拷贝进 RAM。 | ESP32、STM32、MCU 启动存储 |
