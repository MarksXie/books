# 全局工程约定、三机拓扑基准与真机安全红线（必读）

在动手敲下本书第一行代码或连接第一根硬件线缆前，请花 10 分钟通读本规范。具身智能是一门横跨**三维几何、深度神经网络与高频物理机电控制**的硬核交叉学科——**弄反一个坐标系轴向、混淆弧度与角度、错装一个显卡驱动分支、或者把 12V 舵机电源倒灌进笔记本 USB 口**，轻则让训练了几小时的模型在部署时疯狂抽搐，重则瞬间击穿开发板与笔记本主板芯片。

为确保全书 16 章正文与 `companion_src/` 中所有 Python / C++17 代码前后严丝合缝，我们在此锁死所有数学符号、坐标系、三机环境与安全红线。

---

## 一、 三机协同终端命令提示符严格区分规范

本书依托三台真实物理设备构成一套完整的工业级**「零污染算力沙盒 + Linux 主力开发/仿真主机 + ARM64 硬实时边缘控制小脑」**协同系统。书中每一段终端命令前均带有明确的环境提示符（**复制命令执行时，切勿复制提示符本身**）：

| 提示符标识 | 代表的物理设备与执行上下文 | 硬件配置与职责边界 |
| :--- | :--- | :--- |
| `[Host-Ubuntu]$` | **联想拯救者 Y7000 (2019)** 普通用户终端<br>系统：**Ubuntu 26.04 LTS (`x86_64`)** | 搭载 **NVIDIA GTX 1060 (6GB, Pascal `sm_61`)**。承担全书日常代码编写、`MuJoCo` 物理仿真渲染、脚本专家采数、中轻量模型训练、`aarch64` 交叉编译、HIL 硬件在环物理仿真服务端及大小脑协同上位机。 |
| `[Host-Ubuntu]#` | 拯救者 Y7000 的 `root` 权限动作 | 涉及 `apt` 安装系统依赖、网卡静态 IP 配置、内核交叉编译打包时使用（日常通过 `sudo` 执行）。 |
| `[Win11-GPU-Sandbox]>` | **独立台式机** PowerShell 沙盒终端<br>系统：**Windows 11 (`x86_64`)** | 搭载 **i5-13600KF + NVIDIA RTX 4060 (8GB, Ada `sm_89`)**。**仅作为单文件夹纯绿色 GPU 训练/推理加速节点**：所有环境 100% 封闭在 `D:\embodied_gpu_sandbox\` 内，不开 WSL2/Hyper-V、不装全局 CUDA、不改系统注册表。 |
| `[Board-RK3568]$` | **KickPi K1 Mini (`RK3568B2`)** 普通用户终端<br>系统：**Ubuntu 24.04.5 LTS (`arm64`)** | 搭载四核 Cortex-A55 + 自制主线 **Linux 6.12 LTS (`PREEMPT_RT`)**。承担 C++17 无锁双环实时部署引擎运行（30Hz 端侧 ONNX 推理 + 500Hz 关节插值与安全保护）、HIL 联调、物理机械臂串口/CAN 驱动及 `ROS 2 Jazzy` 旁路节点。 |
| `[Board-RK3568]#` | KickPi K1 Mini 的 `root` 权限动作 | 涉及配置 `udev` 固定串口/相机规则、赋予 `SCHED_FIFO` 实时线程调度权限、`SocketCAN` 激活与 GPIO 急停访问时使用。 |

---

## 二、 全书统一目录规划与三机网络拓扑表

为与本仓库姊妹篇《从零构建 RK3568 主线 Linux 完整系统》无缝衔接，有线直连网段、端口与工作区路径统一规定如下：

### 1. 三机工作区路径约定
- **Y7000 宿主机（`Ubuntu 26.04`）**：`~/embodied-ws/`（可将本书 `companion_src/` 软链接或拷贝至此路径下运行）。
- **Win11 算力台式机（`RTX 4060`）**：`D:\embodied_gpu_sandbox\`（内含免安装版 `uv.exe`、独立 Python 3.12 缓存 `.python_cache/`、虚拟环境 `.venv/` 及拷贝过来的 `companion_src/` 与数据集，**直接删除该目录即可 100% 彻底卸载零残留**）。
- **KickPi K1 Mini 开发板（`RK3568`）**：`~/embodied-edge/`（存放交叉编译好的 `ARM64` C++17 二进制程序、`.onnx` 策略权重及 `robot_so100.cfg` 配置文件）。

### 2. 网络通信与硬件在环（HIL）端口规划
使用一根千兆网线将拯救者 Y7000 有线网口与 KickPi K1 Mini 网口直连，固定采用 `192.168.10.0/24` 静态网段（避开家庭/实验室路由器常见的 `192.168.1.x` 或 `192.168.0.x` Wi-Fi 网段，使 Y7000 可以**一边连 Wi-Fi 与 Win11 台式机互传数据集/权重或访问互联网，一边通过千兆有线网口与 RK3568 进行亚毫秒级确定性通信**）：

| 节点 / 链路 | IP 地址 / 端口号 | 协议与数据流向说明 |
| :--- | :--- | :--- |
| **Y7000 有线网口 IP** | `192.168.10.1` (`/24`) | HIL 物理仿真宿主服务端 / 大小脑模式下的上位机推理端 |
| **RK3568 有线网口 IP** | `192.168.10.100` (`/24`) | 边缘实时控制小脑（SSH 登录：`ssh ubuntu@192.168.10.100`） |
| **HIL 状态回传端口** | `UDP 19090` | `Y7000 (MuJoCo)` $\longrightarrow$ `RK3568`：发送 6 轴关节角/角速度反馈与压缩低延迟相机帧 |
| **HIL 电机控制端口** | `UDP 19091` | `RK3568 (500Hz C++环)` $\longrightarrow$ `Y7000 (MuJoCo)`：下发 6 轴目标位置或力矩指令帧 |
| **大小脑动作块端口** | `UDP 19095` | `上位机大脑 (Y7000 / Win11)` $\longrightarrow$ `RK3568 小脑`：以 10～30Hz 下发带单调序号的未来 $K$ 步 `ActionChunk` |

---

## 三、 核心软件栈版本锁定矩阵（防架构不兼容铁律）

> [!WARNING]
> **Pascal (`GTX 1060`, `sm_61`) 生存红线**：
> 1. **驱动红线**：NVIDIA 官方自 `515+` 引入的开源内核模块驱动（Ubuntu 包名带 `-open` 后缀，如 `nvidia-driver-580-open`）**仅支持 Turing (`GTX 16xx / RTX 20xx`) 及更新架构，完全不支持 Pascal (`GTX 1060`)**！在 Ubuntu 26.04 上必须安装专有闭源版 **`nvidia-driver-580`**（580 分支亦是官方支持 Pascal 架构的最后一代长期维护驱动分支）。
> 2. **PyTorch 二进制红线**：自 PyTorch `2.8+` 的默认 `cu128`（CUDA 12.8+）预编译包起，官方已移除 `sm_61` 内核代码，直接 `pip install torch` 会触发 `RuntimeError: CUDA error: no kernel image is available for execution on the device`。因此 Y7000 必须显式指定 **`cu126`** 索引源！

| 软件组件 | Y7000 (`Ubuntu 26.04`, `GTX 1060`) | Win11 沙盒 (`RTX 4060`) | RK3568 (`Ubuntu 24.04.5`, `ARM64`) |
| :--- | :--- | :--- | :--- |
| **Python 解释器** | `Python 3.12.x`（由 `uv` 锁定管理） | `Python 3.12.x`（沙盒内局部托管） | 系统原生 `Python 3.12.x` |
| **C++ 编译器标准** | `GCC 14/15` (`-std=c++17`) + `aarch64-linux-gnu-g++` | *(无需安装 C++ 编译器)* | `GCC 13.3` (`-std=c++17 -O3`) |
| **NVIDIA 显卡驱动** | 闭源专有分支 **`580.xx`**（严禁 `-open`） | 现有游戏/Studio 驱动 (`>= 560.xx`) | 无 NVIDIA GPU（含 Mali-G52 Panfrost） |
| **PyTorch 计算栈** | `torch 2.6.x / 2.7.x` (**强制 `+cu126`**)，计算精度 **`FP32`** | `torch >= 2.6.x` (`+cu126` 或 `+cu128`)，计算精度 **`BF16 / FP16`** | *(板端不装臃肿 PyTorch，仅做 C++ 部署)* |
| **物理仿真引擎** | `mujoco >= 3.2.x` | `mujoco >= 3.2.x`（评测用，多进程隔离） | *(板端不跑物理仿真)* |
| **推理部署引擎** | `onnxruntime-gpu` / C++ SDK `1.20.x` (`x64`) | `onnxruntime-gpu`（导出校验用） | `onnxruntime-linux-aarch64` **`1.20.x`** (ARM NEON 加速) |
| **机器人外围生态** | 可选 `Foxglove Studio` 可视化客户端 | 无 | 原生 **`ROS 2 Jazzy Jalisco`** (`arm64`) |

---

## 四、 坐标系、物理单位与数学符号唯一基准

### 1. 右手笛卡尔坐标系定义（全书严禁混用左手系）
- **世界与机械臂基座坐标系 $\{B\}$（Base / World Frame）**：原点位于 SO-100 底座第 1 旋转关节轴线与桌面交点：
  - **$+X$ 轴（红色 Red）**：水平指向机械臂**正前方**（桌面工作区方向）；
  - **$+Y$ 轴（绿色 Green）**：水平指向机械臂**正左方**；
  - **$+Z$ 轴（蓝色 Blue）**：垂直桌面**竖直向上**（重力加速度向量 $\mathbf{g} = [0, 0, -9.81]^T\ \text{m/s}^2$）。
- **末端夹爪坐标系 $\{E\}$（End-Effector Frame）**：原点位于两指夹爪闭合中心（TCP, Tool Center Point），$+Z_E$ 沿夹爪指尖指向抓取前方。
- **相机光学坐标系 $\{C_{\text{cv}}\}$ vs. MuJoCo 渲染相机系 $\{C_{\text{gl}}\}$（高频踩坑点！）**：
  - **标准计算机视觉针孔系 $\{C_{\text{cv}}\}$（本书第 6 章公式基准）**：原点在光心，$+Z$ 沿光轴**指向被拍物体前方**，$+X$ 指向图像画面右方，$+Y$ 指向图像画面下方（像素原点在左上角）；
  - **MuJoCo 内置相机系 $\{C_{\text{gl}}\}$（OpenGL 惯例）**：相机朝向自身的 **$-Z$ 轴**，$+X$ 朝右，$+Y$ 朝画面上方！
  - **固定转换矩阵**：在代码中由相机位姿矩阵计算世界射线时，统一乘以常量翻转矩阵 $R_{\text{gl}\leftarrow\text{cv}} = \text{diag}(1, -1, -1)$（详见 `companion_src/common/se3.py`），绝不允许手凑负号！

### 2. 物理量纲与四元数分量顺序铁律
- **全面采用国际单位制（SI）**：
  - 长度/坐标：**米（$\text{m}$）**（例如桌面方块位于 $x = 0.22\ \text{m}$，切勿混入毫米 $\text{mm}$）；
  - 角度/关节位置：**弧度（$\text{rad}$）**（范围 $[-\pi, \pi]$；仅在 `STS3215` 串口底层驱动 `hal_sts3215_serial.hpp` 内部将弧度与 `0 ~ 4095` 步进刻度互相转换）；
  - 时间：**秒（$\text{s}$）**；角速度：**$\text{rad/s}$**；力：**牛顿（$\text{N}$）**；力矩：**牛·米（$\text{N}\cdot\text{m}$）**。
- **单位四元数顺序锁定为 `(w, x, y, z)`（标量在前 Scalar-First）**：
  - 全书正文公式、NumPy `common/se3.py`、C++17 `se3_math.hpp` 与 `MuJoCo` 原生 `xquat` **100% 统一使用 $\mathbf{q} = (w, x, y, z)$**（恒等无旋转为 $(1, 0, 0, 0)$）；
  - 唯一例外：`ROS 2` 消息 `geometry_msgs::msg::Quaternion` 采用 `(x, y, z, w)`，仅在第 16.8 节 `embodied_ros2_bridge.cpp` 边界处显式转换。

### 3. 全书核心数学符号速查表

| 符号 | 维度 / 类型 | 物理与算法含义 |
| :--- | :--- | :--- |
| $n$ | 标量（SO-100 中转动关节 $n=5$ + 夹爪 $1$，总控自由度 $6$） | 机械臂受控自由度数量 |
| $\mathbf{q}, \dot{\mathbf{q}}, \ddot{\mathbf{q}}$ | $\mathbb{R}^n$ 列向量 | 关节位置（$\text{rad}$）、关节角速度（$\text{rad/s}$）、关节角加速度（$\text{rad/s}^2$） |
| $\boldsymbol{\tau}$ | $\mathbb{R}^n$ 列向量 | 关节驱动力矩（$\text{N}\cdot\text{m}$） |
| $R \in SO(3)$ | $\mathbb{R}^{3\times 3}$ 正交矩阵 | 三维旋转矩阵，满足 $R^T R = I_3, \det(R) = +1$ |
| $T \in SE(3)$ | $\mathbb{R}^{4\times 4}$ 齐次矩阵 | 刚体齐次变换矩阵 $T = \begin{bmatrix} R & \mathbf{p} \\ \mathbf{0}^T & 1 \end{bmatrix}$，其中 $\mathbf{p} \in \mathbb{R}^3$ 为平移向量 |
| $[\boldsymbol{\omega}]_\times$ | $\mathbb{R}^{3\times 3}$ 反对称矩阵 | 三维向量 $\boldsymbol{\omega}$ 的叉乘算子矩阵，满足 $[\boldsymbol{\omega}]_\times \mathbf{v} = \boldsymbol{\omega} \times \mathbf{v}$ |
| $J(\mathbf{q})$ | $\mathbb{R}^{6\times n}$（或位置雅可比 $\mathbb{R}^{3\times n}$） | 几何雅可比矩阵，满足末端旋量速度 $\mathcal{V} = [\boldsymbol{\omega}^T, \mathbf{v}^T]^T = J(\mathbf{q})\dot{\mathbf{q}}$ |
| $M(\mathbf{q}), C(\mathbf{q},\dot{\mathbf{q}}), G(\mathbf{q})$ | $\mathbb{R}^{n\times n}, \mathbb{R}^{n\times n}, \mathbb{R}^n$ | 刚体动力学惯性质量矩阵（对称正定）、科里奥利/离心力项、重力力矩向量 |
| $K$ | $\mathbb{R}^{3\times 3}$ 上三角矩阵 | 针孔相机内参矩阵 $\begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$ |
| $\mathbf{o}_t, \mathbf{s}_t, \mathbf{a}_t$ | 张量 / 向量 | 离散时刻 $t$ 的多模态观测（图像+本体感知）、真实环境状态、执行动作指令 |
| $\mathbf{A}_{t} = \mathbf{a}_{t:t+H}$ | $\mathbb{R}^{H \times d_a}$ 矩阵 | 动作块（Action Chunk）：在时刻 $t$ 一次性预测的未来 $H$ 步连续动作序列 |
| $\pi_\theta(\mathbf{a} \mid \mathbf{o})$ | 参数化条件分布 / 映射 | 参数为 $\theta$ 的具身控制策略神经网络 |

---

## 五、 四条绝对不可逾越的软硬件安全红线

1. **【强弱电隔离防击穿主板红线】**：6 轴 `STS3215` 舵机（7.4V/12V）或 CAN 无刷电机在满载堵转时峰值电流高达 **`10A ~ 15A`**，且急停减速会产生高于母线电压的**再生反电动势尖峰**！**严禁**从 RK3568 开发板或拯救者笔记本的 USB 口 / `40-Pin` 排针取电驱动电机；**严禁**将串口舵机转接板的 `12V/7.4V` 动力正极与 USB `5V` 连通（接线前必须拔除转接板上的电源跨接帽，并用万用表蜂鸣档确认动力 `VCC` 与 USB `5V` 完全断路，仅保留 `GND` 共地与 `TX/RX` 信号通信，强烈建议串接百元内 ADuM3160 USB 数字隔离器）！
2. **【Windows 11 主力机零污染隔离红线】**：在您的 `i5-13600KF + RTX 4060` Windows 11 主机上运行训练沙盒时，**严禁**开启 WSL2 / Hyper-V 虚拟化底座（保护原生游戏帧率与反作弊兼容性），**严禁**安装系统级 NVIDIA CUDA Toolkit MSI 安装包或修改系统全局 `PATH` 注册表。所有命令必须通过 `D:\embodied_gpu_sandbox\` 局部环境变量脚本引导执行。
3. **【神经网络上真机“防鞭击”限速与反归一化红线】**：任何神经网络（PPO / ACT / Diffusion Policy / SmolVLA）训练时输出均为 `[-1, 1]` 或零均值单位方差的**归一化数值**。在真机部署前，**必须首先在空载或 HIL 模式下校验 `normalizer_stats.json` 反归一化区间一致**，且 C++17 `500Hz` 控制环必须全程开启 **`SafetyGuard` 单步最大角速度斜率限制器（默认首次联调上限设为 `1.0 rad/s`，即每 `2ms` 单步位置跳变不超过 `0.002 rad`）**，彻底杜绝异常输出导致机械臂像铁鞭一样猛甩撞机伤人！
4. **【物理常闭急停触手可及红线】**：首次在物理真机上运行任何闭环控制程序时，操作者**身体与面部必须处于机械臂最大臂展半径（SO-100 约 `0.45m`）之外**，左手必须全程按在**物理动力电源硬开关**或连接至 RK3568 GPIO 的**常闭型（NC）蘑菇头急停按钮**上；一旦听见舵机发出高频堵转啸叫或轨迹偏离预期，必须在 0.5 秒内拍下断电急停，严禁伸手去硬掰正在通电力控的机械臂！
