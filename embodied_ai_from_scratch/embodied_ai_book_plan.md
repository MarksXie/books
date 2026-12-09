# 《从零构建具身智能：从刚体变换到 VLA 真机部署全栈实战指南》完整编写方案（v3 · 深度自检修订版）

> 状态：**待您审批**。批准后将一次性连续完成全书正文、SVG 矢量配图、完整 C++17/Python 源码工程及自动化质检，中途不打断等待逐章审阅，完成后统一提交最终成果与质检报告。

---

## 一、v2 方案深度审查与 8 项关键修正摘要

经对 v2 方案做工程沙盘推演、联网版本核实与本机工具链探测，已修正以下 **8 处隐患**：

1. **消除 MJCF 外部二进制 `.stl` 缺失报错隐患**：`models/so100_tabletop.xml` 改为**100% 自包含零外部网格依赖的几何原语模型**（连杆尺寸、6 轴旋转方向、关节限位、STS3215 力矩上限、腕部+全局双相机、红蓝方块均与真实 SO-100 对齐，克隆即跑零报错），另附 `fetch_menagerie_meshes.py` 供按需下载官方高精 STL 外观网格。
2. **修复 `GTX 1060` 与 `RTX 4060` 共用 PyTorch 源冲突 + 锁定 `Python 3.12`**：经核实，PyTorch `2.8+` 默认 `cu128` 已彻底移除 `sm_61`（GTX 1060）内核；且过高 Python 版本（如 3.14）易缺预编译 wheel。方案明确通过 `uv venv --python 3.12` 锁定解释器版本，Y7000 显式指定 `--index-url https://download.pytorch.org/whl/cu126`（保留完整 `sm_61` 支持），Win11 沙盒由独立脚本配置 `cu126/cu128`，互不锁死。
3. **敲定第 14 章 VLA 具体模型为 `SmolVLA (450M)` 并补齐 `Flow Matching`（流匹配）推导**：彻底去除“生成时再选定模型”的含糊表述，明确采用 HuggingFace LeRobot 原生面向 SO-100 设计的 **`SmolVLA`（`lerobot/smolvla_base`，450M 参数，推理显存仅 `~0.9GB`）**——单卡 `RTX 4060 8GB` 可丝滑微调，甚至 `GTX 1060 6GB` 也能跑本地推理；同步补入 **Flow Matching 速度场 ODE 积分**数学推导、自包含 `mini_vla_flow.py` 实现，以及 **8GB 显存下“MuJoCo 渲染进程与 CUDA 推理进程多进程隔离防 OOM”** 实战技巧。
4. **补全目录树精确文件名与遗漏代码目录**：补齐 v2 目录树中漏列的 `ch01_setup/`、`ch15_hardware/`，并将 16 章 + 附录的完整中文文件名逐一列出，确保零路径歧义。
5. **解除 `deploy_cpp/` 的第三方交叉编译依赖地狱**：移除 `yaml-cpp` 外部依赖（内置 80 行零依赖配置解析器）；将核心双环调度、无锁环形缓冲、样条插值、安全限速器与协议编解码解耦为**纯标准 C++17 零外部依赖核心层**（可直接用 `g++ -std=c++17` 秒级编译跑通单元测试），外围 `ONNX Runtime` 与 `libgpiod` 通过 `CMake` 开关及 `fetch_ort.sh`（一键拉取 `x64` / `aarch64` 官方预编译库）接入。
6. **将“盲目并行写正文”改为“代码与接口先行（Code-First）”流水线**：先完成并测试通过 `common/`、`models/` 与各章配套源码、锁定函数签名与数学符号表，再撰写引用这些真实源码的正文，杜绝前后章节函数名对不上号或文风割裂。
7. **新增全书自动化质检与合集脚本 `tools/verify_and_bundle.py`**：自动校验每章字符数（强制 $\ge 10,000$ 字符）、全库扫描禁绝 `TODO`/`FIXME`/省略号占位、检查所有 Markdown 图片与源码相对链接零死链，并可一键导出单文件全书合集供全文检索。
8. **明确本机真实编译验证边界**：利用本机已安装的 `g++` / `clang++` 与 `uv`（在临时隔离目录校验后即彻底清理，100% 不污染当前 Windows 11 系统），对全部 C++17 核心模块与单元测试执行真实编译运行验证，对全部 Python 算法与 MJCF 模型执行真实语法与加载验证。

---

## 二、项目定位与三机协同拓扑

| 项目 | 确定基准 |
| :--- | :--- |
| 目标路径 | `c:/Users/xqp17/Documents/books/embodied_ai_from_scratch/` |
| 目标读者 | 本科理工数学（微积分 / 线代 / 概率统计）+ C/C++ + Python；零 AI / 机器人算法基础 |
| 规模与深度 | 16 章 + 附录，单章 **10,000～13,000 字符**，全书总计 **16 万～19 万字符** |
| 单章五步体例 | ① 物理与工程直觉引入 → ② 本科数学白盒推导 → ③ 公式与代码逐行映射 → ④ 仿真 / HIL / 真机实操闭环 → ⑤ 工业避坑与安全红线（附小结与微练习） |
| 双轨视觉配图 | 内置 `Mermaid` 流程/时序图 + `assets/images/chXX_*.svg` 现代极简扁平科普风矢量几何/架构图（共 22 幅 SVG） |
| 主线硬件基准 | SO-100 六自由度桌面机械臂 + 飞特 `STS3215` 总线舵机 + 免驱 UVC USB 双相机（腕部 + 全局）；对照拆解工业 CAN 总线 MIT 力控电机协议 |

```mermaid
flowchart LR
    WIN["[Win11-GPU-Sandbox]>\ni5-13600KF + RTX 4060 8GB\nuv 单文件夹零污染绿色沙盒"] -->|"局域网传输\nHDF5 数据集 / .onnx 权重\n或远程 VLA 推理"| HOST["[Host-Ubuntu]$\n拯救者 Y7000 (Ubuntu 26.04)\nGTX 1060 6GB (580驱动 + cu126)"]
    HOST -->|"千兆网线直连\n192.168.10.1 ↔ 192.168.10.100"| BOARD["[Board-RK3568]$\nKickPi K1 Mini (ARM64)\n主线 Linux 6.12 PREEMPT_RT\nUbuntu 24.04.5 LTS"]
    BOARD <-->|"无物理臂阶段:\nHILBridge 千兆网驱动 MuJoCo\n或 pty 虚拟串口回环"| HOST
    BOARD <-->|"购入硬件后零代码改动切换:\nSTS3215Serial / SocketCAN\n+ GPIO 常闭物理急停"| ARM["SO-100 物理机械臂\n(独立 7.4V/12V 动力供电隔离)"]
```

---

## 三、精确到文件级的工程目录树

```text
embodied_ai_from_scratch/
├── README.md                                  # 全书架构全景、学习路线、三机拓扑、进度与字数看板
├── CONVENTIONS.md                             # 终端提示符、右手坐标系与符号表、版本锁定表、四条软硬件安全红线
├── GLOSSARY.md                                # 120+ 条具身智能核心术语中英对照与程序员白话解释
├── REFERENCES.md                              # 分章顶会经典论文（PPO/ACT/DP/SmolVLA/π0）精读导引库
├── assets/
│   └── images/                                # 22 幅手绘纯矢量高清原理图（文件名见第四节）
├── chapters/
│   ├── 01_第1章_具身智能全景与三机零污染开发环境搭建.md
│   ├── 02_第2章_三维空间刚体变换_旋转矩阵与四元数与SE3.md
│   ├── 03_第3章_正运动学与雅可比矩阵与数值逆运动学解算.md
│   ├── 04_第4章_刚体动力学与重力补偿与笛卡尔阻抗柔顺力控.md
│   ├── 05_第5章_平滑轨迹规划与传感器滤波与离散PID闭环控制.md
│   ├── 06_第6章_针孔相机几何与手眼标定与RRT避障运动规划.md
│   ├── 07_第7章_零黑盒手搓神经网络_计算图反向传播与C++前向推理.md
│   ├── 08_第8章_视觉卷积网络ResNet与PyTorch多卡异构精度工程.md
│   ├── 09_第9章_Transformer自注意力机制与序列动作表征地基.md
│   ├── 10_第10章_强化学习数学地基_从马尔可夫决策过程到策略梯度.md
│   ├── 11_第11章_近端策略优化PPO与Sim2Real域随机化迁移实战.md
│   ├── 12_第12章_模仿学习基石_脚本专家自动采数与行为克隆与ACT动作分块.md
│   ├── 13_第13章_生成式扩散策略Diffusion_Policy与定量评测排错体系.md
│   ├── 14_第14章_视觉语言动作模型SmolVLA_流匹配与LoRA微调及快慢双系统.md
│   ├── 15_第15章_真机硬件工程_强弱电隔离与电机协议拆解与RK3568实时内核补丁.md
│   ├── 16_第16章_工业级C++17无锁双环实时部署引擎与HIL联调及ROS2封装.md
│   └── 99_附录_矩阵微积分速查与跨平台常见报错排障字典.md
└── companion_src/
    ├── README.md                              # 各主机环境初始化命令（Y7000 cu126 / Win11 沙盒 / RK3568）与运行索引
    ├── pyproject.toml                         # Python 3.12 项目配置（核心纯科学计算与 MuJoCo 依赖）
    ├── models/
    │   ├── so100_tabletop.xml                 # 100% 自包含几何原语版 SO-100 + 双相机 + 红蓝方块桌面场景
    │   └── fetch_menagerie_meshes.py          # 可选拉取官方 SO-ARM100 STL 外观网格辅助脚本
    ├── common/
    │   ├── __init__.py
    │   ├── se3.py                             # 全书统一 SO(3)/SE(3) 变换与四元数工具库
    │   ├── kinematics.py                      # SO-100 PoE 正运动学、空间/体雅可比与 DLS 逆运动学库
    │   ├── normalizer.py                      # 状态/动作 MinMax 与 Gaussian 归一化及防翻车反归一化器（支持导出 JSON 供 C++ 读取）
    │   └── mujoco_env.py                      # SO-100 桌面操作统一仿真封装（支持无头离屏渲染双视角 RGB）
    ├── ch01_setup/
    │   ├── check_env.py                       # Python/MuJoCo/CUDA 架构(sm_61 vs sm_89)与精度自适应全面体检
    │   ├── hello_mujoco.py                    # 首次加载 SO-100 关节正弦摆动与相机离屏抓拍验证
    │   └── win11_sandbox_setup.ps1            # Win11 零污染单文件夹绿色 GPU 训练沙盒一键创建/卸载说明脚本
    ├── ch02_transforms/
    │   ├── transforms_demo.py                 # 旋转矩阵、欧拉角万向锁复现与四元数 Slerp 插值对比
    │   ├── se3_math.hpp                       # C++17 纯头文件版三维空间刚体变换库
    │   └── test_se3_math.cpp                  # Python vs C++17 变换精度一致性单元测试
    ├── ch03_kinematics/
    │   ├── fk_poe_verify.py                   # PoE 正运动学手写实现与 MuJoCo 内置 xpos/xmat 误差校验
    │   ├── ik_circle_drawer.py                # 阻尼最小二乘（DLS）避奇异数值 IK 驱动末端空间画圆
    │   └── kinematics_cpp.cpp                 # C++17 高速正逆运动学解算器实现（实测微秒级耗时）
    ├── ch04_dynamics/
    │   ├── two_link_lagrangian.py             # 两连杆拉格朗日动力学方程手写推导与数值积分校验
    │   ├── gravity_compensation.py            # SO-100 重力补偿“零重力悬浮拖动”仿真实验
    │   └── cartesian_impedance.py             # 末端三维虚拟弹簧阻尼器（柔顺接触桌面防堵转演示）
    ├── ch05_control/
    │   ├── trajectory_planner.py              # 梯形速度曲线与五次多项式平滑轨迹生成器（位置/速度/加速度连续）
    │   ├── kalman_and_lpf.py                  # 含噪编码器位置微分测速：低通滤波 vs 一维稳态卡尔曼滤波
    │   ├── discrete_pid.hpp                   # C++17 工业级抗积分饱和 + 微分先行离散 PID 控制器
    │   └── pid_tuning_mujoco.py               # 500Hz 控制周期下不同 Kp/Ki/Kd 阶跃响应对比实验
    ├── ch06_vision_geometry/
    │   ├── pinhole_backproject.py             # 相机内外参像素反投影：从 2D 图像质心解算桌面方块 3D 坐标
    │   ├── hand_eye_ax_xb.py                  # 眼在手上 / 眼在手外 AX=XB 线性最小二乘手眼标定求解器
    │   ├── rrt_connect_6d.py                  # 6 维关节空间碰撞检测与 RRT-Connect 避障路径规划+捷径平滑
    │   └── classical_pick_place.py            # 传统全栈基线：视觉定位 → 手眼转换 → RRT 避障 → 抓起方块入盒
    ├── ch07_nn_scratch/
    │   ├── tiny_autograd.py                   # 纯 NumPy 200 行计算图自动求导引擎（支持矩阵乘/ReLU/MSE）
    │   ├── mlp_ik_approximator.py             # 用手搓 MLP 拟合机械臂逆运动学映射
    │   └── mlp_forward_eigenfree.cpp          # 零第三方库纯 C++17 MLP 矩阵前向推理实现
    ├── ch08_cnn_pytorch/
    │   ├── amp_device_manager.py              # 自动识别 RTX 4060(BF16) / GTX 1060(FP32) / CPU 的训练上下文管理器
    │   └── visual_pose_cnn.py                 # 手写残差块 ResNet 从仿真 RGB 图像直接回归方块三维坐标
    ├── ch09_transformer/
    │   ├── mini_transformer.py                # 从零手写缩放点积注意力、多头注意力、正弦位置编码与 ViT 图像切块
    │   └── seq_trajectory_pred.py             # 基于历史观测序列预测未来多步关节轨迹块实验
    ├── ch10_rl_basics/
    │   ├── gridworld_bellman.py               # 贝尔曼最优方程价值迭代可视化求解器
    │   └── reinforce_pendulum.py              # 策略梯度定理 REINFORCE + 基线减方差手写实现
    ├── ch11_ppo/
    │   ├── so100_reach_env.py                 # 含域随机化（质量/摩擦/延迟/观测噪声）的 SO-100 强化学习环境
    │   ├── ppo_agent.py                       # 完整 Actor-Critic + GAE + Clipped Surrogate PPO 实现
    │   ├── train_and_eval_ppo.py              # 训练机械臂末端精准触达随机目标点并绘制回报曲线
    │   └── export_verify_onnx.py              # 导出动态/静态轴 ONNX 模型并校验 PyTorch 与 ORT 误差 < 1e-5
    ├── ch12_imitation/
    │   ├── scripted_expert_collector.py       # MuJoCo 确定性专家状态机：自动采集双视角 RGB + 6 轴抓取 HDF5 数据集
    │   ├── keyboard_teleop_mujoco.py          # 键盘末端增量 IK 遥操作采集器
    │   ├── act_cvae_policy.py                 # ACT（CVAE + Transformer 编码解码器 + 时间指数加权集成）完整模型
    │   └── train_bc_and_act.py                # 行为克隆（BC）复合误差对比实验与 ACT 完整训练管线
    ├── ch13_diffusion/
    │   ├── ddpm_ddim_scheduler.py             # 前向余弦/线性加噪与 DDPM 100步 / DDIM 10步快速反向去噪调度器推导实现
    │   ├── diffusion_policy_unet1d.py         # 条件 1D 时序卷积 U-Net（FiLM 视觉特征调制）扩散策略网络
    │   └── train_diffusion_policy.py          # Diffusion Policy 训练、ONNX 单步去噪头导出与闭环推理
    ├── ch14_vla/
    │   ├── lora_linear.py                     # 低秩自适应 LoRA 层白盒手写实现、合并权重（Merge）与显存占用核算器
    │   ├── mini_vla_flow.py                   # 自包含教学版 VLA（视觉切块 + 语言指令嵌入 + Flow Matching 连续动作头）
    │   ├── smolvla_finetune_guide.py          # 对接 HuggingFace LeRobot SmolVLA (450M) 在 8GB 显存上的微调与进程隔离评测脚本
    │   └── dual_system_planner.py             # System 2（高层任务状态机拆解与失败重规划）+ System 1（高频动作执行）协同演示
    ├── ch15_hardware/
    │   ├── sts3215_protocol.py                # 飞特 STS3215 串口总线舵机指令包/应答包、校验和与 SyncWrite 同步写字节级实现
    │   ├── can_mit_codec.py                   # 工业 CAN 电机 MIT 模式（位置16bit/速度12bit/Kp12bit/Kd12bit/力矩12bit）编解码器
    │   ├── zero_calibration.py                # 真机机械臂中位校准、旋转极性对齐与 joint_calib.json 生成工具
    │   └── real_teleop_recorder.py            # 主从双臂遥操作 + 双 UVC 相机硬件帧同步采集器（锁定手动曝光防闪烁）
    ├── tools/
    │   ├── virtual_servo_loopback.py          # Linux pty 伪终端虚拟 STS3215 舵机群（带一阶惯性响应与电流模拟，无真机可测串口协议）
    │   ├── hil_mujoco_server.py               # 运行在 Y7000 上的 HIL 硬件在环物理仿真服务端（UDP 收电机指令、发双路图像与关节状态）
    │   ├── benchmark_evaluator.py             # 多随机种子抓取成功率（Success Rate）、轨迹平滑度（Jerk）与推理延迟定量评测器
    │   └── verify_and_bundle.py               # 全书字数统计、零 TODO 扫描、死链检查与单文件全书 Markdown 合集打包工具
    ├── board/
    │   ├── rk3568_embodied_robot_linux612.fragment # 衔接上一本书的主线 Linux 6.12 内核增量配置（uvcvideo/串口/CAN/PREEMPT_RT）
    │   ├── 99-embodied-robot.rules            # 固定主臂、从臂与腕部/全局相机设备路径的 udev 规则
    │   ├── check_rk3568_ready.sh              # RK3568 板端内核实时抢占状态、相机、串口、网络延迟一键体检脚本
    │   └── rt_jitter_benchmark.cpp            # 基于 clock_nanosleep(TIMER_ABSTIME) 的 500Hz 控制环调度抖动直方图实测工具
    └── deploy_cpp/
        ├── CMakeLists.txt                     # 支持原生 x86_64、aarch64 交叉编译及零外部依赖单元测试模式
        ├── build_standalone_tests.sh          # 无需 CMake 亦可直接用 g++/aarch64-linux-gnu-g++ 编译核心测试的极简脚本
        ├── fetch_ort.sh                       # 自动下载官方预编译 onnxruntime-linux-x64 / aarch64 C++ SDK 脚本
        ├── toolchain/
        │   └── aarch64-linux-gnu.cmake        # Ubuntu 26.04 -> RK3568 Ubuntu 24.04.5 交叉编译工具链定义
        ├── config/
        │   └── robot_so100.cfg                # 零依赖键值配置文件（6 轴软限位、最大角速度斜率、看门狗超时、IP/串口号、归一化参数）
        ├── include/embodied/
        │   ├── types.hpp                      # 固定维度关节状态、动作块（ActionChunk）、时间戳与错误码定义
        │   ├── spsc_ring_buffer.hpp           # 基于 C++17 std::atomic acquire/release 内存序的无锁单生产者单消费者环形队列
        │   ├── config_parser.hpp              # 零第三方库轻量配置文件与归一化 JSON 数组解析器
        │   ├── interpolator.hpp               # 动作块线性/三次样条时间对齐插值与跨块平滑融合器
        │   ├── safety_guard.hpp               # 三重安全护栏：软限位钳位、Slew-Rate 防鞭击角速度斜率限制、堵转/跟随误差超限熔断
        │   ├── estop_monitor.hpp              # 常闭型物理急停开关（Linux libgpiod v2/v1 兼容）+ 终端非阻塞键盘急停监听器
        │   ├── hal_interface.hpp              # 统一硬件抽象层纯虚接口 IHardwareBackend
        │   ├── hal_hil_udp.hpp                # 后端 1：千兆网 UDP 对接 Y7000 MuJoCo 硬件在环（HIL）后端
        │   ├── hal_sts3215_serial.hpp         # 后端 2：POSIX termios 1Mbps 低延迟串口舵机后端（无缝通吃 pty 虚拟串口与物理真机）
        │   ├── hal_socketcan_mit.hpp          # 后端 3：Linux SocketCAN 工业力控电机 MIT 协议后端
        │   └── policy_runner.hpp              # 策略推理接口（支持 ONNX Runtime C++ 后端 + 纯 C++ 内置轻量 MLP 回退测试后端）
        ├── src/
        │   ├── main_edge_closedloop.cpp       # 部署模式一：RK3568 端侧独立感知-ONNX推理(30Hz)-实时控制(500Hz)双线程主程序
        │   └── main_cerebellum_daemon.cpp     # 部署模式二：大小脑异构协同 RK3568 实时小脑守护进程（收上位机 UDP ActionChunk + 500Hz 插值与断网急停）
        ├── tests/
        │   └── test_core_engine.cpp           # C++17 核心套件自检测试（验证无锁队列并发、插值连续性、防鞭击限速钳位、STS3215/MIT 字节帧编解码）
        └── ros2_wrapper/
            ├── package.xml                    # ROS 2 Jazzy 标准包描述
            ├── CMakeLists.txt                 # colcon 构建脚本
            └── src/embodied_ros2_bridge.cpp   # 旁路状态发布（JointState/诊断波形供 Foxglove/RViz2 观察）与高层任务指令订阅节点
```

---

## 四、16 章精确大纲与配套 SVG 图表规划

### 第零部分：全景认知与三机零污染环境基建
- **第 1 章：具身智能全景与三机零污染开发环境搭建**
  - *核心小节*：1.1 具身智能闭环本质（为何 ChatGPT 不会叠衣服：物理接触、部分可观测、延迟与不可逆性）｜1.2 全书从古典控制到 VLA 的技术演进树｜1.3 拯救者 Y7000 (`Ubuntu 26.04`) 环境基建：Pascal `GTX 1060` 锁定 580 闭源驱动（严禁 `nvidia-open`）、`uv` + `Python 3.12` + `PyTorch cu126` 部署｜1.4 `MuJoCo` 物理引擎初探：解剖自包含 `so100_tabletop.xml`（Body 树、Joint 轴、Actuator 增益与双相机）｜1.5 `Windows 11 (RTX 4060)` 零污染单文件夹绿色训练沙盒搭建与一键无痕删除验证｜1.6 与 `KickPi K1 Mini (RK3568)` 千兆有线直连（`192.168.10.1 ↔ .100`）及三机协同联调自检。
  - *SVG 配图*：`ch01_embodied_closed_loop.svg`、`ch01_three_machine_architecture.svg`

### 第一部分：物理、力控与传统机器人地基
- **第 2 章：三维空间刚体变换 —— 旋转矩阵、四元数与 $SE(3)$**
  - *核心小节*：2.1 右手定则、刚体自由度与“点 vs 自由向量”｜2.2 旋转矩阵 $SO(3)$：从平面旋转推导三维正交矩阵（$R^T R = I, \det R = +1$ 的几何含义与左右乘口诀）｜2.3 欧拉角与万向锁（Gimbal Lock 奇异性数学证明与仿真复现）｜2.4 单位四元数：超复数直觉、罗德里格斯旋转公式、球面线性插值（Slerp）与双倍覆盖符号陷阱｜2.5 齐次变换矩阵 $SE(3)$：旋转与平移的统一矩阵乘法、快速分块求逆公式｜2.6 Python 与 C++17 双语刚体变换库逐行实现与精度对拍。
  - *SVG 配图*：`ch02_coordinate_frames_se3.svg`、`ch02_gimbal_lock_and_slerp.svg`
- **第 3 章：正运动学、雅可比矩阵与数值逆运动学解算**
  - *核心小节*：3.1 关节空间 $\mathcal{Q}$ 与笛卡尔任务空间 $\mathcal{X}$｜3.2 抛弃繁琐传统 DH 表：用更直观的旋量与指数积（PoE, Product of Exponentials）手推 SO-100 6 轴正运动学并与 `MuJoCo` 零误差对拍｜3.3 雅可比矩阵 $J(q)$：多元微积分全微分如何把关节角速度映射为末端六维旋量速度、奇异位形（秩亏损）的物理灾难｜3.4 数值逆运动学（IK）：从牛顿-拉夫逊法到阻尼最小二乘（Levenberg-Marquardt / DLS，$\Delta q = J^T(JJ^T + \lambda^2 I)^{-1} e$）推导与关节限位投影｜3.5 实战：驱动 SO-100 末端在三维空间精准画圆。
  - *SVG 配图*：`ch03_so100_kinematic_chain.svg`、`ch03_jacobian_dls_ik.svg`
- **第 4 章：刚体动力学、重力补偿与笛卡尔阻抗柔顺力控**
  - *核心小节*：4.1 为什么纯位置控制抓鸡蛋必碎、擦桌子必堵转？｜4.2 从本科拉格朗日力学（动能减势能 $L = T - V$）白盒推导二连杆机器人动力学方程 $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) = \tau$｜4.3 站在物理引擎肩上：用 `MuJoCo` `qfrc_bias` 实时解算 6 轴重力与科氏力｜4.4 重力补偿实战：实现主从遥操作主臂“松手任意位置失重悬浮”｜4.5 虚功原理证明静力学对偶公式 $\tau = J^T(q) F$ 与笛卡尔空间阻抗控制（把坚硬机械臂变成三维虚拟弹簧阻尼器）｜4.6 彻底看懂工业 CAN 电机 MIT 力控协议五参数公式的每一项物理渊源。
  - *SVG 配图*：`ch04_dynamics_and_impedance.svg`
- **第 5 章：平滑轨迹规划、传感器滤波与离散 PID 闭环控制**
  - *核心小节*：5.1 阶跃指令的危害：无限大理论加速度激发的机械谐振与齿轮打齿｜5.2 梯形速度曲线与五次多项式插值（6 个边界条件线性方程组求位置/速度/加速度三阶平滑轨迹）｜5.3 编码器差分测速噪声灾难：一阶数字低通滤波（LPF）相位滞后分析与一维稳态卡尔曼滤波白盒推导｜5.4 连续 PID 到离散增量式/位置式 PID：积分饱和（Windup）成因与抗饱和钳位、微分冲击与微分先行｜5.5 为什么工业底层控制环定在 `500Hz ~ 1000Hz`？采样周期与闭环稳定裕度的定量实验。
  - *SVG 配图*：`ch05_quintic_trajectory_and_pid.svg`
- **第 6 章：针孔相机几何、手眼标定与 RRT 避障运动规划**
  - *核心小节*：6.1 针孔成像透视投影推导：内参矩阵 $K$、焦距像素换算与径向/切向畸变｜6.2 2D 像素回推 3D 世界：已知桌面高度的单目射线平面求交与 RGB-D 深度反投影｜6.3 手眼标定（Hand-Eye Calibration）：眼在手外（Eye-to-Hand）与眼在手上（Eye-in-Hand）坐标变换链推导及 $AX = XB$ 求解｜6.4 6 维构型空间（C-Space）障碍物映射与 RRT-Connect 双树快速随机扩展树避障算法 + 路径剪枝平滑｜6.5 第一部分大综合基线：不靠一行神经网络，在 `MuJoCo` 中实现“相机看方块 → 手眼定位 → 绕开挡板 → 稳稳抓起入盒”。
  - *SVG 配图*：`ch06_pinhole_and_hand_eye.svg`、`ch06_rrt_connect_cspace.svg`

### 第二部分：零基础程序员的深度学习白盒地基
- **第 7 章：零黑盒手搓神经网络 —— 计算图反向传播与 C++ 前向推理**
  - *核心小节*：7.1 把神经网络剥去神话外衣：不过是嵌套的可微矩阵函数拟合器｜7.2 多元微积分链式法则与雅可比矩阵转置：一页纸推透全连接层（MLP）与 ReLU/MSE 的矩阵反向传播梯度公式｜7.3 纯 `NumPy` 200 行手写动态计算图自动求导引擎 `tiny_autograd`｜7.4 用手搓神经网络直接学习机械臂逆运动学映射（及多解平均陷阱初探）｜7.5 零第三方库纯 `C++17` 手写矩阵前向推理引擎并与 Python 权重二进制互通｜7.6 梯度消失/爆炸、He/Xavier 初始化与 Adam 优化器动量直觉。
  - *SVG 配图*：`ch07_computational_graph_backprop.svg`
- **第 8 章：视觉卷积网络 ResNet 与 PyTorch 多卡异构精度工程**
  - *核心小节*：8.1 为什么全连接层处理 `640×480` 图像会参数爆炸且丢失空间平移结构？二维离散卷积与感受野推导｜8.2 深层网络退化之谜与 ResNet 残差跳跃连接（$y = F(x) + x$ 高速梯度通道数学解释）｜8.3 从手搓 `NumPy` 平滑迁移到 `PyTorch`：`Tensor` 内存步长、`Dataset/DataLoader` 异步预取与标准训练模板｜8.4 `GTX 1060 (sm_61)` vs `RTX 4060 (sm_89)` 浮点数底层解剖：`FP32`、`FP16`（动态范围溢出需 GradScaler）与 `BF16`（指数位同 FP32 免缩放）指数/尾数位对比及自适应精度代码封装｜8.5 端到端视觉感知实验：训练轻量 ResNet 直接从腕部+全局图像回归目标物位姿。
  - *SVG 配图*：`ch08_cnn_resnet_and_floats.svg`
- **第 9 章：Transformer 自注意力机制与序列动作表征地基**
  - *核心小节*：9.1 具身时序记忆需求与传统循环网络的串行瓶颈｜9.2 缩放点积注意力 $\text{Attention}(Q,K,V) = \text{softmax}(\frac{QK^T}{\sqrt{d_k}})V$：用数据库“模糊键值检索”建立直觉，用概率方差证明为何必须除以 $\sqrt{d_k}$｜9.3 多头注意力（Multi-Head）、正弦/旋转位置编码与因果掩码（Causal Mask）｜9.4 视觉如何喂给 Transformer：ViT 图像分块（Patchify）线性投影与本体关节状态 Token 拼接｜9.5 手写 `mini_transformer.py` 完成机械臂多步轨迹序列预测。
  - *SVG 配图*：`ch09_transformer_multimodal_tokens.svg`

### 第三部分：现代具身学习核心算法（RL · IL · VLA）
- **第 10 章：强化学习数学地基 —— 从马尔可夫决策过程到策略梯度**
  - *核心小节*：10.1 没有标准答案时如何向物理世界学习？MDP 五元组 $(\mathcal{S}, \mathcal{A}, P, R, \gamma)$｜10.2 折扣回报、状态价值函数 $V^\pi(s)$、动作价值函数 $Q^\pi(s,a)$ 与贝尔曼递归方程推导｜10.3 动态规划价值迭代：纯 `NumPy` 求解网格迷宫最优导航｜10.4 连续关节动作空间破局：用对数导数技巧（Log-Derivative Trick）一步步推导出策略梯度定理 $\nabla_\theta J(\theta)$ 与 REINFORCE 算法｜10.5 蒙特卡洛高方差痛点与状态价值基线（Baseline）减方差证明。
  - *SVG 配图*：`ch10_mdp_and_policy_gradient.svg`
- **第 11 章：近端策略优化 PPO 与 Sim2Real 域随机化迁移实战**
  - *核心小节*：11.1 Actor-Critic 架构与广义优势估计（GAE，偏差与方差的指数权衡 $\lambda$）｜11.2 步子太大导致策略崩溃：重要性采样比率 $r_t(\theta)$ 与 PPO Clipped 裁剪目标函数逐项白盒剖析｜11.3 构建 SO-100 强化学习环境：稠密奖励塑形（Reward Shaping）的三大经典翻车案例（刷分不干活、剧烈抽搐、卡死局部最优）与动作平滑惩罚项｜11.4 Sim2Real 跨越仿真与现实鸿沟：物理参数域随机化（质量/摩擦/阻尼）、传感器高斯噪声、通信延迟队列与电机一阶响应建模｜11.5 训练收敛诊断、静态图导出 `.onnx` 及 `ONNX Runtime` 跨框架精度一致性核验。
  - *SVG 配图*：`ch11_ppo_clip_and_sim2real.svg`
- **第 12 章：模仿学习基石 —— 脚本专家自动采数、行为克隆与 ACT 动作分块**
  - *核心小节*：12.1 为什么复杂灵巧操作首选模仿学习？｜12.2 数据源闭环：用第 6 章传统规划器构建 `MuJoCo` 脚本专家（Scripted Oracle）与键盘遥操作器，自动录制 100 条双相机 RGB + 6 轴状态动作标准 `HDF5` 数据集（对齐 `LeRobot` 数据规范）｜12.3 单步行为克隆（BC）与致命的复合误差（Compounding Error / 分布偏移）实验复现｜12.4 **ACT（Action Chunking with Transformers）** 深度拆解：为什么要一次预测未来 $K=50$ 步动作块？条件变分自编码器（CVAE 潜变量 $z$ 吸收人类演示多模态随机性，推导 KL 散度 ELBO 损失）+ 时间指数加权集成（Temporal Ensembling）平滑算法｜12.5 在 `Win11 RTX 4060` 绿色沙盒高速训练 ACT 并在仿真中达成高成功率抓取。
  - *SVG 配图*：`ch12_act_chunking_temporal_ensemble.svg`
- **第 13 章：生成式扩散策略 Diffusion Policy 与定量评测排错体系**
  - *核心小节*：13.1 多模态分叉困境：左边绕过障碍与右边绕过障碍的平均动作正好一头撞上障碍！MSE 回归的数学死穴｜13.2 扩散模型（DDPM）白盒推导：前向马尔可夫高斯加噪闭式解 $x_t = \sqrt{\bar{\alpha}_t}x_0 + \sqrt{1-\bar{\alpha}_t}\epsilon$ 与反向噪声预测网络 $\epsilon_\theta(x_t, o, t)$｜13.3 实时推理提速 10 倍：从 DDPM 100 步随机采样到 **DDIM 10 步确定性跳步采样**推导｜13.4 Diffusion Policy 条件 1D 时序 U-Net（FiLM 视觉特征仿射调制）代码实现与训练｜13.5 具身算法科学评测与**“Loss 降到 0.001 机械臂却乱甩抓不到”终极排错指南**（动作归一化/反归一化错位、RGB/BGR 通道反转、腕部/全局相机 ID 互换、旋转表示不连续、帧率节拍失步）。
  - *SVG 配图*：`ch13_multimodal_and_diffusion_policy.svg`
- **第 14 章：视觉-语言-动作模型 SmolVLA —— 流匹配、LoRA 微调与快慢双系统**
  - *核心小节*：14.1 从“单一任务专才”到“听懂自然语言指令的多任务通才”：现代 VLA 三大模块（VLM 视觉语言主干 + 本体状态投影 + 动作专家头）｜14.2 从扩散去噪进化到**流匹配（Flow Matching）**：直线最优传输路径 $x_t = (1-t)x_0 + t x_1$ 与速度场常微分方程（ODE）欧拉积分极简推导（手写 `mini_vla_flow.py` 彻底跑通机制）｜14.3 消费级 8GB 显卡算力账本：参数/梯度/AdamW 优化器状态显存公式与 **LoRA（低秩矩阵分解 $\Delta W = BA$）** 数学推导及推理零开销合并｜14.4 实战：在 `RTX 4060 8GB` 沙盒微调开源轻量标杆 **`SmolVLA`（`lerobot/smolvla_base`, 450M）** 及 8GB 显存“仿真渲染与模型推理多进程隔离防 OOM”工程方案｜14.5 **System 2（高层视觉语言子任务拆解与抓取失败检测重规划）+ System 1（底层高频动作策略）** 快慢双系统长程桌面整理实战。
  - *SVG 配图*：`ch14_smolvla_flow_matching_and_dual_system.svg`

### 第四部分：真机硬件工程、RK3568 实时部署与工业生态封装
- **第 15 章：真机硬件工程 —— 强弱电隔离、电机协议拆解与 RK3568 实时内核补丁**
  - *核心小节*：15.1 高性价比 SO-100 主从双臂真机 BOM 选型单与工具准备｜15.2 **真机防烧板第一铁律**：大电流舵机/电机动力母线（7.4V/12V 15A 峰值与再生反电动势吸收）与逻辑控制 USB 的强弱电隔离接线规范｜15.3 飞特 `STS3215` 半双工串口总线协议逐字节解剖（`0xFF 0xFF` 帧头、寄存器表、位置/速度/负载电流读取、`SyncWrite` 单帧同步控制 6 轴降低总线延迟、校验和算法）及 `pty` 虚拟舵机群回环验证｜15.4 工业无刷行星关节电机 **CAN 总线 MIT 力控协议**对照拆解（浮点数到 16/12-bit 无符号整数线性映射与解包）｜15.5 与上一本书无缝会师：为 `KickPi K1 Mini (RK3568B2)` 主线 `Linux 6.12 LTS` 合入 `uvcvideo`、全系 USB 串口、`SocketCAN` 及原生 **`CONFIG_PREEMPT_RT` 硬实时抢占内核配置**，编写 `udev` 固定端口规则｜15.6 机械臂装配零位校准（与 `MuJoCo` URDF/MJCF 正方向及弧度零点 1:1 对齐）与 UVC 相机锁定手动曝光/帧率实操｜15.7 主从双臂零延迟遥操作真机数据采集管线。
  - *SVG 配图*：`ch15_power_isolation_and_protocols.svg`
- **第 16 章：工业级 C++17 无锁双环实时部署引擎、HIL 联调与 ROS 2 封装**
  - *核心小节*：16.1 为什么 Python 单循环无法胜任工业真机控制？GIL 锁、GC 停顿与视觉推理耗时抖动分析｜16.2 工业标准异步双环架构：**30Hz 视觉策略推理线程** + **500Hz 硬实时关节插值与安全守护线程** + C++17 `std::atomic` 内存序无锁 SPSC 环形缓冲区设计｜16.3 `ONNX Runtime C++` 在 Y7000 (`x86_64`) 与 RK3568 (`aarch64` 交叉编译 + ARM NEON 加速) 的工程构建（附主线内核 CPU NEON 与瑞芯微 BSP 内核 `RKNN` NPU 量化路线客观对比）｜16.4 动作块（Action Chunk）高精度单调时钟（`CLOCK_MONOTONIC`）样条插值与跨块无缝过渡｜16.5 **生命级三重安全护栏 C++ 实现**：防神经网络异常跳变鞭击的角速度斜率限制器（Slew-Rate Limiter）、软限位与堵转过流卸力、超时看门狗及 `KickPi K1 Mini` `40-Pin GPIO`（`libgpiod`）常闭物理蘑菇头急停毫秒级断电｜16.6 `PREEMPT_RT` `SCHED_FIFO` 实时优先级绑定、CPU 亲和性隔离（`isolcpus`）与 500Hz 周期抖动微秒级实测｜16.7 **今日即可在手头三机跑通的终极验证**：切换 `HILBridge` 后端，让 `RK3568` 真板运行 C++17 双环引擎通过千兆网实时驱动 Y7000 上的 `MuJoCo` 机械臂完成视觉抓取！以及**大小脑异构协同模式**（上位机 GPU 跑重型 Diffusion/SmolVLA 经 UDP 下发动作块 + RK3568 板端 `main_cerebellum_daemon` 500Hz 插值与断网急停）｜16.8 工业外围生态打通：将原生 C++17 控制内核优雅封装为 `Ubuntu 24.04.5` 原生 **`ROS 2 Jazzy` 节点**并接入 `Foxglove` 实时三维监控。
  - *SVG 配图*：`ch16_cpp_lockfree_dualloop.svg`、`ch16_hil_and_brain_cerebellum.svg`
- **附录：矩阵微积分速查、刚体与概率常用恒等式及跨平台常见报错排障字典**

---

## 五、一次性连续交付的“代码先行（Code-First）”执行流水线

```mermaid
flowchart LR
    S0["阶段 S0: 全局基准固化\nCONVENTIONS / GLOSSARY\nREFERENCES"] --> S1["阶段 S1: 核心源码与仿真模型\nmodels/ + common/\n+ deploy_cpp/ 核心与测试"]
    S1 --> S2["阶段 S2: 分章源码实现与本地实测\nch01 ~ ch15 + tools/ + board/\n本机 g++ 与 Python 编译校验"]
    S2 --> S3["阶段 S3: 22 幅 SVG 矢量原理图\n统一现代扁平科普配色"]
    S3 --> S4["阶段 S4: 16 章 + 附录深度正文撰写\n严格锚定已通过测试的真实代码"]
    S4 --> S5["阶段 S5: 自动化全量质检与合集打包\nverify_and_bundle.py\n字数/死链/零省略号终检"]
```

1. **先锁规范与代码，再写正文**：彻底杜绝“正文里写的函数名或参数和 `companion_src/` 里对不上”的通病。所有 `companion_src/` 代码先落盘并通过本机编译器/解释器校验，正文直接引用经验证的真实源码与输出。
2. **统一视觉设计语言**：全部 22 幅 `.svg` 矢量插图延续仓库 `meta_congnition` 成熟的现代极简扁平科普风（浅白画布 `#F8FAFC`、深海理性蓝 `#1E3A5F`、琥珀高亮橙 `#E07A5F`、青灰辅助线 `#64748B`），内嵌标准矢量几何路径与清晰字号，任何 Markdown 阅读器与浏览器均可零失真渲染。

---

## 六、量化自检验收标准与诚实边界声明

| 验收维度 | 硬性指标与本机自动化检查手段 |
| :--- | :--- |
| **章节篇幅密度** | 运行 `verify_and_bundle.py` 逐章统计：第 1～16 章每章均 **$\ge 10,000$ 字符**，全书总计 **16 万～19 万字符**；低于阈值立即扩写补足推导与实操细节。 |
| **代码 100% 零省略** | 正则扫描 `companion_src/` 全部源码：严禁出现 `TODO`、`FIXME`、`NotImplementedError` 或充当占位符的 `...` / 空 `pass`。 |
| **C++17 真实编译与单测** | 使用本机已探测到的 `g++ -std=c++17 -O2 -Wall -Wextra` 真实编译 `ch02`/`ch03`/`ch05`/`ch07` C++ 示例及 `deploy_cpp/tests/test_core_engine.cpp`，**编译零错误且单元测试（无锁队列、插值、防鞭击限速、STS3215/MIT 协议帧校验）100% 运行通过**。 |
| **Python 语法与沙盒校验** | 全部 `.py` 通过 `py_compile` 语法校验；使用本机 `uv` 在临时 scratch 目录（测试完立即清理，**零残留不触碰您的 Windows 11 系统环境**）验证核心数学/运动学/自动求导/MJCF 模型加载运行通过。 |
| **SVG 与交叉链接完整性** | 校验全部 22 个 `.svg` 为合法 XML 矢量文档；校验全部章节中的图片引用与 `companion_src/` 相对路径 **100% 存在、零死链**。 |
| **未实机运行部分诚实标注** | 涉及 `Ubuntu 26.04` 驱动安装、`RK3568` 内核重编与 `PREEMPT_RT` 硬件延迟测量、物理舵机/CAN 电气通信及长时间 GPU 训练的段落，统一添加 `> [!NOTE] 实机操作提示` 说明预期终端输出与排障分支，绝不伪造实机测试日志。 |
