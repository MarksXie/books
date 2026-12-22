# 《从零构建具身智能：从刚体变换到 VLA 真机部署全栈实战指南》

> 面向具备 **本科理工数学（微积分 / 线代 / 概率论）+ C/C++ + Python** 基础、零机器人/AI 先验的软件工程师，打造一套**100% 零黑盒数学推导 → 仿真闭环验证 → 消费级 8GB/6GB GPU 训练 → RK3568 主线 Linux 6.12 硬实时 C++17 真机部署**的完整全栈工程指南。

---

## 一、 全书定位与四大部分技术全景

本书以 **SO-100 六自由度桌面机械臂 + 飞特 `STS3215` 总线舵机 + 双路免驱 UVC 相机**（并对照拆解工业 **CAN 总线 MIT 力控电机**）为贯穿主线，用超过 **24.6 万字符**深度正文、**22 幅高清纯矢量原理图**以及 **85 份可运行 Python / C++17 / Shell / MJCF 工程源码**，彻底打通具身智能从底层微分方程到现代视觉-语言-动作大模型（VLA）的任督二脉。

```mermaid
flowchart LR
    P0["第0部分: 全景与三机基建\nCh01 · MuJoCo · 零污染沙盒"] --> P1["第一部分: 古典机器人与力控地基\nCh02~06 · SE3 · PoE/IK · 阻抗\nPID · 手眼标定 · RRT避障"]
    P1 --> P2["第二部分: 零黑盒深度学习基石\nCh07~09 · 手搓Autograd · C++前向\nCoord-ResNet · 白盒Transformer"]
    P2 --> P3["第三部分: 现代具身学习算法\nCh10~14 · MDP · PPO+Sim2Real\nACT · Diffusion Policy · SmolVLA"]
    P3 --> P4["第四部分: 真机工程与边缘硬实时\nCh15~16 · 强弱电隔离 · PREEMPT_RT\nC++17无锁双环 · HIL · ROS 2 Jazzy"]
```

### 三机协同实验拓扑（零污染 + 低成本 + 工业级实时）

```mermaid
flowchart LR
    WIN["[Win11-GPU-Sandbox]>\ni5-13600KF + RTX 4060 8GB (BF16)\n单目录零污染绿色沙盒"] -->|"HDF5 / .onnx\n局域网传输"| HOST["[Host-Ubuntu]$\n拯救者 Y7000 (Ubuntu 26.04)\nGTX 1060 6GB (580闭源 + cu126 FP32)"]
    HOST <-->|"千兆网线直连\n192.168.10.1 ↔ .100\nHIL UDP 19090/19091\n大小脑 UDP 19095"| BOARD["[Board-RK3568]$\nKickPi K1 Mini (ARM64)\n主线 Linux 6.12 PREEMPT_RT\nUbuntu 24.04.5 LTS + ROS 2 Jazzy"]
    BOARD <-->|"STS3215 1Mbps 串口\nSocketCAN MIT + NC物理急停"| ARM["SO-100 物理机械臂\n(独立 12V/7.4V 动力供电隔离)"]
```

---

## 二、 必读前置基准文档

| 文档 | 核心内容与用途 |
| :--- | :--- |
| [CONVENTIONS.md](CONVENTIONS.md) | 三机终端提示符约定、SI 量纲、右手系与 `R_GL_TO_CV` 翻转、`(w,x,y,z)` 四元数基准、软硬件版本锁定矩阵及**四条生命安全红线** |
| [GLOSSARY.md](GLOSSARY.md) | 120+ 条具身智能核心术语中英对照与软件工程师白话解释 |
| [REFERENCES.md](REFERENCES.md) | 分章经典论文与工程规范精读导引库（PPO / ACT / Diffusion Policy / Flow Matching / SmolVLA / $\pi_0$） |
| [companion_src/README.md](companion_src/README.md) | 全套 Python 3.12 (`uv`) 与 C++17 (`g++` / `CMake` / `aarch64` 交叉编译) 环境搭建与一键运行索引 |

---

## 三、 全书章节目录与篇幅总览（16 章 + 附录）

| 章节 | 文件与点击阅读 | 字符数 | 核心实战产物 |
| :---: | :--- | :---: | :--- |
| **第 1 章** | [具身智能全景与三机零污染开发环境搭建](chapters/01_第1章_具身智能全景与三机零污染开发环境搭建.md) | `18,874` | `so100_tabletop.xml` 自包含 MJCF、Win11 零污染沙盒、三机体检 |
| **第 2 章** | [三维空间刚体变换：旋转矩阵、四元数与 SE(3)](chapters/02_第2章_三维空间刚体变换_旋转矩阵与四元数与SE3.md) | `18,991` | 万向锁复现、Slerp 插值、Python/C++17 `se3_math.hpp` 对拍 |
| **第 3 章** | [正运动学、雅可比矩阵与数值逆运动学解算](chapters/03_第3章_正运动学与雅可比矩阵与数值逆运动学解算.md) | `38,255` | 旋量 PoE 正运动学、几何雅可比、DLS-IK 空间画圆与微秒级 C++ 解算 |
| **第 4 章** | [刚体动力学、重力补偿与笛卡尔阻抗柔顺力控](chapters/04_第4章_刚体动力学与重力补偿与笛卡尔阻抗柔顺力控.md) | `18,244` | 拉格朗日能量守恒验证、零重力悬浮拖动、三维虚拟弹簧桌面柔顺压紧 |
| **第 5 章** | [平滑轨迹规划、传感器滤波与离散 PID 闭环控制](chapters/05_第5章_平滑轨迹规划与传感器滤波与离散PID闭环控制.md) | `12,739` | 五次多项式/梯形曲线、状态卡尔曼测速、`discrete_pid.hpp` 抗饱和实测 |
| **第 6 章** | [针孔相机几何、手眼标定与 RRT 避障运动规划](chapters/06_第6章_针孔相机几何与手眼标定与RRT避障运动规划.md) | `13,771` | 单目平面反投影、$AX=XB$ SVD 标定、RRT-Connect 翻越挡板抓起入盒基线 |
| **第 7 章** | [零黑盒手搓神经网络：计算图反向传播与 C++ 前向推理](chapters/07_第7章_零黑盒手搓神经网络_计算图反向传播与C++前向推理.md) | `10,695` | 275 行纯 NumPy `tiny_autograd`、多模态平均陷阱实验、纯 C++17 前向引擎 |
| **第 8 章** | [视觉卷积网络 ResNet 与 PyTorch 多卡异构精度工程](chapters/08_第8章_视觉卷积网络ResNet与PyTorch多卡异构精度工程.md) | `10,179` | `DevicePrecisionConfig` (`BF16/FP32` 自适应)、Coord-MiniResNet 毫米定位 |
| **第 9 章** | [Transformer 自注意力机制与序列动作表征地基](chapters/09_第9章_Transformer自注意力机制与序列动作表征地基.md) | `10,804` | 手搓 MHA/Pre-LN/ViT、并行动作块 vs 自回归定量对比 |
| **第 10 章** | [强化学习数学地基：从马尔可夫决策过程到策略梯度](chapters/10_第10章_强化学习数学地基_从马尔可夫决策过程到策略梯度.md) | `10,426` | 滑移网格世界贝尔曼迭代、纯 NumPy 连续高斯 REINFORCE + 基线减方差 |
| **第 11 章** | [近端策略优化 PPO 与 Sim2Real 域随机化迁移实战](chapters/11_第11章_近端策略优化PPO与Sim2Real域随机化迁移实战.md) | `10,459` | 域随机化 `SO100ReachEnv`、PPO+GAE 训练、ONNX 导出与 `< 1e-5` 校验 |
| **第 12 章** | [模仿学习基石：脚本专家自动采数、行为克隆与 ACT 动作分块](chapters/12_第12章_模仿学习基石_脚本专家自动采数与行为克隆与ACT动作分块.md) | `12,029` | 6 阶段专家/键盘遥操作采 HDF5、BC 复合误差复现、ACT+时间集成与 ONNX |
| **第 13 章** | [生成式扩散策略 Diffusion Policy 与定量评测排错体系](chapters/13_第13章_生成式扩散策略Diffusion_Policy与定量评测排错体系.md) | `11,215` | DDPM/DDIM 10 步加速、FiLM 1D U-Net、多随机种子定量评测与五维排错字典 |
| **第 14 章** | [视觉-语言-动作模型 SmolVLA：流匹配、LoRA 微调与快慢双系统](chapters/14_第14章_视觉语言动作模型SmolVLA_流匹配与LoRA微调及快慢双系统.md) | `11,018` | `LoRALinear` 与 8GB 显存账本、`MiniFlowVLA`、`SmolVLA` 防 OOM 多进程评测、System 2+1 抗扰重抓 |
| **第 15 章** | [真机硬件工程：强弱电隔离、电机协议拆解与 RK3568 实时内核补丁](chapters/15_第15章_真机硬件工程_强弱电隔离与电机协议拆解与RK3568实时内核补丁.md) | `12,877` | 强弱电隔离规范、`STS3215` & `CAN MIT` 编解码、主线 `Linux 6.12 PREEMPT_RT`、`pty` 虚拟舵机群 |
| **第 16 章** | [工业级 C++17 无锁双环实时部署引擎与 HIL 联调及 ROS 2 封装](chapters/16_第16章_工业级C++17无锁双环实时部署引擎与HIL联调及ROS2封装.md) | `14,557` | `SpscRingBuffer`、Hermite 融合、`SafetyGuard`、千兆网 HIL 联调、`main_cerebellum_daemon`、`ROS 2 Jazzy` |
| **附录** | [矩阵微积分速查与跨平台常见报错排障字典](chapters/99_附录_矩阵微积分速查与跨平台常见报错排障字典.md) | `11,521` | 矩阵求导表、$SO(3)/SE(3)$ 与散度恒等式、三机全栈排障字典 |
| **合计** | **全书 16 章 + 附录总计** | **`246,654`** | **85 份全透明源码 · 22 幅 SVG 矢量图 · 100% 零占位符** |

---

## 四、 配套工程快速上手与全量质检打包

1. **初始化 Python 环境并运行首个仿真验证**（详见 [companion_src/README.md](companion_src/README.md)）：
   ```bash
   [Host-Ubuntu]$ cd companion_src
   [Host-Ubuntu]$ uv venv --python 3.12 .venv && source .venv/bin/activate
   [Host-Ubuntu]$ uv pip install -e .
   [Host-Ubuntu]$ uv pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126
   [Host-Ubuntu]$ python ch01_setup/hello_mujoco.py --steps 200
   ```
2. **零依赖编译运行 C++17 核心部署引擎全套单元测试**：
   ```bash
   [Host-Ubuntu]$ cd companion_src/deploy_cpp
   [Host-Ubuntu]$ bash build_standalone_tests.sh
   ```
3. **运行全书四大维度自动化质检并一键生成便携单文件合集**：
   ```bash
   [Host-Ubuntu]$ python companion_src/tools/verify_and_bundle.py --bundle
   ```
   执行后将在仓库下生成 `dist/从零构建具身智能_全书合集.md`，自动完成全部 16 章字符规模门禁、85 份源码零占位符扫描、22 幅 SVG XML 合法性校验及全仓相对路径零死链检查。
