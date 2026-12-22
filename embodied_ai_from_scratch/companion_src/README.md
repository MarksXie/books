# 《从零构建具身智能》配套工程源码总索引（`companion_src/`）

本目录收录全书 16 章全部可独立编译、零黑盒省略的 **Python 3.12** 与 **现代 C++17** 工程源码。所有坐标系、弧度制单位与网络端口严格对齐上级目录的 [`../CONVENTIONS.md`](../CONVENTIONS.md)。

---

## 一、 三台设备快速环境初始化指南

### 1. 主力开发机：联想拯救者 Y7000（`Ubuntu 26.04 LTS` + `GTX 1060 6GB Pascal`）

```bash
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src
# 1. 使用 uv 创建锁定 Python 3.12 的纯净虚拟环境
[Host-Ubuntu]$ uv venv --python 3.12 .venv
[Host-Ubuntu]$ source .venv/bin/activate
# 2. 安装基础科学计算与 MuJoCo 仿真依赖
[Host-Ubuntu]$ uv pip install -e .
# 3. 【关键】为 Pascal (sm_61) 显卡显式安装保留 sm_61 内核的 cu126 版 PyTorch (严禁默认装 cu128!)
[Host-Ubuntu]$ uv pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126
# 4. 运行第 1 章环境与显卡精度自适应全面体检
[Host-Ubuntu]$ python ch01_setup/check_env.py
```

### 2. 零污染算力加速沙盒：台式机（`Windows 11` + `i5-13600KF` + `RTX 4060 8GB`）

不开 WSL2/Hyper-V、不装全局 CUDA、不写系统注册表，全封闭在 `D:\embodied_gpu_sandbox\` 单一文件夹内（详见 `ch01_setup/win11_sandbox_setup.ps1`）：

```powershell
[Win11-GPU-Sandbox]> powershell -ExecutionPolicy Bypass -File ch01_setup\win11_sandbox_setup.ps1
[Win11-GPU-Sandbox]> D:\embodied_gpu_sandbox\.venv\Scripts\python.exe ch01_setup\check_env.py
```

### 3. 边缘硬实时控制板：KickPi K1 Mini（`RK3568B2` + 主线 `Linux 6.12 PREEMPT_RT` + `Ubuntu 24.04.5`）

```bash
# 在拯救者 Y7000 上运行 C++17 核心引擎本地单测与 ARM64 交叉编译
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src/deploy_cpp
[Host-Ubuntu]$ bash build_standalone_tests.sh
# 一键交叉编译 ARM64 部署程序并推送至 192.168.10.100 开发板
[Host-Ubuntu]$ cmake -B build-arm64 -DCMAKE_TOOLCHAIN_FILE=toolchain/aarch64-linux-gnu.cmake
[Host-Ubuntu]$ cmake --build build-arm64 -j$(nproc)
[Host-Ubuntu]$ scp -r build-arm64/edge_closedloop build-arm64/cerebellum_daemon config/ ubuntu@192.168.10.100:~/embodied-edge/
```

---

## 二、 各目录与章节映射导航

| 目录路径 | 对应章节 | 核心功能概述 |
| :--- | :---: | :--- |
| [`models/`](models/) | 全书通用 | 100% 自包含原语版 `so100_tabletop.xml`（6 轴机械臂 + 腕部/全局双相机 + 红木块/蓝托盘/避障墙） |
| [`common/`](common/) | 全书通用 | `se3.py` 刚体变换、`kinematics.py` PoE 正逆运动学、`normalizer.py` 归一化器、`mujoco_env.py` 仿真封装 |
| [`ch01_setup/`](ch01_setup/) | 第 1 章 | 跨架构 GPU 精度体检、首次运行 MuJoCo 抓拍、Win11 零污染沙盒构建脚本 |
| [`ch02_transforms/`](ch02_transforms/) | 第 2 章 | 旋转矩阵、欧拉角万向锁复现、四元数 Slerp 插值与 C++17 `se3_math.hpp` 对拍测试 |
| [`ch03_kinematics/`](ch03_kinematics/) | 第 3 章 | PoE 正运动学与 MuJoCo 机器精度核验、阻尼最小二乘（DLS）逆运动学空间画圆及 C++17 高速 IK |
| [`ch04_dynamics/`](ch04_dynamics/) | 第 4 章 | 二连杆拉格朗日动力学推导、SO-100 零重力悬浮拖动补偿与三维笛卡尔阻抗柔顺力控 |
| [`ch05_control/`](ch05_control/) | 第 5 章 | 梯形/五次多项式轨迹规划、低通与一维卡尔曼测速滤波、C++17 抗积分饱和离散 PID |
| [`ch06_vision_geometry/`](ch06_vision_geometry/) | 第 6 章 | 针孔相机内外参反投影、$AX=XB$ 手眼标定、6D RRT-Connect 避障规划与传统视觉抓取全栈基线 |
| [`ch07_nn_scratch/`](ch07_nn_scratch/) | 第 7 章 | 200 行纯 NumPy 自动求导引擎 `tiny_autograd.py`、MLP 拟合逆运动学与零依赖 C++17 前向推理 |
| [`ch08_cnn_pytorch/`](ch08_cnn_pytorch/) | 第 8 章 | `RTX 4060 (BF16)` / `GTX 1060 (FP32)` 自适应精度上下文与手写 ResNet 视觉位姿回归 |
| [`ch09_transformer/`](ch09_transformer/) | 第 9 章 | 从零手写缩放点积多头注意力、ViT 图像分块 Token 化与机械臂序列轨迹预测 |
| [`ch10_rl_basics/`](ch10_rl_basics/) | 第 10 章 | 贝尔曼最优方程价值迭代与 REINFORCE 策略梯度定理白盒实现 |
| [`ch11_ppo/`](ch11_ppo/) | 第 11 章 | 含 Sim2Real 域随机化的 SO-100 触达环境、PPO+GAE 完整训练及 ONNX 导出误差校验 |
| [`ch12_imitation/`](ch12_imitation/) | 第 12 章 | MuJoCo 脚本专家自动录制双相机 HDF5 数据集、键盘遥操作、行为克隆（BC）与 **ACT（CVAE+动作分块）** |
| [`ch13_diffusion/`](ch13_diffusion/) | 第 13 章 | DDPM 100步 / DDIM 10步去噪调度器与条件 1D 时序 U-Net **Diffusion Policy** |
| [`ch14_vla/`](ch14_vla/) | 第 14 章 | LoRA 低秩分解层、**Flow Matching 流匹配**教学版 VLA、**SmolVLA (450M)** 微调与快慢双系统规划器 |
| [`ch15_hardware/`](ch15_hardware/) | 第 15 章 | 飞特 `STS3215` 字节帧同步写协议、工业 CAN MIT 力控编解码、真机零位标定与主从遥操作录制 |
| [`deploy_cpp/`](deploy_cpp/) | 第 16 章 | 工业级 C++17 无锁 SPSC 双环（30Hz 推理 + 500Hz 安全控制）引擎、四种硬件后端与 `ROS 2 Jazzy` 封装 |
| [`board/`](board/) | 第 15～16 章 | RK3568 主线 Linux 6.12 `PREEMPT_RT` 内核增量配置、`udev` 规则、板端体检与 500Hz 硬实时抖动实测 |
| [`tools/`](tools/) | 全书工具箱 | `pty` 虚拟舵机群、Y7000 `HIL` 硬件在环仿真服务端、定量评测器与全书自动化质检打包脚本 |
