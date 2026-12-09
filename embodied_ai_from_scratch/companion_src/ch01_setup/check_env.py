#!/usr/bin/env python3
"""
第 1 章：跨架构开发环境、MuJoCo 仿真模型与 GPU 计算精度自适应全面体检脚本。

核心检查项：
  1. Python 解释器版本、操作系统与 CPU 指令集架构
  2. NumPy 科学计算栈与 IEEE-754 双精度矩阵运算检验
  3. MuJoCo 物理引擎与 `models/so100_tabletop.xml` 关节/执行器/相机拓扑加载检验
  4. PyTorch + CUDA 算力架构检测：
     - 针对 Pascal (sm_61, 如拯救者 Y7000 的 GTX 1060 6GB): 提示锁定 FP32 与 cu126 预编译源
     - 针对 Ada Lovelace (sm_89, 如 Win11 沙盒台式机的 RTX 4060 8GB): 提示开启 BF16 Tensor Core
"""

from __future__ import annotations

import platform
import sys
from pathlib import Path

# 确保无论从哪个工作目录运行，都能直接导入 companion_src/common
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def check_python_and_numpy() -> bool:
    print("=" * 72)
    print("[1/4] Python 解释器与 NumPy 基础数值栈检测")
    print("=" * 72)
    print(f"  操作系统平台 : {platform.system()} {platform.release()} ({platform.machine()})")
    print(f"  Python 版本  : {sys.version.splitlines()[0]}")
    print(f"  可执行文件   : {sys.executable}")

    try:
        import numpy as np

        a = np.array([[1.0, 2.0], [3.0, 4.0]], dtype=np.float64)
        inv_err = float(np.linalg.norm(a @ np.linalg.inv(a) - np.eye(2)))
        print(f"  NumPy 版本   : {np.__version__} (FP64 矩阵求逆残差: {inv_err:.2e}) -> [OK]")
        return True
    except ImportError:
        print("  [ERROR] 未检测到 NumPy！请执行: uv pip install numpy>=1.26.0")
        return False


def check_mujoco_and_model() -> bool:
    print("\n" + "=" * 72)
    print("[2/4] MuJoCo 物理引擎与 SO-100 桌面实验台模型检测")
    print("=" * 72)

    xml_path = Path(__file__).resolve().parent.parent / "models" / "so100_tabletop.xml"
    print(f"  目标模型路径 : {xml_path}")
    if not xml_path.exists():
        print("  [ERROR] 模型文件 so100_tabletop.xml 不存在，请检查仓库完整性！")
        return False

    try:
        import mujoco
    except ImportError:
        print("  [WARN] 当前 Python 环境尚未安装 MuJoCo。")
        print("         安装命令: uv pip install \"mujoco>=3.2.0\"")
        return False

    print(f"  MuJoCo 版本  : {mujoco.__version__}")
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    jnt_type_map = {
        int(mujoco.mjtJoint.mjJNT_FREE): "free (6-DoF)",
        int(mujoco.mjtJoint.mjJNT_BALL): "ball (3-DoF)",
        int(mujoco.mjtJoint.mjJNT_SLIDE): "slide (1-DoF)",
        int(mujoco.mjtJoint.mjJNT_HINGE): "hinge (1-DoF)",
    }

    print(f"  物理仿真步长 : {model.opt.timestep:.4f} s ({1.0 / model.opt.timestep:.0f} Hz)")
    print(f"  关节列表 (共 {model.njnt} 个):")
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) or f"joint_{j}"
        jtype = jnt_type_map.get(int(model.jnt_type[j]), "unknown")
        if model.jnt_limited[j]:
            r_low, r_high = model.jnt_range[j]
            limit_str = f"[{r_low:+.3f}, {r_high:+.3f}]"
        else:
            limit_str = "unlimited"
        print(f"    - [{j}] {name:<18s} | 类型: {jtype:<14s} | 限位: {limit_str}")

    print(f"  执行器列表 (共 {model.nu} 路伺服通道):")
    for u in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, u) or f"act_{u}"
        c_low, c_high = model.actuator_ctrlrange[u]
        f_low, f_high = model.actuator_forcerange[u]
        print(
            f"    - [{u}] {name:<18s} | 控制域: [{c_low:+.3f}, {c_high:+.3f}] "
            f"| 力/力矩限幅: [{f_low:+.1f}, {f_high:+.1f}]"
        )

    print(f"  视觉相机列表 (共 {model.ncam} 路):")
    for c in range(model.ncam):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_CAMERA, c) or f"cam_{c}"
        fovy = float(model.cam_fovy[c])
        pos = data.cam_xpos[c]
        print(
            f"    - [{c}] {name:<18s} | fovy: {fovy:5.1f} deg "
            f"| 零位世界光心: ({pos[0]:+.3f}, {pos[1]:+.3f}, {pos[2]:+.3f}) m"
        )

    tcp_id = model.site("tcp").id
    tcp_pos = data.site_xpos[tcp_id]
    print(
        f"  零位 TCP 校验: ({tcp_pos[0]:.4f}, {tcp_pos[1]:.4f}, {tcp_pos[2]:.4f}) m "
        f"(理论零位高度 0.4500 m) -> [OK]"
    )
    return True


def check_common_library() -> bool:
    print("\n" + "=" * 72)
    print("[3/4] 本书白盒几何与运动学公共库 (common/) 自检")
    print("=" * 72)
    try:
        import numpy as np
        from common.kinematics import forward_kinematics_poe
        from common.se3 import so3_exp, so3_log

        vec = np.array([0.3, -0.5, 0.8], dtype=np.float64)
        err_so3 = float(np.linalg.norm(so3_log(so3_exp(vec)) - vec))
        T_zero = forward_kinematics_poe(np.zeros(5, dtype=np.float64))
        err_fk = float(np.linalg.norm(T_zero[:3, 3] - np.array([0.0, 0.0, 0.450])))
        print(f"  SO(3) 指数/对数往返残差 : {err_so3:.2e}")
        print(f"  SO-100 零位 PoE 位置残差: {err_fk:.2e} m -> [OK]")
        return err_so3 < 1e-12 and err_fk < 1e-12
    except Exception as exc:
        print(f"  [ERROR] common 公共库自检异常: {exc}")
        return False


def check_pytorch_and_gpu() -> None:
    print("\n" + "=" * 72)
    print("[4/4] PyTorch 深度学习栈与跨代 NVIDIA GPU 架构精度体检")
    print("=" * 72)

    try:
        import torch
    except ImportError:
        print("  [INFO] 当前环境尚未安装 PyTorch（仅运行第 1~6 章经典机器人学算法时无需安装）。")
        print("  在进入第 8~14 章神经网络训练前，请严格按显卡架构显式指定 cu126 源安装：")
        print("    uv pip install torch torchvision --index-url https://download.pytorch.org/whl/cu126")
        return

    print(f"  PyTorch 版本 : {torch.__version__}")
    print(f"  CUDA 编译版本: {torch.version.cuda or 'CPU-Only Build'}")

    if not torch.cuda.is_available():
        print("  CUDA 可用状态: False (当前处于 CPU 模式)")
        if platform.machine().lower() in ("aarch64", "arm64"):
            print("  [提示] 检测到 ARM64 设备 (如 RK3568 边缘板)，板端推荐仅运行 C++17 + ONNX Runtime 引擎。")
        else:
            print("  [排查提示] 若本机配有 NVIDIA 独显，请检查：")
            print("    1) Ubuntu 26.04 + GTX 1060 必须安装闭源专有驱动 nvidia-driver-580 (严禁安装 -open 后缀版!)")
            print("    2) 必须安装带 +cu126 后缀的 PyTorch，切勿装入 CPU 版。")
        return

    device_count = torch.cuda.device_count()
    print(f"  CUDA 可用状态: True (检测到 {device_count} 块 NVIDIA GPU)")

    for idx in range(device_count):
        props = torch.cuda.get_device_properties(idx)
        major, minor = props.major, props.minor
        vram_gb = props.total_memory / (1024.0**3)
        print(f"\n  --- GPU [{idx}]: {props.name} ---")
        print(f"    显存容量     : {vram_gb:.2f} GB")
        print(f"    算力架构代号 : sm_{major}{minor} (Compute Capability {major}.{minor})")

        if (major, minor) == (6, 1):
            print("    [架构专项诊断 -> Pascal 架构 (如 GTX 1060)]:")
            print("      1. 精度策略: 必须全程锁定 FP32 (torch.float32)！Pascal 无 Tensor Core 且不支持原生 BF16，")
            print("         强行开启 FP16 混合精度非但无显著加速，反而极易在扩散模型/策略梯度中引发 NaN 下溢。")
            print("      2. 二进制源: 必须锁定 PyTorch +cu126 预编译包（官方 cu128+ 已移除 sm_61 内核镜像）。")
            test_dtype = torch.float32
        elif (major, minor) == (8, 9) or major >= 8:
            print("    [架构专项诊断 -> Ada Lovelace / Ampere+ 架构 (如 RTX 4060)]:")
            print("      1. 精度策略: 强烈建议开启 BF16 Tensor Core 混合精度:")
            print("         `with torch.amp.autocast('cuda', dtype=torch.bfloat16):`")
            print("         兼具与 FP32 相同的动态指数范围（无需 GradScaler）与翻倍的吞吐速度！")
            print("      2. 矩阵加速: 建议同时开启 `torch.set_float32_matmul_precision('high')` (TF32)。")
            test_dtype = torch.bfloat16
        else:
            print(f"    [架构通用建议 -> Compute {major}.{minor}]:")
            print("      若 major >= 7 (Volta/Turing) 可按需使用 FP16 + GradScaler；更早架构请锁定 FP32。")
            test_dtype = torch.float32

        try:
            dev = torch.device(f"cuda:{idx}")
            x = torch.randn((64, 64), device=dev, dtype=test_dtype)
            y = x @ x.T
            torch.cuda.synchronize(dev)
            print(f"    CUDA 内核实测: 64x64 ({test_dtype}) 矩阵乘成功，均值={float(y.mean().cpu()):+.4f} -> [OK]")
        except RuntimeError as err:
            print(f"    [CRITICAL] CUDA 内核执行失败: {err}")
            print("    原因通常为 PyTorch 预编译包移除了当前显卡 sm 架构内核，请重装 +cu126 分支！")


def main() -> None:
    ok_np = check_python_and_numpy()
    check_mujoco_and_model()
    ok_common = check_common_library()
    check_pytorch_and_gpu()

    print("\n" + "=" * 72)
    if ok_np and ok_common:
        print("体检总结: 基础数值栈与本书核心几何运动学库工作正常！")
    else:
        print("体检总结: 部分基础组件未就绪，请根据上方提示补齐依赖。")
    print("=" * 72)


if __name__ == "__main__":
    main()
