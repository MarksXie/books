# 第 8 章：视觉卷积网络 ResNet 与 PyTorch 多卡异构精度工程

在第 7 章，我们亲手用 270 行纯 NumPy 打造了计算图引擎，并用 MLP 逼近了只有 3 个输入数字的三维逆运动学。但现在我们要把神经网络真正接到机械臂的“眼睛”上——例如输入一张 $256 \times 256 \times 3$（约 20 万像素）或 $640 \times 480 \times 3$（近百万像素）的彩色 RGB 图像，让模型不用任何手写颜色阈值（告别第 6 章的脆弱规则），直接从像素里回归出桌面木块的精确三维位置。

如果直接把百万像素拉平成一维向量塞进全连接层（MLP），第一层哪怕只有 512 个神经元，光权重参数就需要 $921,600 \times 512 \approx 4.7$ 亿个，一张显存仅 6GB 的 `GTX 1060` 在初始化阶段就会瞬间爆显存；更糟糕的是，木块在桌面仅仅向右平移了 10 个像素，展平后的像素下标全盘错位，MLP 必须重新死记硬背每一个像素位置。

本章将带您完成从手搓 `NumPy` 到工业级 `PyTorch` 工程栈的平滑飞跃：
1. 剖析二维卷积（Conv2D）、ResNet 残差跳跃连接以及**具身视觉特有陷阱——为什么“纯全局平均池化”会丢失物体坐标、必须配合 `CoordConv` 空间编码**；
2. 彻底解剖计算机底层 `FP32`、`FP16` 与 `BF16` 浮点数二进制位宽，解决本书 `GTX 1060 (sm_61)` 与 `RTX 4060 (sm_89)` 跨代异构显卡混合精度冲突的硬件深坑；
3. 实战训练轻量 `MiniResNetPoseRegressor`，直接从 `MuJoCo` 相机渲染图像毫米级回归目标木块三维坐标！

---

## 8.1 物理与工程直觉：局部感受野、残差高速路与坐标保留

### 1. 二维卷积的两大物理先验：局部性 + 平移等变性

图像不是一堆杂乱无章的随机数，它蕴含着极其强烈的三维物理空间结构：
- **局部相关性（Locality）**：识别红色木块边角或夹爪指尖只需要观察周围 $3 \times 3$ 或 $5 \times 5$ 的邻域像素对比度，不需要拿图像左上角的桌面像素去乘以右下角的机械臂底座像素；
- **权重共享与平移等变性（Translation Equivariance）**：用一个 $3 \times 3$ 的边缘检测卷积核滑过整张画面，无论红色木块摆在桌子左边还是右边，同一套卷积核权重都能激发完全相同的边缘响应——参数量瞬间从“数亿级”暴降到几十个参数！

### 2. 具身定位的“致命反直觉陷阱”：为什么分类网络一拿来做抓握定位就翻车？

传统图像分类（如 ImageNet 辨别猫还是狗）的核心哲学是**平移不变性（Translation Invariance）**：猫出现在照片左上角还是右下角，最终输出的概率分布都要一模一样！为了达到这个目的，ResNet 在卷积主干末尾通常接一个 `AdaptiveAvgPool2d((1, 1))`（全局平均池化 GAP），把 $8\times 8$ 或 $7\times 7$ 的特征图直接按空间平均挤成 $1\times 1$ 的向量。

然而，**机器人抓东西恰恰需要“对位置极度敏感”（Translation Equivariance / Spatial Awareness）！**
如果把特征图全部平均揉碎成 $1\times 1$，物体在图像最左边和最右边的特征输出就会完全一样，下游全连接层瞬间变成“空间瞎子”，无论怎么调参都预测不准精确 $(x, y)$ 坐标！

> **具身视觉两大破局技巧**：
> 1. **CoordConv（空间坐标通道编码）**：在送入第一层卷积之前，人为给 `RGB` 三通道图像拼接上两张与图像同尺寸的归一化像素网格坐标通道 $(u, v) \in [-1, 1]$（变成 5 通道输入 `(B, 5, H, W)`）。于是每一个卷积神经元从第一层起就同时知道“这里不仅有红色像素，而且正处于画面左上方 `(-0.42, +0.18)` 处”！
> 2. **保留空间拓扑池化**：抛弃 `1x1` 全局池化，改为 `AdaptiveAvgPool2d((4, 4))` 保留粗粒度空间网格拓扑（或如第 12 章 ACT/DP 所用的 Spatial Softmax），把几何位置信息完好无损地送进回归头！

![图 8-1：ResNet 残差梯度高速路、CoordConv 空间坐标注入以及 FP32/FP16/BF16 IEEE 位宽解剖](../assets/images/ch08_cnn_resnet_and_floats.svg)

---

## 8.2 本科数学白盒推导：残差梯度流与 IEEE 754 浮点数位宽

### 8.2.1 二维卷积感受野与输出尺寸公式

给定输入特征图尺寸 $H_{\text{in}} \times W_{\text{in}}$、卷积核大小 $k$、步长（Stride）$s$ 与边缘填充（Padding）$p$，输出特征图空间边长为：

$$H_{\text{out}} = \left\lfloor \frac{H_{\text{in}} + 2p - k}{s} \right\rfloor + 1$$

工程黄金配比：**$k=3, p=1$**。当 $s=1$ 时，$H_{\text{out}} = H_{\text{in}}$（尺寸严格保持不变）；当 $s=2$ 时，$H_{\text{out}} = \lceil H_{\text{in}}/2 \rceil$（空间分辨率精准减半）。两层连续 $3\times 3$ 卷积串联的等效感受野等同于一层 $5\times 5$ 卷积，但参数量从 $25 C^2$ 降到了 $18 C^2$，且中间多了一次非线性激活！

### 8.2.2 为什么 ResNet 残差块彻底治愈了深层网络梯度消失？

在传统纯串联深层网络 $\mathbf{x}_L = F_L(\dots F_2(F_1(\mathbf{x}_0)))$ 中，根据第 7 章的链式法则，损失 $L$ 对浅层特征 $\mathbf{x}_l$ 的梯度需要连乘几十个局部雅可比矩阵 $\prod_{i=l}^{L-1} \frac{\partial \mathbf{x}_{i+1}}{\partial \mathbf{x}_i}$。只要这几十个矩阵的谱范数平均值稍微小于 1（比如 `0.8`），连乘 30 次后 $0.8^{30} \approx 0.0012$，浅层卷积核几乎收不到任何梯度更新（网络退化问题）。

何恺明（2015）提出的**残差连接（Residual Connection）**只增加了一个微小的加法项：

$$\mathbf{x}_{l+1} = \mathbf{x}_l + \mathcal{F}(\mathbf{x}_l; \theta_l)$$

在输入通道数或步长变化时，旁路加上一个 $1\times 1$ 线性投影 `shortcut(x)` 以对齐张量形状。现在让我们从微积分视角对连续 $L-l$ 个残差块展开求偏导：

$$\mathbf{x}_L = \mathbf{x}_l + \sum_{i=l}^{L-1} \mathcal{F}(\mathbf{x}_i; \theta_i) \quad \Longrightarrow \quad \frac{\partial \mathcal{L}}{\partial \mathbf{x}_l} = \frac{\partial \mathcal{L}}{\partial \mathbf{x}_L} \left( \mathbf{I} + \frac{\partial}{\partial \mathbf{x}_l} \sum_{i=l}^{L-1} \mathcal{F}(\mathbf{x}_i; \theta_i) \right)$$

盯住括号里那一项恒等矩阵 **$\mathbf{I}$**：无论卷积支路 $\mathcal{F}$ 的权重算出来的导数有多小、多么接近于零，最深层的损失梯度 $\frac{\partial \mathcal{L}}{\partial \mathbf{x}_L}$ 永远可以**沿着 `1` 这条“零衰减梯度高速公路”直通任意浅层**！

### 8.2.3 三机异构显卡精度的硬件根源：FP32 vs. FP16 vs. BF16

在本书的硬件拓扑中，您同时拥有两张年代相差七年的 NVIDIA 显卡：**拯救者 Y7000 上的 `GTX 1060 6GB`（Pascal 架构，`sm_61`）** 与 **Win11 台式机上的 `RTX 4060 8GB`（Ada Lovelace 架构，`sm_89`）**。写错一行混合精度代码，代码在 4060 上飞起，搬到 1060 上立刻爆 `NaN` 甚至比单精度还慢 3 倍！答案全部写在 IEEE 754 浮点数的二进制 bit 分配里：

$$\text{Value} = (-1)^{\text{Sign}} \times (1.\text{Mantissa})_2 \times 2^{(\text{Exponent} - \text{Bias})}$$

| 格式名称 | 总位宽拆解 (符号 + 指数 + 尾数) | 最大正有限值 | 最小正规正数（下溢红线） | 核心物理特性与本书显卡硬件适配铁律 |
| :--- | :--- | :--- | :--- | :--- |
| **`FP32`** | `32 bit = 1 + 8 + 23` | $\approx 3.40 \times 10^{38}$ | $\approx 1.18 \times 10^{-38}$ | 全架构黄金基准；**`GTX 1060 (sm_61)` 唯一满速且数值安全的精度** |
| **`FP16`** | `16 bit = 1 + 5 + 10` | `65504.0` | $\approx 6.10 \times 10^{-5}$ | **指数位仅 5 位**！反向传播时小于 $6.1\times 10^{-5}$ 的微小梯度直接向下清零（Underflow），大于 65504 直接溢出变 `Inf/NaN`，必须强绑定动态 `GradScaler`；且 `GTX 1060` 的 `FP16` 吞吐极慢，开之反降速！ |
| **`BF16`** | `16 bit = 1 + 8 + 7` | $\approx 3.39 \times 10^{38}$ | $\approx 1.18 \times 10^{-38}$ | Google Brain 为深度学习量身打造：**牺牲尾数精度到 7 位，换回与 `FP32` 完全相同的 8 位指数域**！动态范围横跨 76 个数量级，**彻底无需 `GradScaler`**；但需 Ampere (`sm_80`) / Ada (`sm_89`, **`RTX 4060`**) 及以上显卡才支持硬件 Tensor Core 原生加速！ |

---

## 8.3 公式与代码逐行映射

### 8.3.1 跨架构自适应精度管理器（`amp_device_manager.py`）

打开 [amp_device_manager.py](../companion_src/ch08_cnn_pytorch/amp_device_manager.py)，这就是我们后续所有 PyTorch 章节（第 8～14 章）可直接复用的硬件底座守护模块：

```python
# companion_src/ch08_cnn_pytorch/amp_device_manager.py 第 125-150 行核心策略分支
if major >= 8:
    return cls(
        device=target_device,
        compute_dtype=torch.bfloat16,
        use_amp=True,
        use_grad_scaler=False,
        device_name=gpu_name,
        compute_capability=(major, minor),
        policy_reason=(
            f"检测到 Ampere/Ada 或更新架构 ({gpu_name}, sm_{major}{minor}, major={major}>=8)："
            "自动开启原生硬件 Tensor Core BF16 混合精度 (无需 GradScaler)。"
        ),
    )

return cls(
    device=target_device,
    compute_dtype=torch.float32,
    use_amp=False,
    use_grad_scaler=False,
    device_name=gpu_name,
    compute_capability=(major, minor),
    policy_reason=(
        f"检测到早期 CUDA 架构 ({gpu_name}, sm_{major}{minor}, major={major}<8)："
        "强制锁定 FP32 全精度计算，规避无 Tensor Core / 无原生 BF16 导致的降速与数值下溢陷阱！"
    ),
)
```

- 在训练循环中，只需优雅地用 `with prec_cfg.autocast_context():` 包裹前向计算和损失函数：
  - 跑在 `RTX 4060` 沙盒上时，自动开启 `torch.amp.autocast('cuda', dtype=torch.bfloat16)`，显存占用减半、吞吐翻倍且零配置免 `GradScaler`；
  - 跑在拯救者 `GTX 1060` 上时，`major == 6 < 8`，`autocast_context()` 自动退化为零开销 `contextlib.nullcontext()`，全部运算老老实实走全速精确 `FP32`；
  - 跑在无显卡轻薄本上时，无缝回退 `cpu + FP32`！

### 8.3.2 带 `CoordConv` 的轻量残差三维定位网络（`visual_pose_cnn.py`）

在 [visual_pose_cnn.py](../companion_src/ch08_cnn_pytorch/visual_pose_cnn.py) 中，请重点对照两个核心类：
1. **`ResidualBlock`（第 30-57 行）**：
   注意卷积层里刻意写了 `bias=False`——因为后面紧跟着 `nn.BatchNorm2d(out_channels)`，批归一化会先减去均值再加自己的可学习偏置 $\beta$，前面卷积层的 `bias` 在数学上会被完全抵消，留着纯粹浪费算力和显存！另外在 `stride != 1 or in_channels != out_channels` 时，`self.shortcut` 使用 $1\times 1$ 卷积对齐空间宽高与通道数；
2. **`MiniResNetPoseRegressor`（第 60-106 行）**：
   ```python
   # companion_src/ch08_cnn_pytorch/visual_pose_cnn.py 第 89-97 行 CoordConv 实现
   @staticmethod
   def _append_coord_channels(rgb: torch.Tensor) -> torch.Tensor:
       bsz, _, h, w = rgb.shape
       device, dtype = rgb.device, rgb.dtype
       v_lin = torch.linspace(-1.0, 1.0, steps=h, device=device, dtype=dtype)
       u_lin = torch.linspace(-1.0, 1.0, steps=w, device=device, dtype=dtype)
       grid_v, grid_u = torch.meshgrid(v_lin, u_lin, indexing="ij")
       coords = torch.stack([grid_u, grid_v], dim=0).unsqueeze(0).expand(bsz, -1, -1, -1)
       return torch.cat([rgb, coords], dim=1)
   ```
   紧接着经过 `stem (5 -> 32)` 和三阶段残差下采样（`32 -> 48 -> 64 -> 96`），再用 `AdaptiveAvgPool2d((4, 4))` 保留空间拓扑并展平回归三维世界坐标 `(x, y, z)`。此外还使用了 `SmoothL1Loss(beta=0.05)`（Huber 损失，兼顾大误差时梯度恒定防爆炸与小误差时二次平滑收敛）和余弦退火学习率 `CosineAnnealingLR`。

---

## 8.4 仿真与工程实操闭环

### 实验 1：探测本机硬件并跑通三机精度策略矩阵回归测试

```bash
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src
[Host-Ubuntu]$ uv run python ch08_cnn_pytorch/amp_device_manager.py
```

脚本会先打印出完整的 `FP32 / FP16 / BF16` 二进制位宽解剖诊断表，随后报告当前物理设备的真实探测结果（Y7000 探测出 `GTX 1060, sm_61 -> FP32`；Win11 沙盒探测出 `RTX 4060, sm_89 -> BF16`），并利用 `_mock_cuda` 验证全部三机策略逻辑分支 100% 通过断言！

### 实验 2：从零采集 MuJoCo 图像并训练 `MiniResNet` 毫米级三维定位

可以在 Y7000 或 Win11 沙盒上运行（首次可用 `--quick` 冒烟，完整训练推荐默认参数或加大样本数）：

```bash
# 快速冒烟测试 (96张训练帧, 8 Epochs)
[Host-Ubuntu]$ uv run python ch08_cnn_pytorch/visual_pose_cnn.py --quick

# 完整高精度训练 (640张训练帧, 45 Epochs; Win11 RTX 4060 上仅需数十秒)
[Win11-GPU-Sandbox]> uv run python ch08_cnn_pytorch/visual_pose_cnn.py --img-size 128 --num-train 1000 --epochs 60
```

> [!NOTE] 实机操作提示
> 在不同机器上运行完整 45～60 轮训练后，观察验证集报告：在无任何手写颜色阈值与内参矩阵 $K$ 传入的情况下，仅凭 `top_cam` RGB 像素输入的 `MiniResNetPoseRegressor` 即可把桌面红色木块的三维欧氏平均定位误差压低到 **`2 ~ 6 mm`** 量级，同时机械臂自身的随机摆动扰动也没有干扰定位精度！这正是深度视觉网络相对于传统阈值几何的第一重飞跃：**鲁棒特征泛化**。

---

## 8.5 工业避坑与安全红线：BatchNorm 推理模式、通道序与数据泄漏

1. **`model.eval()` 与 `torch.no_grad()` 缺一不可**：
   我们在 `ResidualBlock` 中使用了 `BatchNorm2d`。在 `model.train()` 模式下，BN 用当前 Batch 的均值方差做归一化并更新统计量；如果在实机推理时忘了调用 `model.eval()`，当 `batch_size = 1` 时 BN 会直接拿单张图自身计算方差，瞬间导致预测坐标乱跳甚至除以零崩溃！同时，推理期不包 `with torch.no_grad():` 会把整个计算图挂在显存里，跑几百帧就会 OOM 内存泄漏。
2. **数据归一化（Normalization）与图像内存排布陷阱**：
   - `MuJoCo`（以及 PIL / OpenCV 转换后）输出的图像默认是 **`HWC` 顺序（Height, Width, Channel）且数据类型为 `uint8` (`0~255`)**；
   - PyTorch `Conv2d` 强制要求 **`BCHW` 顺序（Batch, Channel, Height, Width）且浮点范围归一化到 `[0, 1]`（或 ImageNet 均值方差标准化）**！切忌直接调用 `.reshape(3, H, W)` 而不是 `.transpose(2, 0, 1)`——`reshape` 会把三原色交错撕裂成三段横条纹马赛克！
3. **测试集与训练集绝不能共用随机种子**：
   注意我们在 `visual_pose_cnn.py` 第 164-165 行中刻意为训练集传入 `seed=2026`，为验证集传入完全独立的 `seed=9001`，避免验证数据与训练样本重合导致的虚高假精度。

---

## 本章小结与微练习

### 本章核心收获
1. 理解了二维卷积局部权重共享的必要性，识破了“全局平均池化丢失几何坐标”的具身视觉盲区，并掌握了 `CoordConv` + 空间拓扑保留池化的解决方案。
2. 从残差公式 $\mathbf{x}_{l+1} = \mathbf{x}_l + \mathcal{F}(\mathbf{x}_l)$ 导出了恒等矩阵 $\mathbf{I}$ 梯度高速路，理解了深层网络得以收敛的数学根基。
3. 吃透了 `FP32 / FP16 / BF16` 的 IEEE 指数与尾数位宽区别，落地了兼容 `RTX 4060 (BF16)`、`GTX 1060 (FP32)` 与 `CPU` 的 `DevicePrecisionConfig` 自适应管理器。
4. 端到端跑通了“MuJoCo 离屏采图 → Coord-MiniResNet 训练 → 独立验证集毫米级 3D 坐标回归”完整工程。

### 动手微练习
1. **消融实验（验证 `CoordConv` 与空间池化的威力）**：复制一份 `MiniResNetPoseRegressor`，把 `_append_coord_channels` 去掉（输入通道改回 `3`）并将 `AdaptiveAvgPool2d((4, 4))` 改成传统分类网络标配的 `AdaptiveAvgPool2d((1, 1))`，重新训练同样轮数，对比两种结构在验证集上的 3D 定位误差变化。
2. **验证通道布局 bug 的后果**：用一个小数组 `img = np.arange(2*2*3).reshape(2, 2, 3)` 在 Python 终端里分别执行 `img.reshape(3, 2, 2)` 和 `img.transpose(2, 0, 1)`，亲眼看清楚为什么绝不能用 `reshape` 替换 `transpose`。
3. **探测不同 `SmoothL1Loss` 阈值的影响**：在 `visual_pose_cnn.py` 中尝试把 `SmoothL1Loss(beta=0.05)` 换成普通 `MSELoss()`，观察前期梯度振荡和最终 P95 分位误差的变化。
