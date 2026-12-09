# 第 13 章：生成式扩散策略 Diffusion Policy 与定量评测排错体系

在第 12 章中，我们用 **ACT（CVAE + Transformer）** 通过引入训练期潜变量 $z$，在很大程度上缓解了人类演示节奏不一致的问题。但到了真机或者更复杂的桌面绕障场景里，您依然会遇到一种连 CVAE 都容易“糊成一团”的棘手局面——**强对称多模态分叉动作分布（Strong Multimodal Action Distribution）**！

哥伦比亚大学、斯坦福与 MIT 于 2023 年联合提出的 **Diffusion Policy（Chi et al., RSS 2023）** 将图像生成领域（Stable Diffusion / Midjourney）的去噪扩散概率模型（DDPM / DDIM）彻底迁移到连续机器人动作空间，一举刷爆了几乎所有灵巧操作 Benchmark，成为当今具身模仿学习与 VLA 动作专家头（Action Expert，如 $\pi_0$、SmolVLA）的核心数学基座之一。

本章将带您白盒推导并手写整套扩散策略引擎：**DDPM 100 步理论推导 → DDIM 10 步提速十倍的跳步采样 → 带 FiLM 视觉调制的条件 1D 时序卷积 U-Net → EMA 影子权重与 RHC 滚动时域闭环控制**，并在末尾献上全书工程价值最高的实战干货——**多随机种子定量评测框架与“Loss 降到 0.001 机械臂却乱甩抓不到”终极五维排错清单！**

---

## 13.1 物理与工程直觉：为什么“多模态分叉”是 MSE 回归的死穴？

想象一下第 13 章玩具实验 [ddpm_ddim_scheduler.py](../companion_src/ch13_diffusion/ddpm_ddim_scheduler.py) 构造的这个再简单不过的任务：
机械臂末端要从左边的起点 `(-0.85, 0.0)` 移动到右边的终点 `(+0.85, 0.0)`，而在正中央 `(0.0, 0.0)` 矗立着一根半径 `R = 0.35` 的圆柱障碍物。
人类专家演示了 600 条成功避障轨迹：其中 300 条沿着**上方圆弧** $y = +0.68\sin(\pi s)$ 优雅左绕，另外 300 条沿着**下方圆弧** $y = -0.68\sin(\pi s)$ 优雅右绕。每一条演示本身都是 100% 完美的！

现在请思考：如果您用一个普通的确定性神经网络直接做 MSE 回归去拟合这 600 条数据，网络最后会输出什么轨迹？
数学期望定理告诉我们：**最小化均方误差（MSE）的最优预测器永远是条件期望 $\mathbb{E}[A \mid o]$**！
由于上弧线 $+0.68\sin(\pi s)$ 和下弧线 $-0.68\sin(\pi s)$ 概率各占 50%，它们的加权平均恰好等于：

$$\hat{y}(s) = 0.5 \times (+0.68\sin\pi s) + 0.5 \times (-0.68\sin\pi s) \equiv 0$$

**神经网络一头笔直地撞碎在正中央 `(0.0, 0.0)` 的圆柱障碍物上——碰撞率 100%！**

这正是第 7 章“肘上 vs. 肘下算术平均陷阱”在长程操作上的终极重演：**确定性回归模型根本无法表达多峰分布（Multimodal Distribution）**！它被迫把“向左走”和“向右走”生生揉成一条谁也没选过的中间自杀路线。

**扩散策略（Diffusion Policy）是怎么破局的？**
它根本不让网络“一步直接预测最终动作”！相反，它每次先从标准高斯白噪声 $\mathbf{x}_T \sim \mathcal{N}(\mathbf{0}, I)$ 里随机抽一团纯乱码噪声起点——
- 就像雕刻家拿着一块随机纹路的石头，如果随机起点稍微偏上方，去噪网络就会顺势把它雕琢成一条丝滑的**上绕弧线**；
- 如果下一次推理随机起点稍微偏下方，去噪网络就会顺势把它雕琢成一条丝滑的**下绕弧线**！
它直接学会了动作分布的**概率得分梯度场（Score Field $\nabla_{\mathbf{x}} \log p(\mathbf{x} \mid \mathbf{o})$）**，在物理分叉路口天然具备“要么果断走左边，要么果断走右边，绝不在中间骑墙撞柱子”的决断力！

![图 13-1：多模态平均碰撞死穴与 Diffusion Policy（FiLM 调制 1D U-Net + DDIM 10 步去噪）工作流](../assets/images/ch13_multimodal_and_diffusion_policy.svg)

---

## 13.2 本科数学白盒推导：DDPM 前向闭合加噪与 DDIM 十倍加速采样

### 13.2.1 前向加噪过程与一步闭合公式

设干净专家动作块为 $\mathbf{x}_0 \in \mathbb{R}^{H \times d_a}$（归一化到 $[-1, 1]$）。定义一条包含 $T = 100$ 步的方差调度表 $\{\beta_t\}_{t=1}^T$（$\beta_t \in (0, 1)$），并记 $\alpha_t \triangleq 1 - \beta_t$，以及累积乘积：

$$\bar{\alpha}_t \triangleq \prod_{s=1}^{t} \alpha_s$$

前向马尔可夫加噪每一步往动作上掺入一点点高斯噪声：$\mathbf{x}_t = \sqrt{1 - \beta_t}\mathbf{x}_{t-1} + \sqrt{\beta_t}\boldsymbol{\epsilon}_{t-1}$。由于独立高斯随机变量之和依然是高斯分布（均值相加、方差相加），把 $t$ 步递推一路展开合并，立刻得到不用循环 $t$ 次的**前向一步任意时刻闭合采样公式**：

$$\mathbf{x}_t = \sqrt{\bar{\alpha}_t}\, \mathbf{x}_0 + \sqrt{1 - \bar{\alpha}_t}\, \boldsymbol{\epsilon}, \qquad \boldsymbol{\epsilon} \sim \mathcal{N}(\mathbf{0}, I)$$

> **为何连续机器人动作偏爱 `Cosine` 余弦调度表而不是 `Linear` 线性调度表？**
> 在仅 $T=100$ 步的低维动作空间里，线性 $\beta_t$ 调度会让 $\bar{\alpha}_t$ 在前一半步数就暴跌归零，后 50 步全是一模一样的纯噪点浪费；Nichol & Dhariwal（2021）设计的平方余弦调度令 $\bar{\alpha}_t \propto \cos^2\left(\frac{t/T + s}{1+s}\cdot \frac{\pi}{2}\right)$，让噪声从头到尾匀速柔和地渗透进干净轨迹，保留精细微操尺度！

### 13.2.2 训练目标：极简“猜噪声” MSE 损失

我们训练一个条件去噪神经网络 $\boldsymbol{\epsilon}_\theta(\mathbf{x}_t, \mathbf{o}, t)$：随机从轨迹里捞一块动作 $\mathbf{x}_0$，随机抽一个时间步 $t \sim \text{Uniform}\{0, \dots, T-1\}$，随机撒一团标准噪声 $\boldsymbol{\epsilon} \sim \mathcal{N}(\mathbf{0}, I)$ 混成 $\mathbf{x}_t$，然后要求网络把刚才掺进去的那团噪声 $\boldsymbol{\epsilon}$ 猜出来：

$$\mathcal{L}_{\text{Diff}}(\theta) = \mathbb{E}_{t, \mathbf{x}_0, \boldsymbol{\epsilon}} \Big[ \big\| \boldsymbol{\epsilon} - \boldsymbol{\epsilon}_\theta\big(\sqrt{\bar{\alpha}_t}\mathbf{x}_0 + \sqrt{1-\bar{\alpha}_t}\boldsymbol{\epsilon},\ \mathbf{o},\ t\big) \big\|_2^2 \Big]$$

> 为什么前面说纯动作输出 MSE 会坍缩到均值，这里预测**噪声 $\boldsymbol{\epsilon}$** 用 MSE 却不会坍缩？
> 因为在较大噪声时间步 $t$，同一团带噪点 $\mathbf{x}_t$ 大概率明确靠近某一条具体的专家分支，或者网络条件在具体 $\mathbf{x}_t$ 坐标上只预测“当前这点往最近真实流形回拉的局部方向矢量 $\boldsymbol{\epsilon} \propto -\nabla_{\mathbf{x}_t}\log p(\mathbf{x}_t \mid \mathbf{o})$”——而流形的局部梯度向量场在几乎处处是单值确定的！

### 13.2.3 从 DDPM 100 步提速 10 倍到 DDIM 10 步跳步采样

1. **DDPM 100 步随机采样（太慢！）**：
   利用贝叶斯公式算出真实逆后验 $q(\mathbf{x}_{t-1} \mid \mathbf{x}_t, \mathbf{x}_0)$ 的均值系数与方差 $\tilde{\beta}_t = \frac{1-\bar{\alpha}_{t-1}}{1-\bar{\alpha}_t}\beta_t$，先用网络预测的噪声 $\hat{\boldsymbol{\epsilon}}_\theta$ 反解出对干净终点的粗略估计：
   $$\hat{\mathbf{x}}_0 = \text{clip}\left(\frac{\mathbf{x}_t - \sqrt{1-\bar{\alpha}_t}\, \hat{\boldsymbol{\epsilon}}_\theta}{\sqrt{\bar{\alpha}_t}},\ -1,\ 1\right)$$
   再按步长 1 步步倒退 $t = 99 \to 98 \to \dots \to 0$。在嵌入式 CPU 或消费级显卡上串行跑 100 次 U-Net 前向耗时高达 `150 ~ 300ms`，完全跟不上 30Hz 实时控制节拍！
2. **DDIM（Denoising Diffusion Implicit Models, Song et al., 2021）10 步确定性大跳步**：
   Song 等人发现，只要构造一组边缘分布完全一致的非马尔可夫转移过程，就可以完全无视“一次只能退 1 步”的限制，直接抽出一个只有 $K = 10$ 步的稀疏子序列（例如 $\tau = [99, 88, 77, \dots, 11, 0]$），令随机项权重 $\eta = 0$，执行**100% 确定性跳步 ODE 更新**：
   $$\mathbf{x}_{t_{\text{prev}}} = \sqrt{\bar{\alpha}_{t_{\text{prev}}}}\, \hat{\mathbf{x}}_0 + \sqrt{1 - \bar{\alpha}_{t_{\text{prev}}}}\, \boldsymbol{\epsilon}_{\text{eff}}$$
   **重要数值严谨细节**：当我们开启了动作范围保护钳位 $\hat{\mathbf{x}}_0 \leftarrow \text{clip}(\hat{\mathbf{x}}_0, -1, 1)$ 后，必须用裁剪后的 $\hat{\mathbf{x}}_0$ 反算对齐等效指向噪声 $\boldsymbol{\epsilon}_{\text{eff}} = \frac{\mathbf{x}_t - \sqrt{\bar{\alpha}_t}\hat{\mathbf{x}}_0}{\sqrt{1-\bar{\alpha}_t}}$，否则 DDIM 积分路径会偏离预期方向。

仅仅 **10 次网络前向（提速 10 倍）**，推理总延迟骤降至 `10~15ms` 级别；再配合**滚动时域控制（RHC）**每 10ms 推理 1 次管接下来 `8` 步控制周期，完美达成 30Hz～50Hz 工业实时闭环！

---

## 13.3 公式与代码逐行映射

### 13.3.1 DDPM / DDIM 调度器与双峰绕障实验（`ddpm_ddim_scheduler.py`）

打开 [ddpm_ddim_scheduler.py](../companion_src/ch13_diffusion/ddpm_ddim_scheduler.py)：
- `make_beta_schedule`（第 40-63 行）：严格实现平方余弦 `cosine` 与 `linear` 两套调度表；
- `NoiseScheduler`（第 66-210 行）：把所有系数字段用 `self.register_buffer(...)` 注册（确保 `.to('cuda')` 时系数自动跟着搬上显存）；`add_noise`（第 116-125 行）实现前向一步加噪；`step_ddim`（第 172-210 行）完整实现包含 `eps_eff` 对齐的跳步采样公式；
- `run_bimodal_obstacle_experiment`（第 293 行起）：用极简 MLP 在正中央放了一颗半径 `0.35` 的障碍球做双峰绕障对比试验！

### 13.3.2 条件 1D 时序 U-Net 与 FiLM 调制（`diffusion_policy_unet1d.py`）

为什么 Chi 等人发现用 **1D 时序卷积 U-Net** 预测动作块往往比纯 Transformer 更稳、更容易训？
因为机械臂轨迹本质上是一维时间信号！把 `(B, H, 6)` 转置成 `(B, 6, H)` 后，沿时间轴滑动的一维卷积核天生具有**局部平滑偏置与多尺度时序结构**（瓶颈层 $H/4$ 看全局起止战略，浅层 $H$ 看相邻步精细加速度衔接）。

打开 [diffusion_policy_unet1d.py](../companion_src/ch13_diffusion/diffusion_policy_unet1d.py)：
1. **`ConditionalResidualBlock1D`（第 83-128 行）—— FiLM 条件调制**：
   ```python
   # companion_src/ch13_diffusion/diffusion_policy_unet1d.py 第 123-128 行
   h = self.block1(x)
   film = self.cond_encoder(cond).unsqueeze(-1)  # (B, 2 * C_out, 1)
   gamma, beta = torch.chunk(film, 2, dim=1)
   h = (1.0 + gamma) * h + beta
   h = self.block2(h)
   return h + self.residual_conv(x)
   ```
   这里没有像普通加法那样把相机视觉特征简单相加，而是通过 **FiLM（Feature-wise Linear Modulation）** 对特征图每个通道独立做仿射缩放 `(1 + gamma) * h + beta`——相当于让视觉场景信息实时动态调节动作滤波器的放大倍率与偏置重心！注意这里同样全部采用 `GroupNorm + Mish` 激活。
2. **去噪外循环算力极致优化（第 274-365 行）**：
   在 `DiffusionPolicy.sample_action_chunk` 中，**昂贵的双视角图像编码 `self.encode_observation(qpos, top_img, wrist_img)` 在 10 步去噪循环外面只运行 1 次**！循环内部反复运行的仅是轻量级 1D 时序 U-Net！这正是第 16 章把轻量 U-Net 导出为 [SingleDenoiseStepONNXWrapper](../companion_src/ch13_diffusion/train_diffusion_policy.py#L62-L79) 并在 RK3568 上实现高频推理的核心架构秘诀。

### 13.3.3 EMA 影子权重与 RHC 滚动控制（`train_diffusion_policy.py`）

在 [train_diffusion_policy.py](../companion_src/ch13_diffusion/train_diffusion_policy.py) 中：
- **`EMAModel`（第 45-60 行）**：每做完一次梯度更新，影子模型按 $\theta_{\text{ema}} \leftarrow 0.995\, \theta_{\text{ema}} + 0.005\, \theta$ 缓慢跟随。对于高频震荡的扩散噪声预测网络，用 EMA 权重采样往往能把抓取成功率直接抬高 10%～20%；
- **滚动时域控制 RHC（第 108-145 行）**：每次 DDIM 10 步生成 `H = 16` 步动作块，但实际在物理世界只连续执行前 `action_horizon = 8` 步（`exec_queue` 弹空后立刻重新观察最新图像再规划下一块）。这既保证了连续 8 步内部的时序一致性（避免在分叉口左右摇摆），又保持了每 `160ms` 一次的视觉闭环纠偏灵敏度！

---

## 13.4 仿真与工程实操闭环

### 实验 1：双峰圆柱绕障对比 —— 亲眼看 MSE 回归直撞柱子，DDIM 10 步丝滑分流！

```bash
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src
[Host-Ubuntu]$ uv run python ch13_diffusion/ddpm_ddim_scheduler.py
```

您将直接看到震撼的三行统计结果：
- **单步/确定性 MSE 回归**：碰撞率高达 **`100.0%`**（无一幸免，全部沿着上下均值 `y=0` 一头撞在圆柱障碍物中心）；
- **DDPM（100 步）与 DDIM（10 步）**：碰撞率骤降至 **`0% ~ 2%`**，而且采样出来的轨迹自动分成人数大体相等的“上方左绕队列”与“下方右绕队列”，推理耗时却直接比 DDPM 缩短了 **10 倍**！

### 实验 2：在 `SO-100` 双视角抓放数据集上训练与评测 Diffusion Policy

```bash
# 快速冒烟跑通全流程 (若无数据集会自动采集)
[Host-Ubuntu]$ uv run python ch13_diffusion/train_diffusion_policy.py --quick

# 完整训练与 DDIM 10步闭环仿真评测 + ONNX 导出 (推荐 Win11 RTX 4060 沙盒或 Y7000)
[Win11-GPU-Sandbox]> python ch13_diffusion/train_diffusion_policy.py --epochs 40 --ddim-steps 10 --action-horizon 8 --eval-episodes 10
```

### 实验 3：运行多随机种子定量基准评测器（`benchmark_evaluator.py`）

第 13 章引入的 [benchmark_evaluator.py](../companion_src/tools/benchmark_evaluator.py) 是全书通用的科学评测仪表盘：

```bash
[Host-Ubuntu]$ uv run python tools/benchmark_evaluator.py --policy scripted_expert --seeds 101 202 303 --episodes-per-seed 5
[Host-Ubuntu]$ uv run python tools/benchmark_evaluator.py --policy noisy_unfiltered --seeds 101 202 303 --episodes-per-seed 5
```

通过对照输出表格里的 `Lift Success (%)`、`Place Success (%)`、`Mean Sq. Jerk` 与 `Latency Mean/P95`，您将深刻体会“裸噪声动作就算能完成抓取，Jerk 急动度也会暴涨几十倍”，真正用工程数据说话。

---

## 13.5 工业避坑与安全红线：“Loss 降到 0.001 机械臂却乱甩抓不到”终极排错体系

> [!WARNING] 具身智能工程师最痛苦的噩梦（必藏排错字典）
> 在纯视觉或 NLP 领域，训练集和验证集 Loss 降到了 `0.001` 就意味着任务大功告成；而在具身智能领域，**“Loss 完美收敛到 0.001，一放上真机或仿真闭环机械臂却抽搐乱甩、抓空气甚至猛撞桌面”**几乎是每位工程师的必经洗礼！
> 遇到该现象时，**千万不要盲目加大网络层数或加训 500 个 Epoch**——请严格按以下五级排查顺序逐项核对（99% 的 Bug 都藏在这五处）：

| 排查优先级 | 隐蔽 Bug 根因 | 典型作妖现象 | 1 分钟快速自检与根治方法 |
| :--- | :--- | :--- | :--- |
| **Top 1** | **归一化 / 反归一化区间错位或遗漏** | 机械臂固定死磕在某几个极端极限位置，或者动作幅度微弱到根本不动。 | 打印推理输出送入电机前的真实物理弧度值与训练集 `action` 范围核对；确保 `normalizer_stats.json` 的 `mode`（`minmax` vs `gaussian`）与 `ActionStateNormalizer` 严格一致；检查有没有对输出做了两次反归一化！ |
| **Top 2** | **RGB vs. BGR 通道顺序或 `[0,255]`/`[0,1]` 尺度反转** | 红木块在图像里变成了“蓝精灵”，策略盯着蓝色托盘当成木块去抓！ | 真机 OpenCV `cv2.VideoCapture` 读出的是 **`BGR`**，而 PyTorch/MuJoCo 期望 **`RGB`**！把送进网络前的第一帧图像用 `plt.imsave` 或写盘检查颜色是否正常；确认除以 `255.0` 在训练集与推理端完全一致。 |
| **Top 3** | **多视角相机 ID 互换或张量 `reshape` 撕裂** | 机械臂明明看着腕部相机画面却做出全局视角的平移躲避动作。 | 明确绑定 `top_cam` 与 `wrist_cam` 键名（真机必须用第 15 章 `udev` 固定 `/dev/cam_top` 与 `/dev/cam_wrist` 设备号，绝不能用随机漂移的 `video0/video2`）；严禁用 `img.reshape(3, H, W)` 替代 `np.transpose(img, (2, 0, 1))`！ |
| **Top 4** | **帧率节拍失步与观测-动作时间戳错位** | 机械臂动作总是像在“追自己的影子”，抓起前总在空气里震荡扑空。 | 训练采数如果是 `50Hz`（每帧间隔 `20ms`），部署推理也必须匹配等效物理步长！如果部署跑在 `10Hz` 却还按每步执行原始 `20ms` 微小增量，机械臂移动速度直接变成五分之一。使用第 16 章单调时钟动作块插值器严格对齐时间轴！ |
| **Top 5** | **旋转表示不连续或分布偏移（缺乏轻微探索噪声）** | 机械臂朝某个方向顺畅走着，忽然在 `±180°` 处反手旋转一整圈撞机；或稍微偏 1cm 就卡死。 | 永远不要用有 `±pi` 跳变或不连续的欧拉角作为末端动作回归目标（应采用关节空间角度、四元数或 6D 连续旋转表征 `rot_6d`）；采数时适度保留极微小的轨迹抖动或采用 RHC 重规划增强纠偏覆盖面。 |

---

## 本章小结与微练习

### 本章核心收获
1. 从条件期望数学本质剖析了为什么确定性回归会在绕障分叉路口导致 100% 碰撞，并理解了扩散策略通过学习概率得分场解决多模态分布的物理机制。
2. 推导并实现了前向闭合加噪（余弦/线性调度）、DDPM 100 步随机去噪以及将推理延迟压缩 10 倍的 DDIM 10 步确定性跳步采样。
3. 掌握了条件一维时序卷积 U-Net（`ConditionalUnet1D` + FiLM 调制）、EMA 影子权重与滚动时域控制（RHC）工程套路。
4. 建立了基于多随机种子（Lift/Place/Jerk/Latency）的科学定量评测体系以及具身策略五维排错清单。

### 动手微练习
1. **调小 DDIM 推理步数测试极限**：在 [ddpm_ddim_scheduler.py](../companion_src/ch13_diffusion/ddpm_ddim_scheduler.py) 中把 DDIM 步数从 `10` 降到 `5` 甚至 `3`，观察双峰绕障碰撞率与推理耗时的权衡拐点。
2. **消融 EMA 影子权重**：在 [train_diffusion_policy.py](../companion_src/ch13_diffusion/train_diffusion_policy.py) 第 289 行尝试分别用 `ema_policy` 和裸 `policy` 跑 10 回合闭环仿真评测，比较两者的平均平方 Jerk 抖动指标差异。
3. **刻意复现 Top 2 排错案例**：在 `evaluate_diffusion_closed_loop` 推理喂图时故意把 `obs["top_rgb"][:, :, ::-1]`（RGB 转成 BGR）喂给训练好的策略，观察机械臂是不是瞬间“眼瞎乱抓”，牢记通道检查铁律。
