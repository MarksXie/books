# 第 9 章：Transformer 自注意力机制与序列动作表征地基

在第 8 章，我们用卷积网络（ResNet）教会了机械臂“看懂当前这一帧画面”。但在真实桌面任务中，只看单帧静止照片远远不够：
- 假设桌上摆着一个半满的水杯，腕部相机看到手正在杯子上方悬停——单凭这一张照片，您能判断机械臂是**刚要落下去抓取杯子**，还是**已经抓完放下正准备撤回**？单帧静态画面丢失了时间维度上的速度、动量与任务历史上下文（非马尔可夫性）！
- 更进一步：当我们迈向第 12 章 ACT、第 13 章扩散策略和第 14 章 VLA 视觉-语言-动作大模型时，所有的传感器模态——**腕部相机图块、全局相机图块、自然语言指令词元、本体 6 轴关节角以及未来 16～50 步动作序列**——都必须统一编码为序列 Token，送进同一个万能架构中做跨模态信息融合：**Transformer**！

本章严守“零黑盒”准则：**绝不调用 `torch.nn.MultiheadAttention` 或 `torch.nn.TransformerEncoderLayer`**，完全用最底层的 `nn.Linear` 和矩阵乘法 `@` 从零手搓全套 Transformer 核心组件与视觉 ViT 分块编码器，并用它直接同台竞技“并行动作块预测（Action Chunking）”与“自回归逐步生成（GPT 范式）”。

---

## 9.1 物理与工程直觉：模糊键值检索、全局交互与 Token 化一切

### 1. 循环网络（RNN/LSTM）的串行瓶颈与长程遗忘

在 Transformer（Vaswani et al., 2017）诞生之前，处理机器人时间序列的主流工具是 RNN / LSTM：第 $t$ 步的隐藏状态 $\mathbf{h}_t$ 必须等第 $t-1$ 步算完 $\mathbf{h}_{t-1}$ 才能动工。这种强串行依赖不仅把现代 GPU 数千个 CUDA 核心的并行算力憋成“单核蠕行”，而且经过 50 个时间步后，第 1 步记住的视觉线索早已被后续层层覆盖遗忘殆尽。

Transformer 干了一件看似疯狂却极其优雅的事：**彻底砍掉循环记忆，让序列里的任意两个位置（无论间隔 1 步还是 1000 步）直接建立一步直达的“点对点信息高速公路”**！

### 2. 用“数据库模糊检索”直觉理解 Q、K、V 自注意力

您可以把自注意力机制（Self-Attention）类比成一次**可微分软字典查询**：
- 传统 Python 字典 `db[query]` 是硬匹配：只有 `query == key` 才返回唯一的 `value`；
- 在自注意力中，序列中的每一个 Token $i$ 都会派生出三个向量：
  - **Query（$\mathbf{q}_i$，“我要找什么？”）**：例如“未来第 5 步动作查询 Token”发出提问：“红色木块现在在哪里？上一帧手腕在往哪边移动？”
  - **Key（$\mathbf{k}_j$，“我身上贴着什么标签？”）**：例如“全局相机右上角图像块”贴着标签：“我是红木块边缘像素，位于右上象限”；
  - **Value（$\mathbf{v}_j$，“我真正携带的内容载荷是什么？”）**：例如携带了木块的精细空间偏移特征。

Query 与所有 Key 做点积衡量相似度，经过 `softmax` 归一化成一组总和为 1 的概率权重，再把所有人的 Value 加权混合提取出来——**一步融合多模态信息，全程高度并行矩阵乘法！**

![图 9-1：多模态具身 Token 拼接（ViT 16x16 图像块 + 本体关节状态 + 动作查询）与 Pre-LN Transformer 架构](../assets/images/ch09_transformer_multimodal_tokens.svg)

---

## 9.2 本科数学白盒推导：缩放点积、$\sqrt{d_k}$ 方差证明与因果掩码

### 9.2.1 缩放点积注意力与为何必须除以 $\sqrt{d_k}$ 的严格概率证明

设输入序列矩阵为 $X \in \mathbb{R}^{L \times d_{\text{model}}}$（忽略 Batch 维 $B$）。通过三个独立线性变换生成查询矩阵 $Q = X W_Q$、键矩阵 $K = X W_K$、值矩阵 $V = X W_V$（每个注意力头的特征维度为 $d_k$）。标准**缩放点积注意力（Scaled Dot-Product Attention）**定义如下：

$$\text{Attention}(Q, K, V) = \text{softmax}\left(\frac{Q K^T}{\sqrt{d_k}} + M\right) V$$

**为什么一定要在分子除以 $\sqrt{d_k}$，而不是直接 $\text{softmax}(Q K^T)$？**
让我们用大一概率论与数理统计做个两行白盒证明：
假设向量 $\mathbf{q}, \mathbf{k} \in \mathbb{R}^{d_k}$ 的每个分量相互独立，均服从均值为 $0$、方差为 $1$ 的标准分布（即 $\mathbb{E}[q_i] = \mathbb{E}[k_i] = 0,\ \text{Var}(q_i) = \text{Var}(k_i) = 1$）。考察它们的点积 $s = \sum_{i=1}^{d_k} q_i k_i$：
1. 期望：$\mathbb{E}[s] = \sum_{i=1}^{d_k} \mathbb{E}[q_i]\mathbb{E}[k_i] = 0$；
2. 方差：因为各项独立且 $\text{Var}(q_i k_i) = \mathbb{E}[q_i^2]\mathbb{E}[k_i^2] - 0 = 1 \times 1 = 1$，因此：
   $$\text{Var}(s) = \sum_{i=1}^{d_k} \text{Var}(q_i k_i) = d_k \quad \Longrightarrow \quad \text{std}(s) = \sqrt{d_k}$$

**灾难推演**：当特征维度 $d_k = 64$ 时，未缩放点积的标准差高达 $\sqrt{64} = 8$（方差为 `64`），数值动辄落在 $[-20, +20]$！对于指数函数 `softmax` 来说，$e^{20}$ 与 $e^5$ 相差数百万倍，输出概率瞬间变成接近 `[1.0, 0.0, 0.0, ...]` 的硬独热脉冲。查一下 `softmax` 导数公式 $\frac{\partial p_i}{\partial z_j} = p_i(\delta_{ij} - p_j)$：当 $p_i \to 1$ 或 $p_i \to 0$ 时，**梯度严格归零（Softmax 梯度饱和死区）**！
一旦除以 $\sqrt{d_k}$，方差立刻恒定回归为 $\text{Var}(s / \sqrt{d_k}) = \frac{d_k}{d_k} = 1.0$，网络一上电就处于梯度最健康充沛的黄金线性区！

### 9.2.2 多头注意力（Multi-Head）与 Pre-LN 残差稳定骨架

- **多头注意力（MHA）**：只用一套 $(Q, K, V)$ 就像只派一名观察员，一次注意力往往被距离最近的目标吸走。把 $d_{\text{model}} = 128$ 切分成 $h = 4$ 个独立子空间（每个头 $d_k = 32$），头 1 可以专门紧盯夹爪与红木块对齐度，头 2 专注追踪过去 3 帧的运动速度趋势，头 3 紧盯目标指令向量，最后拼接后过 $W_O$ 融合成一体：
  $$\text{MultiHead}(Q, K, V) = \text{Concat}(\text{head}_1, \dots, \text{head}_h) W_O$$
- **为什么现代大模型（ACT / SmolVLA / LLaMA）全改用 Pre-LN？**
  2017 年原论文采用 Post-LN（`LayerNorm(x + MHA(x))`），第 8 章提到的恒等矩阵梯度高速路会被串在主干上的 `LayerNorm` 阻断，导致深层模型训练极其依赖漫长脆弱的学习率 Warmup。而 **Pre-LN** 把归一化放在支路入口：
  $$\mathbf{h} = \mathbf{x} + \text{MHA}(\text{LN}_1(\mathbf{x})), \qquad \mathbf{y} = \mathbf{h} + \text{FFN}(\text{LN}_2(\mathbf{h}))$$
  主干 `x -> h -> y` 恢复成绝对畅通无阻的直连加法高速路，训练稳定性提升一个数量级！

### 9.2.3 因果掩码（Causal Mask）与正余弦绝对位置编码

1. **为什么自注意力天然“不分前后顺序”？**
   把输入 Token 序列第 1 步和第 8 步对调一下位置，只要不加位置信息，Attention 的计算集合置换不变（Permutation Equivariant），输出也会仅仅对调一下位置。但机器人动作必须严格区分 $t-1$ 和 $t$！
   Vaswani 等人在特征维度按几何波长叠加正余弦波：
   $$PE_{(pos, 2i)} = \sin\left(\frac{pos}{10000^{2i/d_{\text{model}}}}\right), \qquad PE_{(pos, 2i+1)} = \cos\left(\frac{pos}{10000^{2i/d_{\text{model}}}}\right)$$
   利用中学三角和差化积公式 $\sin(\alpha+\beta), \cos(\alpha+\beta)$，任意偏移 $\Delta$ 后的位置编码 $PE_{pos+\Delta}$ 都是 $PE_{pos}$ 的**线性旋转矩阵变换**——这让注意力点积天然学会捕捉相对时间差 $\Delta t$！
2. **因果掩码（Causal Mask）**：
   在自回归语言模型或逐步滚动序列生成训练中，为了并行计算（Teacher-Forcing），所有 $L$ 步同时塞进网络。为防止时刻 $i$ 偷看未来 $j > i$ 的真值答案，在矩阵 $M$ 的严格上三角区域（$j > i$）填入 $-\infty$：因为 $e^{-\infty} = 0$，未来所有 Token 的注意力权重在 `softmax` 后**绝对精确归零**！

### 9.2.4 ViT 图像切块（Patchify）公式与多模态具身算力账本

怎么把第 8 章的二维相机图片直接变成一串与关节角、文字平起平坐的 1D Token？
Vision Transformer（Dosovitskiy et al., 2020）提出极其干脆的切块法：把 $(C, H, W) = (3, 128, 128)$ 图像按 $P \times P = 16 \times 16$ 网格切分成 $N = (128/16)^2 = 64$ 个互不重叠的小方块。每个小方块有 $3 \times 16 \times 16 = 768$ 个像素数字，直接乘以一块线性投影矩阵 $E \in \mathbb{R}^{768 \times d_{\text{model}}}$，瞬间变成 64 个视觉 Token，加上二维空间位置编码后，直接与 6 轴关节角 Token、自然语言 Token 拼接送入同一个 Transformer！

**具身控制工程师必算的一笔算力账：$O(L^2 d)$ 二次方瓶颈**
观察公式 $\text{softmax}\left(\frac{QK^T}{\sqrt{d_k}}\right)V$：当序列总长度为 $L$ 时，矩阵乘 $Q K^T$ 必须算出所有 Token 两两配对的注意力得分矩阵，时间复杂度与中间显存占用都严格正比于 **$O(L^2)$**！
让我们在 `SO-100` 双相机桌面系统里算一笔实账：
- 如果不切分直接把原始 $96\times 96$ 像素当序列，长度 $L = 9,216$，则 $L^2 \approx 8.5 \times 10^7$——一张 `GTX 1060` 直接在第一层卡死；
- 改用 $16\times 16$ 分块（Patchify）后，单路 `96×96` 仅产生 $6 \times 6 = 36$ 个视觉 Token，双视角（`top_cam` + `wrist_cam`）共 $72$ 个，加上 `12` 个自然语言 Token 和 `1` 个本体关节状态 Token，总前缀长度仅 **$L = 85$**！此时注意力矩阵仅仅只有 $85 \times 85 = 7,225$ 个浮点数，就算在四核 ARM `RK3568` 上也能毫秒级飞速算完；
- **更进一步的工程加速红线（KV-Cache 复用）**：在后续第 13 章扩散策略（DDIM 10 步去噪）与第 14 章流匹配 VLA（Euler 8 步积分）中，多模态前缀 `[视觉 + 语言 + 本体]` 的 $K$ 和 $V$ 矩阵在连续 $8\sim 10$ 次去噪步里纹丝不动！只需把多模态骨干提前算好并缓存为 `context_memory`（等价 KV-Cache），循环内仅让长度为 $H=16$ 的动作 Query 通过交叉注意力（Cross-Attention）去查这张缓存表，计算量直接狂降一个数量级！

---

## 9.3 公式与代码逐行映射

### 9.3.1 全白盒组件（`mini_transformer.py`）

打开 [mini_transformer.py](../companion_src/ch09_transformer/mini_transformer.py)，对照四大核心类：
1. **`ScaledDotProductAttention`（第 28-67 行）**：
   第 48-58 行完整实现了缩放点积与下三角因果掩码：
   ```python
   # companion_src/ch09_transformer/mini_transformer.py 第 47-58 行
   d_k = q.size(-1)
   scale = 1.0 / math.sqrt(float(d_k))
   scores = (q @ k.transpose(-2, -1)) * scale  # (B, H, L_q, L_k)

   if causal:
       l_q, l_k = scores.size(-2), scores.size(-1)
       future_mask = torch.triu(
           torch.ones((l_q, l_k), dtype=torch.bool, device=scores.device),
           diagonal=1,
       )
       scores = scores.masked_fill(future_mask, float("-inf"))
   ```
2. **`MultiHeadAttention`（第 70-111 行）**：
   用四个独立的 `nn.Linear(d_model, d_model)` 构建 `w_q, w_k, w_v, w_o`，通过 `_split_heads` 将 `(B, L, d_model)` 变形转置为 `(B, num_heads, L, head_dim)`，并行算出多头后再 `_merge_heads`。请注意第 98 行支持 `x_kv: Tensor | None = None`：**当 `x_kv is None` 时是自注意力（Self-Attention）；传入编码器特征作为 `x_kv` 时即无缝化身为第 12 章 ACT 解码器核心的交叉注意力（Cross-Attention）！**
3. **`TransformerEncoderBlock`（第 137-170 行）**：严格执行 Pre-LN + GELU FFN 残差骨架；
4. **`PatchEmbedViT`（第 173-233 行）**：第 213-221 行的 `extract_raw_patches` 用纯 `view` 与 `permute(0, 2, 4, 1, 3, 5)` 显式展示 $128\times 128$ 像素如何被严丝合缝切分成 `64` 个 `768` 维向量。

### 9.3.2 并行动作块 vs. 自回归逐步预测（`seq_trajectory_pred.py`）

打开 [seq_trajectory_pred.py](../companion_src/ch09_transformer/seq_trajectory_pred.py)，这是为第 12 章 ACT 和第 14 章 VLA 提前搭建的序列动作预测双原型实验：
- **范式 A：`ActionChunkTransformer`（第 82-137 行，并行动作块预测）**：
  创造性地把序列拼接为 `[8 个带噪历史观测 Token] + [1 个目标特征 Token] + [16 个可学习未来动作查询 Token action_queries]`（共 25 个 Token），开启双向注意力 `causal=False`，**仅需单次前向传播，末尾 16 个 Query 槽位一次性并行吐出未来 16 步完整平滑轨迹 `(B, 16, 5)`**！且我们在第 258-260 行特意添加了速度连续平滑辅助损失 `0.25 * mse(vel_pred, vel_true)`，让整段动作块联合平滑优化；
- **范式 B：`AutoregressiveTrajectoryTransformer`（第 140-194 行，GPT 因果自回归）**：
  训练时用 `causal=True` 一步到位（Teacher-Forcing）；推理测试时 `rollout_autoregressive` 必须写一个 `for _ in range(16)` 循环，每预测出一步 `next_q` 就把它塞回输入末尾再算一遍整条序列——不仅推理延迟陡增，而且每一步的微小预测误差都会立刻作为“新历史”喂给下一步导致轨迹漂移！

---

## 9.4 仿真与工程实操闭环

### 实验 1：白盒 Transformer 数学定理与方差稳定性自检

```bash
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src
[Host-Ubuntu]$ uv run python ch09_transformer/mini_transformer.py
```

脚本会直接输出三项硬核定量诊断结果：
1. **$\sqrt{d_k}$ 缩放验证（$d_k = 64$）**：未缩放 `Q @ K^T` 的方差实测约为 `64.0`，而除以 $\sqrt{64}=8$ 后方差精准落在 **`1.0` 附近**（断言 `[0.85, 1.15]`）；
2. **因果掩码防穿越检验**：将序列第 `8~15` 步输入剧烈篡改 `+100.0`，验证开启 `causal=True` 后第 `0~7` 步输出的最大绝对差异为 **`0.000e+00`**（严格阻断未来信息泄露）；
3. **ViT 分块检验**：输入 `(4, 3, 128, 128)` RGB 帧，确认输出全局特征 `[CLS]` `(4, 128)` 与 `64` 个 `16×16` 视觉 Tokens `(4, 64, 128)`。

### 实验 2：并行 Action Chunking vs. 自回归逐步生成同台打擂

```bash
# 快速冒烟 (10 Epochs)
[Host-Ubuntu]$ uv run python ch09_transformer/seq_trajectory_pred.py --quick

# 完整 40 Epochs 对比实验
[Host-Ubuntu]$ uv run python ch09_transformer/seq_trajectory_pred.py --epochs 40
```

在完整运行对比报告中，您可以清晰地观察到具身智能领域为什么几乎全员抛弃“逐步自回归预测连续关节角”而拥抱 **Action Chunking（并行动作块）**：
1. **推理速度碾压**：`ActionChunkTransformer` 单次前向即可并行输出未来 16 步，耗时往往只有 16 次循环自回归的 **1/8 ～ 1/12**；
2. **复合误差显著更低**：自回归由于一步偏导致步步偏（Exposure Bias），末端第 16 步终点偏差与整段轨迹 RMSE 明显劣于并行动作块；
3. **动作急动度（Jerk）更平滑**：并行联合优化输出的一整块轨迹，相邻步速度与加速度自然丝滑，远少震颤毛刺。

---

## 9.5 工业避坑与安全红线：Transformer 具身落地的五大细节

1. **千万别忘了 `.contiguous()` 再 `.view()`**：
   在 `_merge_heads`（`mini_transformer.py` 第 93 行）以及图像分块 `permute` 后，PyTorch 只是修改了张量步长（Stride）元数据，底层内存并非按新维度连续排列！如果直接调用 `.view(...)` 会立刻抛出 `RuntimeError: view size is not compatible with input tensor's size and stride`；或者一旦强行传给底层 C++/ONNX 指针会导致读错数据。务必养成 `transpose/permute` 后显式接 `.contiguous()`（或统一使用 `.reshape()`）的习惯。
2. **切勿直接从标准正弦 `PE` 外推超长序列，且 ViT 空间位置编码要匹配分辨率**：
   本例 `PatchEmbedViT` 针对 `128×128` 分辨率注册了 `1 + 64` 个可学习 `pos_embed`。一旦在部署时把相机分辨率换成了 `256×256`（产生 `256` 个块），模型会因为形状不匹配直接崩溃（若真需要跨分辨率迁移，必须对二维空间网格做双三次插值重采样）。
3. **区分“训练时 Teacher-Forcing 假低 Loss”与“闭环 Rollout 真实误差”**：
   在自回归实验里你会注意到一个极具欺骗性的现象：训练时 `AutoregressiveTrajectoryTransformer` 的 Teacher-Forcing Loss 降得甚至比并行动作块还快还低！但一到没有标准答案喂给它的真机闭环推演阶段，误差立刻爆表。**永远不要拿单步 Teacher-Forcing 训练集 Loss 当作具身策略好坏的评判标准，必须做闭环多步 Rollout 评测！**

---

## 本章小结与微练习

### 本章核心收获
1. 从零用基础矩阵乘法手写了 `ScaledDotProductAttention`、`MultiHeadAttention`（含自注意与交叉注意接口）、`SinusoidalPositionalEncoding`、Pre-LN `TransformerEncoderBlock` 与显式切块 `PatchEmbedViT`。
2. 用数学方差证明并实验验证了 $\frac{1}{\sqrt{d_k}}$ 防止 Softmax 梯度饱和的本质，以及上三角 $-\infty$ 因果掩码严防未来信息泄露的机制。
3. 通过五次多项式带噪轨迹预测对比实验，亲证了并行动作块（Action Chunking）在推理延迟、轨迹平滑度（Jerk）与抑制复合误差上全面优于自回归单步滚动，为第三部分的 ACT 与 VLA 奠定了直接架构骨架。

### 动手微练习
1. **可视化提取注意力权重矩阵**：调用 `MultiHeadAttention(..., return_weights=True)`，打印 `ActionChunkTransformer` 某一层中第 16 个查询 Token 对前 8 个历史观测 Token 以及目标 `Goal_Token` 的注意力权重分布，看看模型是不是把高权重分配给了最近时刻 $t$ 和目标 Token。
2. **把视觉 ViT 与动作块预测拼在一起**：参考 `PatchEmbedViT` 返回 `(B, 64, d_model)` 视觉 Token 的方式，思考如果把第 8 章的 `top_cam` RGB 图像切块送入 `ActionChunkTransformer` 的序列前端，只需要改动哪几行代码就能立刻升级成一个多模态视觉-动作块 Transformer？
3. **测试去掉 `1/sqrt(d_k)` 的训练后果**：临时把 `ScaledDotProductAttention` 第 48 行的 `scale` 改成 `1.0`，并将 `d_model` 放大到 `512`（`d_k=128`），观察 `seq_trajectory_pred.py` 的初始收敛速度与梯度变化。
