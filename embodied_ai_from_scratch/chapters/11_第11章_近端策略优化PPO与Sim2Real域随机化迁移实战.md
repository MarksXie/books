# 第 11 章：近端策略优化 PPO 与 Sim2Real 域随机化迁移实战

在第 10 章末尾，我们看到纯蒙特卡洛策略梯度（REINFORCE）存在两大无法直接扛起机械臂工业控制大旗的缺陷：必须等整条轨迹结束才算总回报导致方差大；更重要的是，**学习率一旦稍微偏大，策略分布在一轮更新里迈出过猛的一步，就会坠入“差动作产生烂轨迹 → 烂轨迹继续教坏策略”的不可逆悬崖**！

**PPO（Proximal Policy Optimization，近端策略优化，Schulman et al., 2017）** 正是凭借“稳如磐石的信赖域裁剪约束 + 极其简洁的工程实现”，成为了从 OpenAI Five、ChatGPT RLHF 对齐到宇树四足机器狗奔跑、波士顿动力/斯坦福双臂灵巧手控制当之无愧的统治级强化学习基石算法。

本章将带您白盒吃透 **Actor-Critic + GAE 广义优势估计 + PPO-Clip 裁剪代理目标**，亲手为 `SO-100` 机械臂打造包含“质量/阻尼扰动、传感器噪声、1 步通信延迟队列与防抖振平滑惩罚”的 **Sim2Real 域随机化训练环境**，最终训练出能把末端精准贴到三维随机目标点的智能体，并将其**剥离冗余分支、导出为跨框架误差 `< 1e-5` 的工业标准 `.onnx` 模型**，为第 16 章烧录进 RK3568 边缘控制小脑铺平道路！

---

## 11.1 物理与工程直觉：为什么需要 GAE、Clipping 与 Sim2Real？

### 1. 为什么策略更新要戴上“紧箍咒”（信赖域裁剪）？

监督学习的训练数据是一成不变的硬盘静态图片：这轮步子迈大了损失上升，下一轮把步子调小退回来就行。
而在强化学习里，**策略网络自己就是数据采集器（On-Policy）**！如果某次梯度更新步子迈得太猛，把策略推到了一个糟糕的局部区域，那么下一轮采集回来的全是在桌面瞎撞的垃圾轨迹。拿着垃圾轨迹算出来的优势信号再也拉不回曾经的好策略，训练曲线瞬间断崖式暴跌（Strategy Collapse）！

Schulman 的天才想法是：**在更新步长上给新旧策略概率比值 $r_t(\theta) = \frac{\pi_\theta(a_t \mid s_t)}{\pi_{\theta_{\text{old}}}(a_t \mid s_t)}$ 套上一把 `[1 - 0.2, 1 + 0.2]` 的硬裁剪锁**——只要一次更新让某个动作的概率变化幅度超过 20%，多出来的梯度的奖励收益直接“削平归零”，逼着策略稳扎稳打、步步为营！

### 2. 从仿真走上真机的“现实鸿沟（Reality Gap）”

在纯理想 `MuJoCo` 里训出来的 100 分策略，一旦直接部署到真实塑料/铝合金 `SO-100` 机械臂上往往当场翻车：
- 仿真器里连杆质量是图纸理想值，真机上多了 3D 打印腕部相机支架和扎带配重；
- 仿真里读取 `qpos` 零噪声、零延迟；真机串口总线发指令过去再到机械转动至少滞后 `20ms`（相当于一个控制步），磁编码器还有量化抖动；
- 仿真里哪怕指令来回剧烈抽搐也能拿到高分，真机上连续高频正负满摆幅抽搐 10 秒钟就会把 `STS3215` 舵机齿箱扫平！

**Sim2Real 域随机化（Domain Randomization）** 的核心哲学极其霸道却极有效：**既然永远测不准真实世界精确到小数点后四位的物理参数，那就在仿真训练时每回合都疯狂随机篡改质量（±15%）、阻尼（±25%）、传感器噪声与通信延迟！** 逼得神经网络放弃投机取巧“记住某个理想参数”，被迫学会在各种糟糕恶劣物理条件下都稳得住的**鲁棒通用控制律**！

![图 11-1：PPO-Clip 裁剪代理目标、GAE 偏差-方差权衡与 Sim2Real 域随机化迁移闭环](../assets/images/ch11_ppo_clip_and_sim2real.svg)

---

## 11.2 本科数学白盒推导：GAE 优势估计与 PPO-Clip 目标函数

### 11.2.1 广义优势估计（GAE, Generalized Advantage Estimation）

回想第 10 章，定义状态动作优势函数 $A^\pi(s, a) = Q^\pi(s, a) - V^\pi(s)$。如何准确估计它？我们面临两难：
- **1-步时序差分（TD(0)）**：$\delta_t^V = r_t + \gamma V(s_{t+1}) - V(s_t)$。仅引入 1 步随机采样，**方差极低**；但如果价值网络 $V$ 还没训准，**偏差（Bias）很大**；
- **纯蒙特卡洛（MC）**：$G_t - V(s_t) = \sum_{l=0}^{\infty} \gamma^l \delta_{t+l}^V$。因为全是真实经历的回报相加，**零偏差**，但整条长轨迹叠加的噪声导致**方差爆炸**。

定义 $k$-步截断优势估计 $\hat{A}_t^{(k)} = \sum_{l=0}^{k-1} \gamma^l \delta_{t+l}^V$。Schulman 等人（2016）将从 $k=1$ 到 $\infty$ 的所有多步估计按指数衰减权重 $(1-\lambda)\lambda^{k-1}$ 加权平均，神奇地折叠成一个极其简洁的逆时间递推公式——**广义优势估计（GAE）**：

$$\hat{A}_t^{\text{GAE}(\gamma, \lambda)} = \sum_{l=0}^{\infty} (\gamma \lambda)^l \delta_{t+l}^V$$
$$\delta_t^V = r_t + \gamma (1 - d_t) V(s_{t+1}) - V(s_t), \qquad \hat{A}_t = \delta_t^V + \gamma \lambda (1 - d_t) \hat{A}_{t+1}$$

其中调节开关 $\lambda \in [0, 1]$ 优雅地掌控了偏差与方差的平滑过渡：
- $\lambda = 0$ 退化为纯 1-步 TD（低方差、高偏差）；
- $\lambda = 1$ 退化为纯蒙特卡洛（高方差、零偏差）；
- 具身连续控制工业黄金默认值：**$\gamma = 0.99,\ \lambda = 0.95$**！

> **关键细节：区分“物理死亡终止 `terminated`”与“时间步耗尽截断 `truncated`”！**
> 当回合仅仅因为达到最大步数 `max_episode_steps=120` 而被强行叫停（`truncated=True, terminated=False`）时，机械臂在物理上并没有结束，下一刻依然有价值 $V(s_{120})$！如果草率地把 `done = True` 当成价值归零（乘以 `0`），智能体会误以为靠近第 120 步时未来毫无价值从而学会在末段摆烂。正确做法是在 `truncated` 时刻把未完待续的折扣估计价值 $\gamma V(s_{\text{next}})$ 加回最终步奖励里做自举修正！

### 11.2.2 PPO-Clip 裁剪代理目标函数逐项解剖

设采集数据时使用的旧策略参数为 $\theta_{\text{old}}$。利用重要性采样，构造概率比率：

$$r_t(\theta) = \frac{\pi_\theta(a_t \mid s_t)}{\pi_{\theta_{\text{old}}}(a_t \mid s_t)} = \exp\big(\log \pi_\theta(a_t \mid s_t) - \log \pi_{\theta_{\text{old}}}(a_t \mid s_t)\big)$$

（注意代码里用对数相减再取 `exp`，避免概率小数直接相除产生浮点下溢！）

PPO 的核心战略损失函数（最小化负代理目标）定义如下：

$$L^{\text{CLIP}}(\theta) = -\mathbb{E}_t \Big[ \min\Big( r_t(\theta)\hat{A}_t,\ \text{clip}\big(r_t(\theta), 1 - \epsilon, 1 + \epsilon\big)\hat{A}_t \Big) \Big]$$

让我们分情况剥开 $\min$ 与 $\text{clip}$（通常取 $\epsilon = 0.2$）的精妙逻辑：
1. **当动作是个好动作（$\hat{A}_t > 0$）**：我们想增大它的概率即增大 $r_t(\theta)$。但一旦 $r_t(\theta) > 1 + \epsilon = 1.2$，第二项被钉死在 $1.2 \hat{A}_t$，而 $\min$ 函数恰好选中了这个被钉死的平台值——**斜率为 0，梯度归零**！停止继续贪婪地把概率拉向无穷；
2. **当动作是个坏动作（$\hat{A}_t < 0$）**：我们想压低它的概率即减小 $r_t(\theta)$。一旦 $r_t(\theta) < 1 - \epsilon = 0.8$，因为乘上了一个负数 $\hat{A}_t$，$(1-\epsilon)\hat{A}_t$ 反而比 $r_t \hat{A}_t$ 更大，于是 $\min$ 函数再次把更小的上限截断钉死在 $0.8 \hat{A}_t$——**同样阻止过度惩罚导致整个动作概率塌缩为零**；
3. **总优化目标三合一**：将策略裁剪损失、Critic 均方误差价值损失与最大熵探索正则项（鼓励策略在前期保持适当随机探索）合并优化：
   $$L^{\text{TOTAL}}(\theta, \phi) = L^{\text{CLIP}}(\theta) + c_1 \cdot \frac{1}{2}\big(V_\phi(s_t) - \hat{R}_t\big)^2 - c_2 \cdot \mathcal{H}\big(\pi_\theta(\cdot \mid s_t)\big)$$
   其中价值目标 $\hat{R}_t = \hat{A}_t + V_{\phi_{\text{old}}}(s_t)$，工业标准权重为 $c_1 = 0.5,\ c_2 = 0.005$。

### 11.2.3 稠密奖励塑形（Reward Shaping）的三大经典翻车案例

为什么在连续机械臂训练中直接设“走到目标 2cm 内给 +1，否则给 0”（稀疏奖励）几乎训不出来？因为 5 维关节随机探索撞中空间中直径 `4cm` 小球的概率低于万分之一！我们必须设计**稠密引导奖励**，同时避开以下三大翻车陷阱：
1. **陷阱一：“刷分不干活”（Reward Hacking）**：若每步只要靠近就给 `+dist_bonus`，又没有时间惩罚或负距离惩罚，机械臂会故意停在目标外 `3cm` 处来回微弱晃动吃利息就是不肯进终点（或拖满 120 步吃高额累加正分）。**解法**：用**势能差（Potential-Based Shaping）** $18.0 \times (d_{t-1} - d_t)$ 奖励净接近进展（走过去又退回来净收益严格为零！），再叠加绝对距离负惩罚 $-2.5 d_t$。
2. **陷阱二：“剧烈抽搐震颤”（Chattering）**：纯距离目标会激励策略每步把动作打满到 `±1.0` 锯齿形来回震荡。**解法**：加入动作幅值惩罚 $-0.015 \|\mathbf{a}_t\|^2$ 以及最核心的**二阶平滑惩罚（Jerk Penalty）$-0.035 \|\mathbf{a}_t - \mathbf{a}_{t-1}\|^2$**！
3. **陷阱三：“卡死局部最优”**：若控制动作能量惩罚权重设得太大（比如 `-2.0`），机械臂为了省电费干脆一动不动趴在原地摆烂！保持惩罚系数比距离推进收益低两个数量级是调参秘诀。

---

## 11.3 公式与代码逐行映射

### 11.3.1 Sim2Real 域随机化环境（`so100_reach_env.py`）

打开 [so100_reach_env.py](../companion_src/ch11_ppo/so100_reach_env.py)，核对四大核心工程设计：
1. **16 维物理状态观测与 5 维有界增量动作（第 41-42 行、149-162 行）**：
   观测向量拼接 `[q5 (rad), dq5 (rad/s), tcp_pos (m), target_pos - tcp_pos (m)]`；动作输出 `[-1, 1]^5` 经 `delta_q = exec_act * 0.055` 叠加到当前安全限位区间内的指令角 `self._cmd_q5` 上。
2. **物理参数域随机化（`_apply_domain_randomization`，第 111-138 行）**：
   每次 `reset()` 先从备份的标称参数 `_nominal_body_mass` 与 `_nominal_dof_damping` 还原（防止多次乘法产生指数漂移！），然后随机乘以 `[0.85, 1.15]`（质量 ±15%）和 `[0.75, 1.25]`（关节阻尼 ±25%），并**务必调用 `mujoco.mj_setConst(self.sim.model, self.sim.data)`** 重新计算子树质心与等效惯量常数！
3. **1 步通信与机电延迟队列（第 103 行、215-221 行）**：
   使用 `deque(maxlen=2)` 缓冲动作：当前第 $t$ 步下发的 `clipped_act` 塞进队尾，实际送入 MuJoCo 执行的是上一拍存放在队首的 `self._action_delay_queue[0]`，逼真模拟真实串口控制滞后！
4. **观测噪声注入（第 155-158 行）**与 **六项精雕细琢的稠密奖励函数（第 234-243 行）**。

### 11.3.2 分离双塔 ActorCritic、GAE 与 PPO-Clip（`ppo_agent.py`）

打开 [ppo_agent.py](../companion_src/ch11_ppo/ppo_agent.py)，对照 CleanRL / OpenAI 级别的标准细节：
- **正交初始化 + 末层小增益（第 29-34 行、70-85 行）**：
  隐藏层正交增益 `sqrt(2.0)`，而策略均值输出头 `actor_mean` 增益故意设为 `0.01`，保证训练刚起步时机械臂动作近似零均值轻柔试探，绝不一上电就胡乱甩飞！
- **独立双塔（第 70-85 行）**：Actor 和 Critic 完全不共享 MLP 底层权重，避免大幅度震荡的价值回归梯度污染精细的策略网络特征；
- **GAE 逆向递推（`RolloutBuffer.compute_gae`，第 168-187 行）**：
  ```python
  # companion_src/ch11_ppo/ppo_agent.py 第 181-187 行
  for t in reversed(range(n)):
      next_val = last_value if t == n - 1 else float(self.values[t + 1].item())
      mask = float(self.non_terminals[t].item())
      delta = float(self.rewards[t].item()) + gamma * next_val * mask - float(self.values[t].item())
      gae = delta + gamma * gae_lambda * mask * gae
      self.advantages[t] = gae
  self.returns[:n] = self.advantages[:n] + self.values[:n]
  ```
- **Mini-batch 优势标准化与裁剪更新（`PPOAgent.update`，第 255-285 行）**：
  计算 `ratio = torch.exp(new_logp - b_old_logp[mb_idx])`，执行 `(mb_adv - mb_adv.mean()) / (mb_adv.std(unbiased=False) + 1e-8)` 标准化，算完裁剪损失与价值损失后，调用 `nn.utils.clip_grad_norm_(self.ac.parameters(), 0.5)` 防止个别异常批次炸毁梯度！并额外监测 `approx_kl` 与 `clip_frac` 诊断训练健康度。

### 11.3.3 截断自举、ONNX 导出与跨框架精度对齐（`train_and_eval_ppo.py` & `export_verify_onnx.py`）

- 在 [train_and_eval_ppo.py](../companion_src/ch11_ppo/train_and_eval_ppo.py) 第 172-177 行，精准处理了 `if truncated and not terminated:` 时的末步自举价值补偿，并同时生成 `checkpoints/ppo_reach_actor_critic.pt` 与 `checkpoints/ppo_reach_normalizer.json`；
- 在 [export_verify_onnx.py](../companion_src/ch11_ppo/export_verify_onnx.py) 中，用 `DeterministicActorOnnxWrapper` 彻底剥离训练期才用的 `Critic` 与高斯采样分支 `Normal(mean, std)`，仅导出确定性前向图 `torch.tanh(self.mean_head(self.backbone(obs)))` 到 `opset_version=17` 的 `.onnx` 文件，并用 `onnxruntime` 校验 16 组输入最大误差 `< 1e-5`！

---

## 11.4 仿真与工程实操闭环

### 步骤 1：验证环境封装与 Sim2Real 域随机化自检

```bash
[Host-Ubuntu]$ cd ~/embodied-ws/companion_src
[Host-Ubuntu]$ uv run python ch11_ppo/so100_reach_env.py
```

确认观测维度为 `16`、质量扰动系数在 `[0.85, 1.15]` 之间变化且无任何报错。

### 步骤 2：在域随机化环境下训练 PPO 触达策略

```bash
# 快速冒烟跑通全链路 (约数秒完成权重与归一化器保存)
[Host-Ubuntu]$ uv run python ch11_ppo/train_and_eval_ppo.py --quick

# 完整收敛训练 (40,960 ~ 81,920 步，建议在 Win11 RTX 4060 沙盒或 Y7000 GTX 1060 运行)
[Win11-GPU-Sandbox]> python ch11_ppo/train_and_eval_ppo.py --total-steps 81920
```

**训练诊断仪表盘解读**：
- 盯紧打印出来的 `kl`（近似 KL 散度）：健康范围应在 **`0.005 ~ 0.03`** 之间；如果大于 `0.1`，说明学习率太高导致策略剧烈抖动；
- 随着更新轮次推进，`avg_return` 稳步攀升，在完整 8 万步训练后，末端平均残余距离稳步收敛到 **`< 15 mm`** 量级，成功率突破 `90%+`！
- 试着加上 `--no-domain-rand` 对比训练一次，再把两者权重分别放到有噪声+延迟的真机等价测试集上跑一跑，立刻直观感受到开启 Sim2Real 域随机化带来的抗干扰韧性！

### 步骤 3：导出 `.onnx` 并完成 PyTorch vs. ONNX Runtime 跨框架精度核验

```bash
[Host-Ubuntu]$ uv run python ch11_ppo/export_verify_onnx.py
```

您将看到静态计算图检查与 `16` 组随机输入在 `CPUExecutionProvider` 下的核验全部通过，最大绝对误差通常在 **`1e-7 ~ 1e-6`** 量级（远优于 `1e-5` 门禁红线）！生成的 `ch11_ppo/checkpoints/ppo_reach_actor.onnx` 与 `ppo_reach_normalizer.json` 已经可以直接拷贝给第 16 章 RK3568 C++17 引擎加载！

---

## 11.5 工业避坑与安全红线：强化学习上真机的最后一道防线

1. **为什么真机部署时必须剥离随机噪声采样、仅用均值 $\mu_\theta(s)$？**
   训练期为了探索未知状态空间，我们从 $\mathcal{N}(\mu, \sigma^2)$ 中采样随机动作；但到了物理真机上，任何额外的高斯随机抖动都会直接转化为舵机齿轮的高频机械冲击！`DeterministicActorOnnxWrapper` 只保留确定性均值分支正是工业标配。
2. **绝不可遗漏观测标准化（`ActionStateNormalizer`）的一致性保存**：
   在 [train_and_eval_ppo.py](../companion_src/ch11_ppo/train_and_eval_ppo.py) 中，`ppo_agent` 吃进网络的永远是经 `normalizer.normalize_state(obs)` 缩放后的标准观测！很多工程师把 `.onnx` 拷去 C++ 后忘了把训练时锁定下来的 `state_mean` 与 `state_std` 一并导出，直接把原始弧度/米喂进 ONNX 模型——结果网络输出全盘失控满屏乱甩！
3. **奖励函数只是辅助训练，物理安全必须交由硬件和 C++ 硬护栏兜底**：
   即使你在奖励函数里写了一万条碰撞惩罚，神经网络依然可能因为遇到了训练没见过的角落状态而输出极限动作。**永远不要用强化学习软惩罚替代第 16 章的 `SafetyGuard` 硬限位钳位与角速度斜率限制！**

---

## 本章小结与微练习

### 本章核心收获
1. 推导并掌握了结合多步与单步优势的广义优势估计（GAE）及 `terminated` vs `truncated` 的边界自举修正；吃透了 PPO-Clip 裁剪代理目标抑制策略崩溃的机制。
2. 学会了用势能推进、绝对距离与二阶动作平滑惩罚（Jerk Cost）设计无作弊、不抖振的机械臂连续控制奖励函数。
3. 亲手搭建了包含连杆质量/阻尼随机化、编码器噪声及 1 步通信延迟队列的 Sim2Real 仿真环境，完成了 PPO 训练。
4. 打通了“PyTorch `.pt` 训练 → 确定性 Actor 剥离 → `opset 17` ONNX 导出 → ORT 精度误差 `< 1e-5` 校验”的边缘部署上游闭环。

### 动手微练习
1. **感受没有 Jerk 惩罚的危害**：在 [so100_reach_env.py](../companion_src/ch11_ppo/so100_reach_env.py) 第 237-238 行把 `ctrl_cost` 和 `jerk_cost` 临时注释设为 `0.0`，用 `--total-steps 40960` 重新训练并观察每步关节动作增量变化幅度是否变得剧烈震颤。
2. **消融 Sim2Real 域随机化**：分别用开启域随机化与 `--no-domain-rand` 训出两个模型，然后在 `SO100ReachEnv(enable_domain_rand=True)`（更重的连杆质量与 1 步延迟）下运行 20 回合评测，比较两者的成功率落差。
3. **验证 `ActionStateNormalizer` 缺失的灾难**：写一段 10 行测试脚本，故意不经过 `normalizer.normalize_state(obs)` 而把原始 `obs` 直接送进导出的 `ppo_reach_actor.onnx`，观察动作输出是不是立刻饱和卡死在 `±1.0` 边界。
