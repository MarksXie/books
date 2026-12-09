# 分章经典文献、里程碑论文与权威开源工程导读库（References）

本书坚持**「先用本科数学与零黑盒代码亲手造出轮子，再回头俯瞰顶会原版论文」**的教学路线。当您读完本书对应章节并跑通 `companion_src/` 中的代码后，原本满篇陌生符号的机器人学与具身智能经典论文将变得像读普通技术博客一样通透。以下为全书各章严格溯源的真实权威文献与开源基准项目。

---

## 第一部分：机器人运动学、动力学、控制与规划（第 2～6 章）

1. **Lynch, K. M., & Park, F. C. (2017).** *Modern Robotics: Mechanics, Planning, and Control*. Cambridge University Press.
   - **对应章节**：第 2、3、4、6 章。
   - **导读价值**：现代机器人学最伟大的教材（无出其右）。本书第 2 章的 $SO(3)/SE(3)$ 刚体变换与第 3 章抛弃繁琐 D-H 表、改用清爽直观的**旋量与指数积（PoE, Product of Exponentials）**正运动学推导，均直接对齐该书的现代旋量几何体系。
2. **Buss, S. R. (2004).** *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods*. IEEE Journal of Robotics and Automation (Survey).
   - **对应章节**：第 3 章（3.4 节）。
   - **导读价值**：把奇异位形附近雅可比伪逆发散的原因，以及**阻尼最小二乘法（Damped Least Squares, DLS / Levenberg-Marquardt）** $\Delta \mathbf{q} = J^T(JJ^T + \lambda^2 I)^{-1}\mathbf{e}$ 讲得最透彻的经典综述。
3. **Hogan, N. (1985).** *Impedance Control: An Approach to Manipulation: Part I—Theory*. Journal of Dynamic Systems, Measurement, and Control, 107(1), 1–7.
   - **对应章节**：第 4 章（4.5 节）。
   - **导读价值**：柔顺力控领域的开山之作。首次指出机器人在与物理环境接触时，不应强行控制死板的位置或纯力，而应控制位置偏差与接触力之间的动态力学阻抗关系（虚拟弹簧阻尼器）。
4. **Katz, B., Di Carlo, J., & Kim, S. (2019).** *Mini Cheetah: A Platform for Pushing the Limits of Dynamic Quadruped Control*. IEEE International Conference on Robotics and Automation (ICRA).
   - **对应章节**：第 4 章（4.6 节）与第 15 章（15.4 节）。
   - **导读价值**：麻省理工学院开源的四足机器狗硬件与关节驱动器论文，确立了当今全球国产与开源准直驱行星关节电机事实标准的 **CAN 总线 MIT 五参数混合力控协议**。
5. **Tsai, R. Y., & Lenz, R. K. (1989).** *A New Technique for Fully Autonomous and Efficient 3D Robotics Hand/Eye Calibration*. IEEE Transactions on Robotics and Automation, 5(3), 345–358.
   - **对应章节**：第 6 章（6.3 节）。
   - **导读价值**：定义了手眼标定最经典的刚体变换方程 $AX = XB$ 及其两步线性求解范式。
6. **Kuffner, J. J., & LaValle, S. M. (2000).** *RRT-Connect: An Efficient Approach to Single-Query Path Planning*. IEEE International Conference on Robotics and Automation (ICRA).
   - **对应章节**：第 6 章（6.4 节）。
   - **导读价值**：工业界 MoveIt 等运动规划框架最常用的默认算法论文——从起点和目标位姿同时生长两棵随机搜索树并贪心双向奔赴连接，在 6 维机械臂关节空间中毫秒级寻路。
7. **Todorov, E., Erez, T., & Tassa, Y. (2012).** *MuJoCo: A Physics Engine for Model-Based Control*. IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS).
   - **对应章节**：贯穿全书（第 1～16 章）。
   - **导读价值**：DeepMind 收购并全面开源（Apache-2.0）的多关节接触动力学物理引擎原论文，解释了其广义坐标动力学（`mj_forward` / `mj_inverse`）与凸优化软接触模型的底层原理。

---

## 第二部分：深度学习架构地基（第 7～9 章）

8. **Rumelhart, D. E., Hinton, G. E., & Williams, R. J. (1986).** *Learning representations by back-propagating errors*. Nature, 323(6088), 533–536.
   - **对应章节**：第 7 章。
   - **导读价值**：反向传播算法奠基文献。配合本书第 7 章 200 行 `tiny_autograd.py` 对照阅读，彻底打通标量链式法则到矩阵转置乘法的映射。
9. **He, K., Zhang, X., Ren, S., & Sun, J. (2016).** *Deep Residual Learning for Image Recognition* (`ResNet`). IEEE Conference on Computer Vision and Pattern Recognition (CVPR).
   - **对应章节**：第 8 章（8.2 节）。
   - **导读价值**：计算机视觉里程碑。至今 ResNet-18 / ResNet-34 仍是具身模仿学习（如 ACT 与 Diffusion Policy）在消费级硬件上最稳健高效的视觉特征主干网络。
10. **Vaswani, A., et al. (2017).** *Attention Is All You Need* (`Transformer`). Advances in Neural Information Processing Systems (NeurIPS).
    - **对应章节**：第 9 章。
    - **导读价值**：现代人工智能的共同基座。缩放点积注意力、多头投影与位置编码的原版出处。
11. **Dosovitskiy, A., et al. (2021).** *An Image is Worth 16x16 Words: Transformers for Image Recognition at Scale* (`ViT`). International Conference on Learning Representations (ICLR).
    - **对应章节**：第 9 章（9.4 节）与第 14 章。
    - **导读价值**：把二维相机图像切成 `16x16` 像素小方块（Patch）线性投影成一串 Token 喂进 Transformer 的标准做法，是所有现代 VLA 模型理解视觉画面的第一步。

---

## 第三部分：强化学习、模仿学习与具身大模型 VLA（第 10～14 章）

12. **Sutton, R. S., & Barto, A. G. (2018).** *Reinforcement Learning: An Introduction* (2nd ed.). MIT Press.
    - **对应章节**：第 10 章。
    - **导读价值**：强化学习圣经，MDP、贝尔曼最优方程与策略梯度定理（Policy Gradient Theorem）的标准教材来源。
13. **Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017).** *Proximal Policy Optimization Algorithms* (`PPO`) + **Schulman et al. (2016)** *High-Dimensional Continuous Control Using Generalized Advantage Estimation* (`GAE`).
    - **对应章节**：第 11 章。
    - **导读价值**：当今四足机器狗、人形机器人全身运动控制与机械臂强化学习最核心的组合算法（PPO + GAE）。读完第 11 章代码即可无障碍对照原论文每一行公式。
14. **Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017).** *Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World*. IEEE/RSJ IROS.
    - **对应章节**：第 11 章（11.4 节）。
    - **导读价值**：Sim2Real 领域经典论文，揭示了“只要仿真器随机变化的范围足够宽，真实物理世界就会被模型当成不过是又一个随机采样样本”的工程哲学。
15. **Zhao, T. Z., Kumar, V., Levine, S., & Finn, C. (2023).** *Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware* (**ALOHA & ACT**). Robotics: Science and Systems (RSS).
    - **对应章节**：第 12 章。
    - **导读价值**：引爆低成本开源具身智能革命的标志性论文！提出了主从双臂低成本遥操作硬件架构以及 **ACT（Action Chunking with Transformers + CVAE + 时间集成）** 算法，彻底改变了机器人灵巧操作的研究范式。
16. **Chi, C., Xu, Z., Feng, S., Cousineau, E., Du, Y., Burchfiel, B., Tedrake, R., & Song, S. (2023).** *Diffusion Policy: Visuomotor Policy Learning via Action Diffusion*. Robotics: Science and Systems (RSS) / IJRR.
    - **对应章节**：第 13 章。
    - **导读价值**：将去噪扩散概率模型（DDPM / DDIM）与条件时序 U-Net / Transformer 结合用于机器人连续动作生成，完美攻克了多模态分叉轨迹平均化撞墙的世纪难题。
17. **Lipman, Y., Chen, R. T., Ben-Hamu, H., Nickel, M., & Le, M. (2023).** *Flow Matching for Generative Modeling*. ICLR. 以及 **Black, K., et al. (Physical Intelligence, 2024).** *$\pi_0$: A Vision-Language-Action Flow Model for General Robot Control*.
    - **对应章节**：第 14 章（14.2 节）。
    - **导读价值**：解释了为什么新一代具身基础模型纷纷从多步随机扩散转向**流匹配（Flow Matching）**直线速度场常微分方程积分，实现极速、平滑的高频连续动作块生成。
18. **Hu, E. J., et al. (2022).** *LoRA: Low-Rank Adaptation of Large Language Models*. ICLR.
    - **对应章节**：第 14 章（14.3 节）。
    - **导读价值**：消费级显卡微调大模型的救星，阐明了用低秩矩阵乘积 $\Delta W = BA$ 冻结主干显存的数学原理。
19. **Shukor, M., Aubakirova, D., Capuano, F., Kooijmans, P., Palma, S., Zouitine, A., Aractingi, M., Pascal, C., Russi, M., Marafioti, A., Alibert, S., Cord, M., Wolf, T., & Cadene, R. (Hugging Face LeRobot Team, 2025).** *SmolVLA: A Vision-Language-Action Model for Affordable and Efficient Robotics* (`lerobot/smolvla_base`).
    - **对应章节**：第 14 章（14.4 节）与第 12、15 章。
    - **导读价值**：专为消费级单卡硬件与 **SO-100 / SO-101 开源机械臂**打造的 **450M 轻量级开源 VLA 标杆**（SmolVLM-2 视觉语言主干 + Flow Matching 连续动作专家 + 异步推理栈，推理显存不足 1GB），与本书三机硬件配置天作之合。

---

## 第四部分：开源硬件生态与实时Linux部署基准（第 15～16 章）

20. **TheRobotStudio & Hugging Face LeRobot Community.** *SO-ARM100 / SO-101 Open-Source 3D-Printed Robotic Arm* & *LeRobot Framework*.
    - **对应章节**：第 1、12、15 章。
    - **导读价值**：全球最活跃的低成本开源桌面主从机械臂硬件设计与标准化具身数据集生态。
21. **Linux Kernel Organization (2024).** *Mainline Linux 6.12 LTS Release Notes — Full `PREEMPT_RT` Real-Time Preemption Merged Upstream*.
    - **对应章节**：第 15 章（15.5 节）与第 16 章（16.6 节）。
    - **导读价值**：Linux 内核发展史上的20年里程碑——无需再打第三方补丁，直接在主线 Linux 6.12 LTS（包括 ARM64 `RK3568` 架构）中原生开启 `CONFIG_PREEMPT_RT` 硬实时内核抢占，支撑工业级确定性 500Hz～1000Hz 机器人控制环。
