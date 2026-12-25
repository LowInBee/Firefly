---
title: "Lecture 7: 机器人动力学（牛顿-欧拉法与拉格朗日法）"
published: 2026-09-08
description: "虚功原理、输运定理、惯性张量与平行轴定理、牛顿-欧拉递推法与拉格朗日动力学建模。"
tags: ["robotics","dynamics","newton-euler","lagrangian","inertia-tensor","CUHKSZ","AIR5023","AIR6023"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 7
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 6 逆向运动学](/posts/air5023/06-inverse-kinematics/) | 下一讲：[Lecture 8 机器人控制](/posts/air5023/08-robot-control/)

---

# Lecture 7：机器人动力学（Robot Dynamics）

> [!abstract] 本讲全景导读
> 前两讲（[Lecture 5](/posts/air5023/05-robot-kinematics/) 与 [Lecture 6](/posts/air5023/06-inverse-kinematics/)）解决的是**“几何问题”**：机械臂怎么摆、手抓到哪里、速度怎么传，完全不管它有多重、电机需要出多大力。
> 从这一讲开始，我们给机器人装上**“重量”与“肌肉”**——研究**力 / 力矩（Forces / Torques）**与**加速度 / 运动轨迹（Accelerations / Trajectories）**之间的因果关系。
>
> **全章主线一目了然：**
>
> ```mermaid
> flowchart LR
>     A["虚功原理\nτ = JᵀF"] --> B["动坐标系求导\n输运定理与加速度"]
>     B --> C["质量分布\n转动惯量与惯性张量"]
>     C --> D1["牛顿-欧拉法\n力的平衡 + 双向递推"]
>     C --> D2["拉格朗日法\n能量标量 + 求导"]
>     D1 --> E["标准动力学方程\nM(q)q̈ + C(q,q̇)q̇ + g(q) = τ"]
>     D2 --> E
>     E --> F["Lecture 8\n机器人控制"]
> ```
>
> **符号约定（Notation）：**
> - ${}^{A}\Omega_{B}$ 或 ${}^{A}\omega_{B}$：坐标系 $\{B\}$ 相对于坐标系 $\{A\}$ 的**角速度向量（Angular Velocity Vector）**，在 $\{A\}$ 系下表达；
> - $[\,\cdot\,]_{\times}$ 或 $S$：**反对称矩阵（Skew-Symmetric Matrix）**；
> - 三角函数简写：$c_{i}=\cos\theta_{i}$，$s_{i}=\sin\theta_{i}$，$c_{12}=\cos(\theta_{1}+\theta_{2})$，$s_{12}=\sin(\theta_{1}+\theta_{2})$；
> - 时间导数简写：单点 $\dot{q}=\frac{dq}{dt}$（速度），双点 $\ddot{q}=\frac{d^2q}{dt^2}$（加速度）。

---

## 1. 从运动学到动力学：机器人的“骨架”与“肌肉”

### 1.1 物理直觉：为什么光有运动学不够？

想象你拿着一根塑料尺和一根铁棍，用完全相同的轨迹在空中挥舞：
- 从**运动学（Kinematics）**的角度看，两者的位置、速度、加速度轨迹**一模一样**——运动学只关心几何形状，完全无视质量。
- 但从**动力学（Dynamics）**的角度看，挥舞铁棍需要手腕付出大得多的力气，而且甩得越快，惯性拉扯越猛——电机如果算不出这个力矩，手臂要么根本抬不起来，要么甩飞失控。

| 维度 | **运动学（Kinematics）** | **动力学（Dynamics）** |
| :--- | :--- | :--- |
| 研究对象 | 不考虑受力原因的**纯几何运动**（Geometry of Motion） | **受力作用下的运动规律**（Motion under Forces） |
| 回答的核心问题 | 夹爪现在在哪？朝向哪？各关节转多快？ | 要走出这条轨迹，电机要出多大**力矩（Torque）**？给这个力矩会怎么加速？ |
| 数学形式 | 位姿映射 $x = f(q)$，速度映射 $\dot{x} = J\dot{q}$ | 微分方程 $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$ |
| 核心工具 | 齐次变换矩阵、DH 参数、雅可比矩阵 | **牛顿-欧拉方程（Newton–Euler）**、**拉格朗日方程（Lagrangian）** |

> **严格定义（课件 Part 1 p.3）：**
> - **运动学（Kinematics）**：力学中不涉及引起运动的力、仅研究物体运动几何规律的分支。
> - **动力学（Dynamics）**：力学中研究物体在力的作用下如何运动的分支。**动力学运动方程（Dynamic Equations of Motion）**建立了作用在机器人机构上的驱动力/接触力与由此产生的加速度和运动轨迹之间的定量关系。

---

### 1.2 动力学的两大核心问题

就像运动学分为“正运动学（FK）”和“逆运动学（IK）”，动力学也天生对应一对互逆的问题（课件 Part 1 p.7）：

| 问题类型 | 已知输入（Given） | 求解输出（Find） | 运动学类比 | 核心工程用途 |
| :--- | :--- | :--- | :--- | :--- |
| **正向动力学（Forward Dynamics）** | 关节力矩 $\tau$ 与外力 $\mathcal{F}$ | 关节加速度 $\ddot{q}$（积分得轨迹 $q(t)$） | 类似正运动学（FK） | **物理仿真（Simulation）**（如 MuJoCo、Gazebo） |
| **逆向动力学（Inverse Dynamics）** | 期望轨迹 $(q, \dot{q}, \ddot{q})$ | 所需关节驱动力矩 $\tau$ | 类似逆运动学（IK） | **机器人控制（Control）**（如计算力矩控制） |

- **正向动力学**：问的是“我给电机加这么大电流/力矩，机器人下一步会怎么动？”在仿真器里，计算机每毫秒计算一次 $\ddot{q} = M(q)^{-1}\big(\tau - C(q,\dot{q})\dot{q} - g(q)\big)$，再数值积分得到下一帧的位置。
- **逆向动力学**：问的是“我想让机器人精准按预定轨迹运动，每个电机这一毫秒该输出多少力矩？”这是下一讲 [Lecture 8 机器人控制](/posts/air5023/08-robot-control/) 中前馈控制与计算力矩控制的核心。

---

### 1.3 动力学远不止机械臂（课件 Part 1 p.8）

虽然本讲以串联机械臂为主要推演对象，但刚体动力学框架通用于所有形态的机器人，区别仅在于质量分布和外力模型不同：

1. **空间机器人（Space Robots）**：如中国**玉兔号月球车（Yutu）**——低重力环境（月球重力约地球的 $1/6$）与松软月壤轮地接触力学。
2. **移动 / 轮腿机器人（Mobile Robots）**：如 **ASCENTO** 两轮跳跃机器人——类似倒立摆的不稳定平衡动力学与跳跃冲击动力学。
3. **飞行机器人（Flying Robots）**：如可乐罐大小的微型扑翼/多旋翼飞行器 **canfly**——极轻质量下的高速姿态转动与空气动力学。
4. **微纳机器人（Microscale Robots）**：如 $250\,\mu\text{m}$ 尺度的**螺旋磁控微机器人（Helical Microscale Robot）**——在低雷诺数液体环境中，粘性阻力远大于惯性力，靠旋转螺旋产生推进力。

---

### 1.4 两大数学建模工具预告（课件 Part 1 p.9 & Part 2 p.2–3）

本讲将学习两种截然不同的建模方法，**它们最终会推导出完全一致的动力学方程**：

1. **牛顿-欧拉法（Newton–Euler Formulation）**：基于刚体力学与受力分析
   - **牛顿方程（Newton's Equation）**管平动：$F = m\dot{v}_C$
   - **欧拉方程（Euler's Equation）**管转动：$\tau = {}^{C}I\dot{\omega} + \omega \times {}^{C}I\omega$
2. **拉格朗日法（Lagrangian Formulation）**：基于系统能量（标量，无需分析内力）
   - 定义**拉格朗日函数（Lagrangian）**：$\mathcal{L}(q,\dot{q}) = E_k(q,\dot{q}) - E_p(q)$
   - 代入**欧拉-拉格朗日方程（Euler–Lagrange Equation）**：$\dfrac{d}{dt}\left(\dfrac{\partial \mathcal{L}}{\partial \dot{q}}\right) - \dfrac{\partial \mathcal{L}}{\partial q} = \tau$

---

## 2. 力域中的雅可比矩阵：虚功原理推出 $\tau = J^\top \mathcal{F}$

在进入完整的加速度动力学之前，先看一个极其优雅的**静力学 / 力传递桥梁**（课件 Part 1 p.4–6）：如果机械臂末端用手顶住一堵墙（或者拎着一个重物），末端承受的 $6$ 维力/力矩，怎么换算到每个关节电机需要顶住的力矩？

### 2.1 物理直觉：杠杆原理的多关节升级版

回想初中物理的**杠杆原理**：一端用很小的力 $F_1$ 压下很长一段距离 $\Delta x_1$，另一端就能用很大的力 $F_2$ 撬起很短一段距离 $\Delta x_2$，核心铁律只有一句话——**能量守恒（做的功相等）**：

$$F_1 \Delta x_1 = F_2 \Delta x_2$$

机械臂本质上就是一个由多根连杆串联而成的“3D 超级杠杆”。如果我们想象机械臂在平衡状态下发生极其微小的一丝丝“假想位移”（称为**虚位移，Virtual Displacement**），那么：
- **末端在笛卡尔空间做的虚功** $=$ **所有关节电机在关节空间做的虚功**。

> [!info]- 🔧 前置知识速补：虚位移、广义力与矩阵转置
> 1. **虚位移（Virtual Displacement）$\delta\chi, \delta q$**：不是真实随时间流逝发生的位移，而是“定格时间”后，想象机构在允许的约束范围内挪动一个无穷小量。它满足和速度完全相同的几何关系：既然 $\dot{\chi} = J\dot{q}$，那么 $\delta\chi = J\delta q$。
> 2. **$6\times 1$ 广义力向量（Force–Moment Vector / Wrench）$\mathcal{F}$**：三维空间里作用在末端的不只有三维力 $[f_x, f_y, f_z]^\top$，还有三维力矩 $[n_x, n_y, n_z]^\top$，打包成一个 $6\times 1$ 列向量 $\mathcal{F} = [f_x, f_y, f_z, n_x, n_y, n_z]^\top$。
> 3. **向量点积改写为矩阵乘法**：两个列向量 $a, b$ 的点积 $a \cdot b = a^\top b$（行向量乘列向量，得到一个标量）。
> 4. **矩阵乘积转置法则（穿脱袜子法则）**：$(AB)^\top = B^\top A^\top$，顺序要反过来！

---

### 2.2 严格推导：从虚功原理到 $\tau = J^\top \mathcal{F}$

**第一步：写出虚功原理（Principle of Virtual Work）**

笛卡尔空间虚功 $=$ 关节空间虚功：

$$\mathcal{F} \cdot \delta\chi = \tau \cdot \delta q$$

其中（课件 Part 1 p.4）：
- $\mathcal{F}$：作用在末端执行器上的 $6\times 1$ 力-力矩向量；
- $\delta\chi$：末端执行器的 $6\times 1$ 无穷小笛卡尔位移；
- $\tau$：各关节上的 $n\times 1$ 关节力矩向量（对于 6 自由度机械臂为 $6\times 1$）；
- $\delta q$：各关节的 $n\times 1$ 无穷小关节位移。

**第二步：改写为矩阵乘法并代入雅可比关系**

把点积写成转置相乘：

$$\mathcal{F}^\top \delta\chi = \tau^\top \delta q$$

回忆 [Lecture 6](/posts/air5023/06-inverse-kinematics/) 中的**雅可比矩阵（Jacobian Matrix）**定义 $\dot{\chi} = J\dot{q}$，两边同乘 $dt$ 得微分关系 $\delta\chi = J\,\delta q$。代入上式：

$$\mathcal{F}^\top J\,\delta q = \tau^\top \delta q$$

> [!note] 课件细节说明
> 课件 Part 1 p.5 中间一步把左侧的 $\delta q$ 笔误写成了 $\delta\theta$（即 $\mathcal{F}^\top J\delta\theta = \tau^\top \delta q$），在纯旋转关节下 $\theta$ 就是 $q$，此处统一记作 $\delta q$。

**第三步：利用虚位移的任意性消去 $\delta q$**

整理得 $(\mathcal{F}^\top J - \tau^\top)\,\delta q = 0$。因为 $\delta q$ 是**任意的**无穷小位移（每个关节都可以独立动一点点），要让等式对所有 $\delta q$ 恒成立，括号里的系数必须恒等于零：

$$\mathcal{F}^\top J = \tau^\top$$

**第四步：两边同时转置**

利用 $(AB)^\top = B^\top A^\top$，将左右两边转置：

$$\boxed{\;\tau = J^\top \mathcal{F}\;}$$

---

### 2.3 速度域与力域的对偶之美（Duality）

同一个雅可比矩阵 $J$，横跨了运动学与静力学两个世界：

| 物理域 | 公式 | 映射方向 | 物理直觉 |
| :--- | :--- | :--- | :--- |
| **速度域（Velocity Domain）** | $\dot{\chi} = J\,\dot{q}$ | 关节空间 $\to$ 笛卡尔空间 | 关节转得快，末端跑得快 |
| **力域（Force Domain）** | $\tau = J^\top \mathcal{F}$ | 笛卡尔空间 $\to$ 关节空间 | 末端顶得重，关节要扛住 |

> [!tip] 为什么 $\tau = J^\top \mathcal{F}$ 在工程上极其宝贵？（课件 Part 1 p.6）
> 1. **免求逆运动学（No IK Needed）**：它直接把笛卡尔空间的力 $\mathcal{F}$ 映射为关节空间的力矩 $\tau$，只需要做一次简单的矩阵乘法，完全不需要解复杂且多解的逆运动学！
> 2. **量纲自检**：如果机械臂有 $n$ 个关节，则 $J$ 是 $6\times n$ 矩阵，$J^\top$ 就是 $n\times 6$ 矩阵，乘以 $6\times 1$ 的 $\mathcal{F}$，刚好输出 $n\times 1$ 的关节力矩 $\tau$——每个关节一个力矩！
> 3. **课件延伸阅读（Further Reading）**：雅可比转置法还可以反过来用于求解逆运动学（**Transpose Jacobian Method for IK**）：想象在末端和目标点之间挂一根虚拟弹簧，拉力 $\mathcal{F} = k(x_{\text{goal}} - x)$，通过 $\Delta q = \alpha J^\top (x_{\text{goal}} - x)$ 不断把末端“拉”向目标点，无需对 $J$ 求逆，甚至在奇异点都不会炸！

> [!warning] 易错点警报：$\tau = J^\top \mathcal{F}$ 的适用条件
> 这个公式假设的是**静态平衡 / 准静态（Quasi-Static）**，或者只算“为了抵抗末端外力 $\mathcal{F}$ 而额外叠加的那部分关节力矩”。如果机械臂在高速运动，电机不仅要扛住末端外力，还要提供自身连杆加速所需的惯性力矩与克服重力的力矩——完整公式其实是 $\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) + J^\top \mathcal{F}_{\text{ext}}$。

---

## 3. 移动坐标系中的向量求导：输运定理（Transport Theorem）

要推导高速旋转机械臂的加速度（进而套用 $F=ma$），我们必须先闯过刚体力学的第一道大关：**站在静止的地面上，如何对一个写在“旋转坐标系”里的向量求时间导数？**（课件 Part 1 p.11–17）

### 3.1 物理直觉：为什么“参考系”不说清楚就会算错？

假设你坐在一列正在转弯的旋转木马上，手里死死攥着一根指向木马前方的荧光棒（向量 $Q$）：
- **在木马坐标系 $\{B\}$ 眼里**：荧光棒纹丝不动，它的变化率是**零**（${}^{B}V_Q = 0$）。
- **在地面坐标系 $\{A\}$ 眼里**：荧光棒正跟着木马呼呼画圆圈，它的方向一直在剧烈变化，所以它的变化率**绝不是零**（${}^{A}V_Q \neq 0$）！

> [!warning] 黄金法则（课件 Part 1 p.11）
> **对向量求时间导数时，必须指明“是在哪个坐标系里求导”！**
> - 在 $\{B\}$ 系中观测向量 $Q$ 的变化率记为：
>
> $${}^{B}V_Q = \frac{{}^{B}d}{dt}{}^{B}Q = \lim_{\Delta t \to 0}\frac{{}^{B}Q(t+\Delta t) - {}^{B}Q(t)}{\Delta t}$$
>
> - 如果我们想把“在 $\{B\}$ 系里算出的变化率”换算成 $\{A\}$ 系的坐标分量来表达，只需要左乘旋转矩阵 ${}^{A}R_{B}$：
>
> $${}^{A}\big({}^{B}V_Q\big) = {}^{A}R_{B}\,{}^{B}V_Q$$
>
> **特别注意区分**：${}^{A}\big({}^{B}V_Q\big)$ 只是“把 $\{B\}$ 系眼里看到的速度，翻译成 $\{A\}$ 系的坐标轴语言”；它**不等于** $\{A\}$ 系自己眼里看到的真实速度 ${}^{A}V_Q$！

> [!info]- 🔧 前置知识速补：向量叉乘（Cross Product）与右手定则
> 两个三维向量 $a$ 和 $b$ 的**叉乘（Cross Product）** $c = a \times b$ 是一个新向量：
> 1. **方向**：同时垂直于 $a$ 和 $b$（即 $c \perp a$ 且 $c \perp b$），遵循**右手定则**——右手四指从 $a$ 弯向 $b$，大拇指指向就是 $a \times b$ 的方向。
> 2. **大小（模长）**：$|a \times b| = |a|\,|b|\sin\theta$，其中 $\theta$ 是 $a$ 与 $b$ 的夹角。
> 3. **分量计算公式**：若 $a = [a_x, a_y, a_z]^\top$，$b = [b_x, b_y, b_z]^\top$，则
>
> $$a \times b = \begin{bmatrix} a_y b_z - a_z b_y \\ a_z b_x - a_x b_z \\ a_x b_y - a_y b_x \end{bmatrix}$$
>
> 4. **反交换律**：$a \times b = -(b \times a)$，**顺序绝对不能随便颠倒！**

---

### 3.2 情况 1：纯平移坐标系（Linear Velocity Alone，课件 Part 1 p.12）

假设坐标系 $\{B\}$ 相对于 $\{A\}$ 只做**平移**（不旋转，旋转矩阵 ${}^{A}R_B$ 是常数），其原点在 $\{A\}$ 中的速度是 ${}^{A}V_{BORG}$。

由向量几何加法，点 $Q$ 在 $\{A\}$ 中的位置为：

$${}^{A}Q = {}^{A}P_{BORG} + {}^{A}R_{B}\,{}^{B}Q$$

因为 ${}^{A}R_{B}$ 不随时间变化（导数为 $0$），直接对时间 $t$ 求导：

$$\boxed{\;{}^{A}V_Q = {}^{A}V_{BORG} + {}^{A}R_{B}\,{}^{B}V_Q\;}$$

**大白话翻译**：你在匀速直行的高铁车厢里往前走，地面上的人看到你的速度 $=$ 高铁的速度 $+$ 你在车厢里走的速度。

---

### 3.3 情况 2：纯旋转坐标系（Rotation Velocity，课件 Part 1 p.13–16）

现在假设 $\{B\}$ 和 $\{A\}$ 的原点重合（不平移），但 $\{B\}$ 相对于 $\{A\}$ 以**角速度向量（Angular Velocity Vector）** ${}^{A}\Omega_B$ 旋转：
- ${}^{A}\Omega_B$ 的**方向** $=$ 瞬时旋转轴方向（符合右手定则：大拇指沿轴，四指为转动方向）；
- ${}^{A}\Omega_B$ 的**大小** $=$ 旋转快慢（单位：$\text{rad/s}$）。

假设向量 ${}^{B}Q$ 焊死在 $\{B\}$ 系里（所以 ${}^{B}V_Q = 0$）。在极短时间 $\Delta t$ 内，站在 $\{A\}$ 系里看，向量 $Q$ 绕着旋转轴 ${}^{A}\Omega_B$ 扫出一个圆锥面（对应课件 Part 1 p.15 几何图）：

1. **看方向**：向量 $Q$ 的尖端在垂直于旋转轴的圆周上运动，因此无穷小增量 $\Delta Q = Q(t+\Delta t) - Q(t)$ 沿着圆周切线方向，**同时垂直于旋转轴 ${}^{A}\Omega_B$ 和向量 ${}^{A}Q$**。
2. **看大小**：设 ${}^{A}\Omega_B$ 与 ${}^{A}Q$ 的夹角为 $\theta$，那么 $Q$ 尖端画圆的半径是 $r = |{}^{A}Q|\sin\theta$；在 $\Delta t$ 时间内转过的角度是 $\Delta\phi = |{}^{A}\Omega_B|\,\Delta t$。弧长（也是极短弦长）等于“半径 $\times$ 角度”：

$$|\Delta Q| = \big(|{}^{A}Q|\sin\theta\big)\big(|{}^{A}\Omega_B|\,\Delta t\big)$$

两边同除以 $\Delta t$ 取极限，得到速度大小 $|{}^{A}V_Q| = |{}^{A}\Omega_B|\,|{}^{A}Q|\sin\theta$，且方向同时垂直于 ${}^{A}\Omega_B$ 和 ${}^{A}Q$ 并符合右手定则——这**一字不差地就是向量叉乘的定义**！

$$\boxed{\;{}^{A}V_Q = {}^{A}\Omega_B \times {}^{A}Q\;}$$

---

### 3.4 情况 3：一般情况——输运定理（Transport Theorem，课件 Part 1 p.17）

现在把所有限制全放开：
1. **先允许 $Q$ 在旋转系 $\{B\}$ 内部也自己移动**（${}^{B}V_Q \neq 0$）：把“自身在 $\{B\}$ 内的相对运动”叠加到“随 $\{B\}$ 旋转的牵连运动”上：

$${}^{A}V_Q = {}^{A}\big({}^{B}V_Q\big) + {}^{A}\Omega_B \times {}^{A}Q = {}^{A}R_B\,{}^{B}V_Q + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q$$

2. **再允许 $\{B\}$ 的原点相对 $\{A\}$ 平移**（${}^{A}V_{BORG} \neq 0$）：加上原点的平移速度，即得运动学最核心的**输运定理（Transport Theorem）**：

$$\boxed{\;{}^{A}V_Q = \underbrace{{}^{A}V_{BORG}}_{\text{坐标系原点平移}} + \underbrace{{}^{A}R_B\,{}^{B}V_Q}_{\text{在 } \{B\} \text{ 内部的相对速度}} + \underbrace{{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q}_{\text{因 } \{B\} \text{ 旋转带来的牵连速度}}\;}$$

**一句话记忆**：站在地面看一个在旋转移动平台上乱跑的小球，它的绝对速度 $=$ 平台平移速度 $+$ 小球相对平台跑的速度 $+$ 平台旋转甩着小球转的速度。

---

## 4. 角速度的另一视角：旋转矩阵求导与反对称矩阵

上面我们用几何画圆锥推出了 ${}^{A}V_P = {}^{A}\Omega_B \times {}^{A}P$。现在我们完全不用画图，纯靠线性代数对旋转矩阵 $R$ 求导，竟然能得出完全一样的结论！（课件 Part 1 p.18–21）

### 4.1 严格推导：$S = \dot{R}R^\top$ 必然是反对称矩阵

旋转矩阵 $R$ 是**正交矩阵（Orthogonal Matrix）**，满足：

$$R R^\top = I_{3\times 3}$$

对等式两边同时关于时间 $t$ 求导（使用矩阵乘积求导法则 $(AB)' = A'B + AB'$）：

$$\dot{R} R^\top + R \dot{R}^\top = 0_{3\times 3}$$

注意到第二项 $R \dot{R}^\top = (\dot{R} R^\top)^\top$（因为 $(AB)^\top = B^\top A^\top$ 且 $(R^\top)^\top = R$），于是上式改写为：

$$\dot{R} R^\top + \big(\dot{R} R^\top\big)^\top = 0_{3\times 3}$$

定义一个 $3\times 3$ 矩阵 $S = \dot{R} R^\top$（因为 $R^\top = R^{-1}$，也即 $S = \dot{R} R^{-1}$），上式直接变成了：

$$S + S^\top = 0_{3\times 3} \iff S^\top = -S$$

这说明 $S$ 一定是一个**反对称矩阵 / 斜对称矩阵（Skew-Symmetric Matrix）**！反对称矩阵对角线全为 $0$，上下对称位置互为相反数，因此 $9$ 个元素里只有 **$3$ 个独立数字**——正好对应三维角速度的 $3$ 个分量 $(\Omega_x, \Omega_y, \Omega_z)$！

---

### 4.2 从旋转矩阵导数回到叉乘公式

设向量 ${}^{B}P$ 固定在 $\{B\}$ 系中（常向量，${}^{B}\dot{P} = 0$），它在 $\{A\}$ 系下的描述是 ${}^{A}P = {}^{A}R_B\,{}^{B}P$。对其求时间导数：

$${}^{A}V_P = {}^{A}\dot{P} = {}^{A}\dot{R}_B\,{}^{B}P$$

利用 ${}^{B}P = {}^{A}R_B^{-1}\,{}^{A}P$ 消去 ${}^{B}P$：

$${}^{A}V_P = \big({}^{A}\dot{R}_B\,{}^{A}R_B^{-1}\big)\,{}^{A}P = {}^{A}S_B\,{}^{A}P$$

这里 $S = {}^{A}S_B$ 称为**角速度矩阵（Angular Velocity Matrix）**，也常记作 $[\Omega]_\times$。把它的 $3$ 个独立元素排布如下：

$$S = [\Omega]_\times = \begin{bmatrix} 0 & -\Omega_z & \Omega_y \\ \Omega_z & 0 & -\Omega_x \\ -\Omega_y & \Omega_x & 0 \end{bmatrix}, \qquad \Omega = \begin{bmatrix} \Omega_x \\ \Omega_y \\ \Omega_z \end{bmatrix}$$

对任意向量 $P = [P_x, P_y, P_z]^\top$ 做一次矩阵乘法验证：

$$S P = \begin{bmatrix} 0 & -\Omega_z & \Omega_y \\ \Omega_z & 0 & -\Omega_x \\ -\Omega_y & \Omega_x & 0 \end{bmatrix} \begin{bmatrix} P_x \\ P_y \\ P_z \end{bmatrix} = \begin{bmatrix} \Omega_y P_z - \Omega_z P_y \\ \Omega_z P_x - \Omega_x P_z \\ \Omega_x P_y - \Omega_y P_x \end{bmatrix} = \Omega \times P \quad \checkmark$$

于是我们同时收获了两条在机器人学中无比重要的公式：

$$\boxed{\;{}^{A}V_P = {}^{A}S_B\,{}^{A}P = {}^{A}\Omega_B \times {}^{A}P\;} \qquad \text{以及} \qquad \boxed{\;\dot{R} = S R = [\Omega]_\times R\;}$$

> [!caution] 课件印刷勘误提醒（Part 1 p.21）
> 原课件 Part 1 第 21 页的矩阵 $S$ 出现了两处笔误，把第 1 行第 2 列的 $-\Omega_z$ 和第 2 行第 1 列的 $\Omega_z$ 误印成了 $-\Omega_x$ 和 $\Omega_x$。**正确形式必须包含全部三个分量 $\Omega_x, \Omega_y, \Omega_z$**，如上式所示！手算考试时千万别背错。

---

## 5. 从速度到加速度：科里奥利加速度与向心加速度的由来

有了速度的输运定理，想要套用牛顿第二定律 $F = ma$，就必须再求一次导得到**加速度**（课件 Part 1 p.22–26）。这一步会诞生力学里最让人迷糊但也最酷的两个名词：**科里奥利加速度（Coriolis Acceleration）**和**向心加速度（Centripetal Acceleration）**。

### 5.1 物理直觉：旋转木马上的“三大神秘体验”

想象你站在一个正在转动的巨大圆盘上，从圆心往边缘走：
1. **向心加速度（Centripetal Acceleration）**：即使你站在原地不动，只要圆盘在转，你就必须抓紧扶手才能不被甩出去——因为做圆周运动需要指向圆心的加速度 $\Omega \times (\Omega \times r)$。
2. **切向加速度（Tangential Acceleration）**：如果操作员突然猛踩油门让圆盘越转越快（$\dot{\Omega} \neq 0$），你会感到一股把你往切线后方猛拽的劲——对应 $\dot{\Omega} \times r$。
3. **科里奥利加速度（Coriolis Acceleration）**：即使圆盘匀速旋转（$\dot{\Omega} = 0$），只要你**自己往外走**（相对速度 $v \neq 0$），外圈的地面线速度比内圈快，你每往外迈一步，脚下的地面就横着跑得更快，逼着你侧向加速——这就是神奇的 $2\Omega \times v$！地球自转让北半球台风逆时针旋转、河流右岸冲刷更严重，背后都是这个 $2\Omega \times v$！

> [!info]- 🔧 前置知识速补：对旋转向量求导的“万能公式”
> 对任意写在 $\{B\}$ 系下的向量 ${}^{B}X$，先转到 $\{A\}$ 系变成 ${}^{A}R_B\,{}^{B}X$，再对时间求导：
>
> $$\frac{d}{dt}\big({}^{A}R_B\,{}^{B}X\big) = {}^{A}\dot{R}_B\,{}^{B}X + {}^{A}R_B\,{}^{B}\dot{X}$$
>
> 把刚才证出的 ${}^{A}\dot{R}_B = [{}^{A}\Omega_B]_\times {}^{A}R_B$ 代入第一项，立即得到**万能导数法则**：
>
> $$\frac{d}{dt}\big({}^{A}R_B\,{}^{B}X\big) = {}^{A}R_B\,{}^{B}\dot{X} + {}^{A}\Omega_B \times \big({}^{A}R_B\,{}^{B}X\big)$$
>
> 只要记住这一个式子，下面的线加速度、角加速度、欧拉方程全都能一键推出！

---

### 5.2 线加速度的完整一步不跳推导（课件 Part 1 p.23–24）

**第一步：先考虑原点重合（${}^{A}V_{BORG} = 0$）**

从速度公式出发：

$${}^{A}V_Q = {}^{A}R_B\,{}^{B}V_Q + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q$$

两边对时间 $t$ 求导（叉乘同样满足乘积求导法则 $\frac{d}{dt}(u \times w) = \dot{u}\times w + u \times \dot{w}$）：

$${}^{A}\dot{V}_Q = \underbrace{\frac{d}{dt}\big({}^{A}R_B\,{}^{B}V_Q\big)}_{\text{第 1 块}} + \underbrace{{}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q}_{\text{第 2 块}} + \underbrace{{}^{A}\Omega_B \times \frac{d}{dt}\big({}^{A}R_B\,{}^{B}Q\big)}_{\text{第 3 块}}$$

分别对第 1 块和第 3 块套用上面的**万能导数法则**：
- 第 1 块（令 ${}^{B}X = {}^{B}V_Q$）：

$$\frac{d}{dt}\big({}^{A}R_B\,{}^{B}V_Q\big) = {}^{A}R_B\,{}^{B}\dot{V}_Q + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q$$

- 第 3 块里的导数（令 ${}^{B}X = {}^{B}Q$，且 ${}^{B}\dot{Q} = {}^{B}V_Q$）：

$$\frac{d}{dt}\big({}^{A}R_B\,{}^{B}Q\big) = {}^{A}R_B\,{}^{B}V_Q + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q$$

把它们全部代回，展开整理：

$${}^{A}\dot{V}_Q = {}^{A}R_B\,{}^{B}\dot{V}_Q + \color{red}{{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q} + {}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q + \color{red}{{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q} + {}^{A}\Omega_B \times \big({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q\big)$$

看见那两个一模一样的红色项了吗？它们合并起来，就成了科里奥利项前面神秘的系数 **$2$**！
- **一个 $1$ 来自**：相对速度向量 ${}^{B}V_Q$ 本身随着坐标系旋转而改变方向；
- **另一个 $1$ 来自**：点 $Q$ 走到新半径后，旋转牵连速度 $\Omega \times Q$ 变大了！

**第二步：推广到一般情况（原点也在平移加速，加上 ${}^{A}\dot{V}_{BORG}$）**

$$
\boxed{\begin{aligned}
{}^{A}\dot{V}_Q = {} & \underbrace{{}^{A}\dot{V}_{BORG}}_{\text{牵连平动加速度}} + \underbrace{{}^{A}R_B\,{}^{B}\dot{V}_Q}_{\text{相对加速度}} + \underbrace{2\,{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q}_{\text{科里奥利加速度（Coriolis）}} \\
& + \underbrace{{}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q}_{\text{切向加速度（Tangential）}} + \underbrace{{}^{A}\Omega_B \times \big({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q\big)}_{\text{向心加速度（Centripetal）}}
\end{aligned}}
$$

**五项加速度全表速查：**

| 公式项 | 名称 | 物理意义 | 何时消失？ |
| :--- | :--- | :--- | :--- |
| ${}^{A}\dot{V}_{BORG}$ | **原点加速度（Origin Acceleration）** | 动坐标系原点自身的平动加速 | 动系原点静止或匀速直线运动 |
| ${}^{A}R_B\,{}^{B}\dot{V}_Q$ | **相对加速度（Relative Acceleration）** | 点在动系内部的加速运动 | 点在动系内静止或匀速直线运动 |
| $2\,{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q$ | **科里奥利加速度（Coriolis Acceleration）** | 旋转与相对移动耦合产生的侧向加速度 | 点在动系内静止（${}^{B}V_Q=0$）或无旋转 |
| ${}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q$ | **切向加速度（Tangential / Euler Acceleration）** | 转速忽快忽慢带来的圆周切线加速度 | 匀速转动（${}^{A}\dot{\Omega}_B = 0$） |
| ${}^{A}\Omega_B \times ({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q)$ | **向心加速度（Centripetal Acceleration）** | 维持圆周运动、永远指向转轴中心的加速度 | 动系不旋转（${}^{A}\Omega_B = 0$） |

---

### 5.3 机械臂实战特例：旋转关节 vs 移动关节（课件 Part 1 p.25）

当点 $Q$ 固定在刚体连杆上（${}^{B}Q = \text{常数}$）时，它在连杆坐标系里既不移动也不加速，即 ${}^{B}V_Q = {}^{B}\dot{V}_Q = 0$。此时相对加速度和科里奥利加速度双双消失，公式大幅简化为：

$$\boxed{\;{}^{A}\dot{V}_Q = {}^{A}\dot{V}_{BORG} + {}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q + {}^{A}\Omega_B \times \big({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q\big)\;}$$

> [!tip] 怎么判断该用简化版还是完整版？
> - **纯旋转关节（Revolute Joints）机械臂**：每个连杆上的任意点（如质心、下一关节原点）在当前连杆系中坐标固定 $\implies$ 用**简化版**。
> - **含移动关节（Prismatic Joints）机械臂**：伸缩杆会沿着当前连杆坐标系滑动（${}^{B}V_Q \neq 0$），一旦伸缩同时整条臂还在旋转，就会触发科里奥利项 $\implies$ 必须用**完整版**！

---

### 5.4 角加速度的合成法则（课件 Part 1 p.26）

假设 $\{B\}$ 相对 $\{A\}$ 以 ${}^{A}\Omega_B$ 旋转，$\{C\}$ 又相对 $\{B\}$ 以 ${}^{B}\Omega_C$ 旋转。角速度可以直接在同一个坐标系里做向量相加：

$${}^{A}\Omega_C = {}^{A}\Omega_B + {}^{A}R_B\,{}^{B}\Omega_C$$

两边对时间求导，对第二项套用**万能导数法则**（令 ${}^{B}X = {}^{B}\Omega_C$）：

$$\boxed{\;{}^{A}\dot{\Omega}_C = {}^{A}\dot{\Omega}_B + {}^{A}R_B\,{}^{B}\dot{\Omega}_C + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}\Omega_C\;}$$

> [!warning] 易错点警报：角加速度不能直接相加！
> 很多同学会漏掉最后一项 ${}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}\Omega_C$！
> - 什么时候它等于 $0$？当两根转轴**互相平行**时（比如平面二连杆机械臂，所有转轴都是 $Z$ 轴，平行向量叉乘为 $0$）。
> - 什么时候它**不为 $0$**？三维空间机械臂（如 6 轴工业臂的底座竖轴 + 大臂横轴），即使两个电机都匀速转动（$\ddot{\theta}_1 = \ddot{\theta}_2 = 0$），只要两个转轴不平行，连杆 2 的角加速度照样不为零！因为连杆 1 正在掰动连杆 2 的旋转轴方向！

---

## 6. 刚体的质量分布：转动惯量、惯性张量与平行轴定理

现在我们转入 Part 2（课件 Part 2 p.5–15）。高中的 $F=ma$ 只告诉我们“越重的东西越难推动”，那对于“转动”呢？是什么决定了一个物体难不难转起来？

### 6.1 物理直觉：花样滑冰与“哑铃转轴”实验

1. **花样滑冰运动员**：双臂张开时转得慢，双臂往胸口一收，转速瞬间飙升！总质量 $m$ 一克都没变，变化的是**质量离转轴的距离 $r$**。质量分布得越远离转轴，它越“抗拒转动”。
2. **平动 vs 转动的力学词典（课件 Part 2 p.5）**：

| 物理概念 | **平动（Linear）** | **转动（Angular）** |
| :--- | :--- | :--- |
| **惯性（Inertia）** | 质量（Mass）$m$（标量） | **惯性张量（Inertia Tensor）** $I$（$3\times 3$ 矩阵） |
| **速度（Velocity）** | 线速度 $v$ | 角速度 $\omega$ |
| **加速度（Acceleration）** | 线加速度 $a$ | 角加速度 $\alpha$（或 $\dot{\omega}$） |
| **动量（Momentum）** | 线动量 $p = mv$ | 角动量 $H = I\omega$ |
| **驱动（Driving）** | 力 $F$ | 力矩 $\tau$ |
| **运动方程（Equation）** | $F = ma$ | $\tau = I\alpha + \omega \times I\omega$ |

3. **从质点到连续刚体的转动惯量（Moment of Inertia）**（课件 Part 2 p.6–8）：
   - 单个质点（距转轴垂直距离 $r$）：$J = m r^2$
   - 多个质点组成的系统：$J = \sum_i m_i r_i^2$
   - 连续分布的刚体（切分成无数微元 $dm$ 累加）：$J = \int r^2\,dm$

> [!example] 课件杠铃微例题（Part 2 p.7）：同样的杠铃，换根轴转动惯量翻倍！
> 一根长为 $2R$ 的轻质细杆两端各挂一个质量为 $m$ 的哑铃片：
> - **绕中点垂直轴 $a$ 旋转**：两个哑铃片距轴均为 $R$，
>
> $$J_a = m R^2 + m R^2 = 2mR^2$$
>
> - **绕一端垂直轴 $b$ 旋转**：左端距轴 $0$，右端距轴 $2R$，
>
> $$J_b = m(0)^2 + m(2R)^2 = 4mR^2$$
>
> **深刻启示**：同一个物体，绕不同的轴转，转动惯量完全不同！只说“一个物体的转动惯量是多少”而不说**绕哪根轴**是毫无意义的。三维空间里物体可以绕任意方向的轴转，单个标量 $J$ 根本装不下全部信息——这就是为什么我们需要升级到 $3\times 3$ 的**惯性张量（Inertia Tensor）**！

---

### 6.2 惯性张量（Inertia Tensor）的严格定义与负号来源

- **转动惯量（Moment of Inertia）**：描述绕**某一条固定轴**转动的难易程度 $\to$ 标量。
- **惯性张量（Inertia Tensor）**：描述绕**某一个参考点（坐标系原点）**在三维任意方向转动的惯性分布 $\to$ $3\times 3$ 对称矩阵。

在固连于刚体的坐标系 $\{A\}$ 中，设微元体积 $dv$ 位于 ${}^{A}P = [x, y, z]^\top$，密度为 $\rho$（故微元质量 $dm = \rho\,dv$），则刚体相对于 $\{A\}$ 的**惯性张量**定义为（课件 Part 2 p.10）：

$${}^{A}I = \begin{bmatrix} I_{xx} & -I_{xy} & -I_{xz} \\ -I_{xy} & I_{yy} & -I_{yz} \\ -I_{xz} & -I_{yz} & I_{zz} \end{bmatrix}$$

其中：
- **对角线 3 项——转动惯量（Moments of Inertia）**（微元到对应坐标轴距离的平方积分）：

$$I_{xx} = \iiint_{V}(y^2 + z^2)\rho\,dv, \qquad I_{yy} = \iiint_{V}(x^2 + z^2)\rho\,dv, \qquad I_{zz} = \iiint_{V}(x^2 + y^2)\rho\,dv$$

  *记忆技巧*：一个点 $(x,y,z)$ 到 $X$ 轴的垂直距离平方正好是 $y^2+z^2$（缺谁补另外两个的平方和！）。

- **非对角线 3 项——惯性积（Products of Inertia）**（衡量质量分布相对于坐标面的“偏心 / 歪斜”程度）：

$$I_{xy} = \iiint_{V} xy\,\rho\,dv, \qquad I_{xz} = \iiint_{V} xz\,\rho\,dv, \qquad I_{yz} = \iiint_{V} yz\,\rho\,dv$$

> [!info]- 📐 为什么非对角线前面有负号？（从角动量严格推导）
> 刚体以角速度 $\omega$ 绕原点转动时，位矢 $r=[x,y,z]^\top$ 处的微元速度为 $v = \omega \times r$。总**角动量（Angular Momentum）**为：
>
> $$H = \int (r \times v)\,dm = \int \big(r \times (\omega \times r)\big)\,dm$$
>
> 套用向量三重积公式（BAC-CAB 法则：$a \times (b \times c) = b(a\cdot c) - c(a\cdot b)$）：
>
> $$r \times (\omega \times r) = (r \cdot r)\omega - r(r \cdot \omega) = \big[(r^\top r) I_3 - r r^\top\big]\omega$$
>
> 把 $\omega$ 提到积分外面，括号里的矩阵就是惯性张量 $I$：
>
> $$I = \int \big[(r^\top r) I_3 - r r^\top\big]\,dm = \int \left(\begin{bmatrix} x^2+y^2+z^2 & 0 & 0 \\ 0 & x^2+y^2+z^2 & 0 \\ 0 & 0 & x^2+y^2+z^2 \end{bmatrix} - \begin{bmatrix} x^2 & xy & xz \\ xy & y^2 & yz \\ xz & yz & z^2 \end{bmatrix}\right) dm$$
>
> $$= \int \begin{bmatrix} y^2+z^2 & -xy & -xz \\ -xy & x^2+z^2 & -yz \\ -xz & -yz & x^2+y^2 \end{bmatrix} dm$$
>
> **一锤定音**：负号天然来自 $-rr^\top$！这也保证了 $I$ 永远是**实对称矩阵**（$I = I^\top$）。

---

### 6.3 惯性张量的四大核心性质（课件 Part 2 p.15）

1. **对称面消零法则**：如果参考坐标系的某两个坐标轴构成刚体质量分布的**对称平面**，那么下标中含有“垂直于该对称面的坐标”的惯性积必定为 **$0$**。
   - *例子*：如果 $XY$ 平面是上下对称面（即每一个 $+z$ 处都有等质量的 $-z$），那么 $I_{xz} = \iiint xz\rho\,dv = 0$，$I_{yz} = \iiint yz\rho\,dv = 0$（正负两两抵消！）。
2. **正负号规律**：**转动惯量（对角线）必须永远严格大于零**（平方积分）；**惯性积（非对角线）可正、可负、可为零**（衡量偏斜方向）。
3. **迹不变量（Trace Invariant）**：无论如何旋转参考坐标系，三个转动惯量之和保持不变：

$$\operatorname{tr}(I) = I_{xx} + I_{yy} + I_{zz} = 2\iiint_V (x^2 + y^2 + z^2)\rho\,dv = \text{常数}$$

4. **主轴与主转动惯量（衔接 Lecture 4 特征分解）**：因为 $I$ 是实对称矩阵，根据线性代数的谱定理，它一定可以对角化：
   - $I$ 的三个**特征值（Eigenvalues）**称为**主转动惯量（Principal Moments of Inertia）**；
   - 对应的三个互相正交的**特征向量（Eigenvectors）**称为**主轴（Principal Axes）**。
   - 当坐标系选在主轴上时，惯性积全为 $0$，惯性张量变为清爽的对角阵，旋转最平稳不抖动！

---

### 6.4 完整手算例题：均匀长方体的惯性张量（课件 Part 2 p.11–14）

> [!info]- 🔧 前置知识速补：三重积分怎么拆成三个一重积分？
> 别被 $\iiint$ 三个蛇形符号吓到！在长方体区域 $x \in [0, w],\, y \in [0, l],\, z \in [0, h]$ 上算三重积分，只需要像剥洋葱一样**从里往外一层一层算普通定积分**，算哪一层就把另外两个字母当成普通数字（常数）！
> - 最常用的三条高中积分公式：
>
> $$\int_0^a C\,du = C a \quad (\text{常数积分}), \qquad \int_0^a u\,du = \frac{a^2}{2}, \qquad \int_0^a u^2\,du = \frac{a^3}{3}$$

**题目设定（课件 Part 2 p.11）：**
求密度均匀为 $\rho$ 的长方体相对于坐标系 $\{A\}$ 的惯性张量。坐标系 $\{A\}$ 的原点位于长方体的一个**顶点（角落）**上，三个边长方向为：
- 沿 $\hat{X}$ 轴长度：$w$（即 $x \in [0, w]$）
- 沿 $\hat{Y}$ 轴长度：$l$（即 $y \in [0, l]$）
- 沿 $\hat{Z}$ 轴长度：$h$（即 $z \in [0, h]$）
- 总质量：$m = \rho l w h$

#### 第一步：计算对角线转动惯量 $I_{xx}, I_{yy}, I_{zz}$

$$I_{xx} = \int_0^h \int_0^l \int_0^w (y^2 + z^2)\,\rho\,dx\,dy\,dz$$

1. **最内层对 $x$ 积分**（此时 $y, z, \rho$ 全是常数，从 $0$ 积到 $w$ 直接乘以 $w$）：

$$= \int_0^h \int_0^l (y^2 + z^2)\,w\rho\,dy\,dz$$

2. **中间层对 $y$ 积分**（此时 $z, w, \rho$ 是常数；$\int_0^l y^2\,dy = \frac{l^3}{3}$，$\int_0^l z^2\,dy = z^2 l$）：

$$= \int_0^h \left(\frac{l^3}{3} + z^2 l\right) w\rho\,dz$$

3. **最外层对 $z$ 积分**（$\int_0^h \frac{l^3}{3}\,dz = \frac{h l^3}{3}$，$\int_0^h z^2 l\,dz = \frac{h^3 l}{3}$）：

$$= \left(\frac{h l^3 w}{3} + \frac{h^3 l w}{3}\right)\rho = \frac{\rho l w h}{3}(l^2 + h^2)$$

4. **代入总质量 $m = \rho l w h$**：

$$\boxed{\;I_{xx} = \frac{m}{3}(l^2 + h^2)\;}$$

根据完全对称的轮换关系（$x \leftrightarrow w, y \leftrightarrow l, z \leftrightarrow h$），直接写出另外两项：

$$I_{yy} = \frac{m}{3}(w^2 + h^2), \qquad I_{zz} = \frac{m}{3}(l^2 + w^2)$$

#### 第二步：计算非对角线惯性积 $I_{xy}, I_{xz}, I_{yz}$

$$I_{xy} = \int_0^h \int_0^l \int_0^w xy\,\rho\,dx\,dy\,dz$$

1. **对 $x$ 积分**（$\int_0^w x\,dx = \frac{w^2}{2}$）：

$$= \int_0^h \int_0^l \frac{w^2}{2} y\,\rho\,dy\,dz$$

2. **对 $y$ 积分**（$\int_0^l y\,dy = \frac{l^2}{2}$）：

$$= \int_0^h \frac{w^2 l^2}{4}\,\rho\,dz$$

3. **对 $z$ 积分**（直接乘以 $h$，再用 $m = \rho l w h$ 化简）：

$$= \frac{w^2 l^2 h \rho}{4} = \frac{\rho l w h}{4}\,wl = \frac{m}{4}wl$$

同理可得 $I_{xz} = \dfrac{m}{4}hw$，$I_{yz} = \dfrac{m}{4}hl$。

#### 第三步：拼装顶点系 $\{A\}$ 下的惯性张量

$$
{}^{A}I = \begin{bmatrix}
\dfrac{m}{3}(l^2+h^2) & -\dfrac{m}{4}wl & -\dfrac{m}{4}hw \\[10pt]
-\dfrac{m}{4}wl & \dfrac{m}{3}(w^2+h^2) & -\dfrac{m}{4}hl \\[10pt]
-\dfrac{m}{4}hw & -\dfrac{m}{4}hl & \dfrac{m}{3}(l^2+w^2)
\end{bmatrix}
$$

> [!caution] 课件印刷勘误提醒（Part 2 p.13）
> 原课件 Part 2 第 13 页的矩阵 ${}^{A}I$ 中，第 1 行第 2 列漏印了一个 $w$（写成了 $-\frac{m}{4}l$），对称位置的第 2 行第 1 列则正确写着 $-\frac{m}{4}wl$。正确元素应为 $-\frac{m}{4}wl$。

#### 第四步：如果把坐标系原点挪到质心 $\{C\}$ 呢？（课件 Part 2 p.14）

把原点平移到长方体几何中心（即质心 $C$），此时积分区间全部变成对称区间 $x \in [-w/2, w/2],\, y \in [-l/2, l/2],\, z \in [-h/2, h/2]$：
- 所有三个坐标平面都是对称面 $\implies$ 所有惯性积全变为 **$0$**（${}^{C}I_{xy} = {}^{C}I_{xz} = {}^{C}I_{yz} = 0$）；
- 转动惯量系数从 $\frac{1}{3}$ 缩小到 $\frac{1}{12}$（因为质心离各点最近，转起来最省力！）：

$$
\boxed{\;{}^{C}I = \begin{bmatrix}
\dfrac{m}{12}(h^2+l^2) & 0 & 0 \\[10pt]
0 & \dfrac{m}{12}(w^2+h^2) & 0 \\[10pt]
0 & 0 & \dfrac{m}{12}(l^2+w^2)
\end{bmatrix}\;}
$$

---

### 6.5 平行轴定理（Parallel Axis Theorem）

既然“原点挪一下，惯性张量全变了”，有没有不用重新做三重积分的快捷换算公式？有——**平行轴定理（Parallel Axis Theorem）**！

- **一维标量版（绕平行轴平移距离 $d$）**：

$$I_A = I_C + m d^2$$

- **三维张量版（质心系 $\{C\}$ 原点平移向量 $d = [d_x, d_y, d_z]^\top$ 到平行坐标系 $\{A\}$）**：

$$\boxed{\;{}^{A}I = {}^{C}I + m\big[(d^\top d) I_3 - d\,d^\top\big]\;}$$

  展开写出来就是：
  - 对角线（例如 $zz$）：${}^{A}I_{zz} = {}^{C}I_{zz} + m(d_x^2 + d_y^2)$
  - 非对角线（例如 $xy$）：${}^{A}I_{xy} = {}^{C}I_{xy} + m d_x d_y$（注意矩阵中带负号为 $-{}^{A}I_{xy} = -{}^{C}I_{xy} - m d_x d_y$）

**用刚才的长方体秒验证：** 从质心到角落的平移向量为 $d = [w/2,\, l/2,\, h/2]^\top$：
- 验证 $I_{zz}$：

$${}^{A}I_{zz} = \frac{m}{12}(l^2 + w^2) + m\left(\frac{w^2}{4} + \frac{l^2}{4}\right) = \frac{m}{12}(l^2 + w^2) + \frac{3m}{12}(l^2 + w^2) = \frac{m}{3}(l^2 + w^2) \quad \checkmark$$

- 验证 $I_{xy}$：

$${}^{A}I_{xy} = 0 + m\left(\frac{w}{2}\right)\left(\frac{l}{2}\right) = \frac{m}{4}wl \quad \checkmark$$

> [!warning] 易错点警报：平行轴定理只能“从质心出发”！
> 公式中的 $I_C$ **必须是过质心的惯性张量**！绝不能直接把任意非质心点 $A$ 平移到另一个非质心点 $B$（必须先回退到质心 $C$，再平移到 $B$）。

---

## 7. 牛顿-欧拉法（Newton–Euler Formulation）：从单刚体到双向递推

准备好了加速度公式和惯性张量，我们终于可以请出机器人动力学的**第一大法宝——牛顿-欧拉法**（课件 Part 2 p.17–29）。

### 7.1 单刚体的两大方程：牛顿方程 + 欧拉方程

一个自由刚体在三维空间中有 $6$ 个自由度（$3$ 个平动 $+ 3$ 个转动），恰好由两条方程完全决定：

1. **牛顿方程（Newton's Equation）——管质心平动（3 个标量方程）**：

$$\boxed{\;F = m\,\dot{v}_C\;}$$

   其中 $F$ 是作用在刚体上的**合外力**，$m$ 是总质量，$\dot{v}_C$ 是**质心（Center of Mass, COM）**的线加速度。无论刚体怎么翻滚，它的质心都像一个质点一样服从 $F = m\dot{v}_C$。

2. **欧拉方程（Euler's Equation）——管绕质心转动（3 个标量方程）**：

$$\boxed{\;\tau = {}^{C}I\,\dot{\omega} + \omega \times \big({}^{C}I\,\omega\big)\;}$$

   其中 $\tau$（递推中常记为 $N$）是作用在刚体上关于质心的**合力矩**，${}^{C}I$ 是在**质心固连坐标系 $\{C\}$** 中表达的惯性张量，$\omega, \dot{\omega}$ 为刚体角速度与角加速度。

> [!info]- 🔧 前置知识速补：力矩 $\tau = r \times F$、角动量 $H = I\omega$ 与“陀螺项”从哪来？
> 1. **力矩（Torque / Moment）**：$\tau = r \times F$，其中 $r$ 是从转轴/质心指向力作用点的**力臂向量**。力臂越长、力越垂直于杆子，掰动效果越猛。
> 2. **为什么欧拉方程比 $F=ma$ 多出一项 $\omega \times ({}^{C}I\omega)$？**
>    - **牛顿-欧拉本质是动量定理**：
>      - 平动：合外力 $=$ 线动量变化率 $\implies F = \dfrac{d}{dt}(m v_C) = m\dot{v}_C$。
>      - 转动：合力矩 $=$ **在惯性系中观测的**角动量 $H = {}^{C}I\omega$ 的变化率！
>    - **严格推导（用第 3 节的输运定理）**：角动量向量 $H = {}^{C}I\omega$ 是写在随刚体一起旋转的质心系 $\{C\}$ 里的（这样 ${}^{C}I$ 才是常数矩阵，不会随转动变化！）。站在静止惯性系里对这个旋转系里的向量 $H$ 求导，直接套用输运定理 $\left.\frac{dH}{dt}\right|_{\text{惯性}} = \left.\frac{dH}{dt}\right|_{\text{体固}} + \omega \times H$：
>
> $$\tau = {}^{C}I\dot{\omega} + \omega \times \big({}^{C}I\omega\big)$$
>    - **课件 Part 2 p.19 的等价直观写法**：如果从惯性系看，$I$ 随刚体转动而随时间变化，按乘积求导 $\tau = \frac{d}{dt}(I\omega) = I\dot{\omega} + \dot{I}\omega$，类比旋转向量求导法则 $\dot{Q}=\omega\times Q$，把 $\dot{I}\omega$ 记作 $\omega \times I\omega$，同样得到 $\tau = I\dot{\omega} + \omega \times I\omega$。
> 3. **陀螺项（Gyroscopic Term）$\omega \times ({}^{C}I\omega)$ 的物理画面**：
>    - 如果你绕着物体的**主轴**旋转，${}^{C}I\omega$ 与 $\omega$ 平行，叉乘为 $0$，方程退化为中学式的 $\tau = I\dot{\omega}$。
>    - 如果你歪着轴转（非主轴，比如没做动平衡的汽车轮胎），角动量 $H$ 和转轴 $\omega$ 不重合，陀螺项就不为零，会产生剧烈的周期性晃动力矩！

---

### 7.2 【热身例题 1】一维弹簧-质量小车（课件 Part 2 p.20）

在直接挑战二连杆机械臂之前，先用最简单的 1 自由度模型热热身！

**题目设定**：质量为 $m$ 的小车放在光滑水平面上，左侧连着劲度系数为 $k$ 的弹簧（另一端固定在墙上），右侧受到水平拉力 $F$，小车向右偏离平衡位置的位移为 $x$。求动力学方程。

**牛顿法求解（画受力分析图）**：
- 水平向右：外拉力 $F$
- 水平向左：弹簧拉回力 $kx$
- 合外力 $=$ 质量 $\times$ 加速度：

$$F - kx = ma = m\ddot{x} \implies \boxed{\;F = m\ddot{x} + kx\;}$$

*极度直观，一眼秒杀！等会儿到第 8 节，我们再用拉格朗日法重算一遍这辆小车，体会两种思路的区别。*

---

### 7.3 多连杆牛顿-欧拉双向递推算法（Recursive Newton–Euler, RNEA）

对于有 $n$ 根连杆的机械臂，如果把 $6n$ 个方程联立手解，工作量会爆炸。Luh、Walker 和 Paul 在 1980 年利用串联机械臂的**链式结构**，提出了复杂度仅为 **$O(n)$** 的**双向递推算法**：

```mermaid
flowchart TB
    subgraph Fwd["第一趟：前向递推 Forward Propagation (基座 0 → 末端 n)"]
        direction LR
        F0["初始化基座\nω₀=0, ω̇₀=0\nv̇₀ = g·Ŷ₀ (重力等效)"] --> F1["逐杆外推运动量\n算 ωᵢ, ω̇ᵢ, v̇ᵢ, v̇_Ci"]
        F1 --> F2["代入牛顿-欧拉方程\n算每杆合外力 Fᵢ 与合力矩 Nᵢ"]
    end

    subgraph Bwd["第二趟：后向递推 Backward Propagation (末端 n → 基座 1)"]
        direction LR
        B0["初始化末端外载\nf_{n+1}=0, n_{n+1}=0\n(或已知接触外力)"] --> B1["逐杆内推关节作用力\n算 fᵢ 与力矩 nᵢ"]
        B1 --> B2["投影到关节转轴\nτᵢ = nᵢᵀ · Ẑᵢ"]
    end

    Fwd --> Bwd
```

#### 完整递推公式（纯旋转关节，所有向量均在当前连杆坐标系 $\{i\}$ 中表达）

**1. 前向递推（$i = 1 \to n$，基座向末端传速度、加速度、惯性力）：**

- 连杆角速度（上一杆角速度转过来 $+$ 本关节转速）：

$${}^{i}\omega_i = {}^{i}R_{i-1}\,{}^{i-1}\omega_{i-1} + \dot{\theta}_i\,{}^{i}\hat{Z}_i$$

- 连杆角加速度（套用 5.4 节角加速度合成公式）：

$${}^{i}\dot{\omega}_i = {}^{i}R_{i-1}\,{}^{i-1}\dot{\omega}_{i-1} + {}^{i}R_{i-1}\,{}^{i-1}\omega_{i-1} \times \dot{\theta}_i\,{}^{i}\hat{Z}_i + \ddot{\theta}_i\,{}^{i}\hat{Z}_i$$

- 关节 $i$ 原点的线加速度（套用 5.3 节刚体线加速度简化公式）：

$${}^{i}\dot{v}_i = {}^{i}R_{i-1}\Big[{}^{i-1}\dot{v}_{i-1} + {}^{i-1}\dot{\omega}_{i-1} \times {}^{i-1}P_i + {}^{i-1}\omega_{i-1} \times \big({}^{i-1}\omega_{i-1} \times {}^{i-1}P_i\big)\Big]$$

- 连杆 $i$ 质心 $C_i$ 的线加速度：

$${}^{i}\dot{v}_{Ci} = {}^{i}\dot{v}_i + {}^{i}\dot{\omega}_i \times {}^{i}P_{Ci} + {}^{i}\omega_i \times \big({}^{i}\omega_i \times {}^{i}P_{Ci}\big)$$

- 由牛顿-欧拉方程算每根连杆所需的净力与净力矩：

$${}^{i}F_i = m_i\,{}^{i}\dot{v}_{Ci}, \qquad {}^{i}N_i = {}^{Ci}I_i\,{}^{i}\dot{\omega}_i + {}^{i}\omega_i \times \big({}^{Ci}I_i\,{}^{i}\omega_i\big)$$

**2. 后向递推（$i = n \to 1$，末端向基座反推关节支撑力与驱动力矩）：**

- 关节 $i$ 施加给连杆 $i$ 的力（既要驱动自己 ${}^{i}F_i$，又要扛住下一杆传回来的反作用力）：

$${}^{i}f_i = {}^{i}R_{i+1}\,{}^{i+1}f_{i+1} + {}^{i}F_i$$

- 关节 $i$ 施加给连杆 $i$ 的力矩（自身旋转力矩 $+$ 下一杆传回来的力矩 $+$ 自身惯性力产生的力臂力矩 $+$ 下一杆反作用力产生的力臂力矩）：

$${}^{i}n_i = {}^{i}N_i + {}^{i}R_{i+1}\,{}^{i+1}n_{i+1} + {}^{i}P_{Ci} \times {}^{i}F_i + {}^{i}P_{i+1} \times \big({}^{i}R_{i+1}\,{}^{i+1}f_{i+1}\big)$$

- 提取沿关节旋转轴 $\hat{Z}_i$ 方向的分量，即得**电机需要输出的关节驱动力矩**（其余方向的分量全由机械轴承的刚性结构硬扛住了）：

$$\boxed{\;\tau_i = {}^{i}n_i^\top\,{}^{i}\hat{Z}_i\;}$$

> [!tip] 重力等效黑科技（The Gravity Trick，课件 Part 2 p.23）
> 递推公式里怎么没看见重力 $m_i g$？
> 工程师用了一个神来之笔（源自爱因斯坦的**等效原理**）：在初始化基座加速度时，不设 ${}^{0}\dot{v}_0 = 0$，而是直接设为**竖直向上加速 $g$**：
>
> $${}^{0}\dot{v}_0 = g\,\hat{Y}_0 \quad (\text{假设 } \hat{Y}_0 \text{ 竖直向上})$$
>
> **物理直觉**：把机器人放进一台以加速度 $g$ 向上猛冲的太空电梯里，每一根连杆感受到的惯性效果，与放在地球重力场中**完全一模一样**！通过前向递推，这个 $g$ 会自动无缝传递到每一根连杆的质心加速度里，连一行额外代码都不用写！

---

### 7.4 【核心例题 2】平面二连杆机械臂——牛顿-欧拉完整推导（课件 Part 2 p.21–29）

这是整门课最核心的推导大题，我们来**一步不跳**地走完！

#### 题目设定与已知简化（Part 2 p.21–23）
平面 2R 机械臂在竖直平面内运动（$\hat{X}_0$ 水平向右，$\hat{Y}_0$ 竖直向上，$\hat{Z}$ 垂直纸面向外）：
- 连杆长度 $l_1, l_2$，关节角 $\theta_1, \theta_2$（均逆时针为正），已知 $\theta_1,\theta_2,\dot{\theta}_1,\dot{\theta}_2,\ddot{\theta}_1,\ddot{\theta}_2$。
- **质点简化假设**：每根连杆的全部质量 $m_1, m_2$ 分别集中在其**远端（Distal End）**：
  - 质心位矢：${}^{1}P_{C1} = l_1\hat{X}_1 = [l_1,0,0]^\top$，${}^{2}P_{C2} = l_2\hat{X}_2 = [l_2,0,0]^\top$，且下一关节原点 ${}^{1}P_2 = l_1\hat{X}_1$。
  - 质点无体积，故绕自身质心的惯性张量为零：${}^{C1}I_1 = 0$，${}^{C2}I_2 = 0 \implies {}^{1}N_1 = {}^{2}N_2 = 0$。
- 边界条件：基座不转（$\omega_0 = \dot{\omega}_0 = 0$），基座重力等效（${}^{0}\dot{v}_0 = [0, g, 0]^\top$），末端无外载（$f_3 = 0,\, n_3 = 0$）。
- 相邻坐标系绕 $Z$ 轴的旋转矩阵：

$${}^{i}R_{i+1} = \begin{bmatrix} c_{i+1} & -s_{i+1} & 0 \\ s_{i+1} & c_{i+1} & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad {}^{i+1}R_i = \big({}^{i}R_{i+1}\big)^\top = \begin{bmatrix} c_{i+1} & s_{i+1} & 0 \\ -s_{i+1} & c_{i+1} & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

---

#### 第一趟：前向递推（算速度和加速度）

**▶ 连杆 1（$i=1$）**

1. 角速度与角加速度（基座不转，直接就是关节 1 的转动）：

$${}^{1}\omega_1 = \begin{bmatrix} 0 \\ 0 \\ \dot{\theta}_1 \end{bmatrix}, \qquad {}^{1}\dot{\omega}_1 = \begin{bmatrix} 0 \\ 0 \\ \ddot{\theta}_1 \end{bmatrix}$$

2. 关节 1 原点线加速度（把基座的向上重力等效加速度转到 $\{1\}$ 系下）：

$${}^{1}\dot{v}_1 = {}^{1}R_0\,{}^{0}\dot{v}_0 = \begin{bmatrix} c_1 & s_1 & 0 \\ -s_1 & c_1 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 0 \\ g \\ 0 \end{bmatrix} = \begin{bmatrix} g s_1 \\ g c_1 \\ 0 \end{bmatrix}$$

3. 质心 $C_1$ 的线加速度（分别算切向和向心两项叉乘）：
   - 切向项：${}^{1}\dot{\omega}_1 \times {}^{1}P_{C1} = [0,0,\ddot{\theta}_1]^\top \times [l_1,0,0]^\top = [0,\; l_1\ddot{\theta}_1,\; 0]^\top$
   - 向心项：${}^{1}\omega_1 \times ({}^{1}\omega_1 \times {}^{1}P_{C1}) = [0,0,\dot{\theta}_1]^\top \times [0,\; l_1\dot{\theta}_1,\; 0]^\top = [-l_1\dot{\theta}_1^2,\; 0,\; 0]^\top$（负号说明指向关节 1 圆心！）
   - 三项相加：

$${}^{1}\dot{v}_{C1} = \begin{bmatrix} 0 \\ l_1\ddot{\theta}_1 \\ 0 \end{bmatrix} + \begin{bmatrix} -l_1\dot{\theta}_1^2 \\ 0 \\ 0 \end{bmatrix} + \begin{bmatrix} g s_1 \\ g c_1 \\ 0 \end{bmatrix} = \begin{bmatrix} -l_1\dot{\theta}_1^2 + g s_1 \\ l_1\ddot{\theta}_1 + g c_1 \\ 0 \end{bmatrix}$$

4. 连杆 1 净惯性力：

$${}^{1}F_1 = m_1\,{}^{1}\dot{v}_{C1} = \begin{bmatrix} -m_1 l_1 \dot{\theta}_1^2 + m_1 g s_1 \\ m_1 l_1 \ddot{\theta}_1 + m_1 g c_1 \\ 0 \end{bmatrix}$$

**▶ 连杆 2（$i=2$）**

1. 角速度与角加速度（两根转轴都平行于 $\hat{Z}$，交叉项 $\omega_1 \times \dot{\theta}_2\hat{Z}_2 = 0$，直接相加！）：

$${}^{2}\omega_2 = \begin{bmatrix} 0 \\ 0 \\ \dot{\theta}_1 + \dot{\theta}_2 \end{bmatrix}, \qquad {}^{2}\dot{\omega}_2 = \begin{bmatrix} 0 \\ 0 \\ \ddot{\theta}_1 + \ddot{\theta}_2 \end{bmatrix}$$

2. 关节 2 原点线加速度（因为质点 $m_1$ 正好在关节 2 处，${}^{1}P_2 = {}^{1}P_{C1}$，所以关节 2 在 $\{1\}$ 系下的加速度就是 ${}^{1}\dot{v}_{C1}$，只需左乘 ${}^{2}R_1$ 转入 $\{2\}$ 系）：

$${}^{2}\dot{v}_2 = {}^{2}R_1\,{}^{1}\dot{v}_{C1} = \begin{bmatrix} c_2 & s_2 & 0 \\ -s_2 & c_2 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} -l_1\dot{\theta}_1^2 + g s_1 \\ l_1\ddot{\theta}_1 + g c_1 \\ 0 \end{bmatrix} = \begin{bmatrix} l_1\ddot{\theta}_1 s_2 - l_1\dot{\theta}_1^2 c_2 + g(s_1 c_2 + c_1 s_2) \\ l_1\ddot{\theta}_1 c_2 + l_1\dot{\theta}_1^2 s_2 + g(c_1 c_2 - s_1 s_2) \\ 0 \end{bmatrix}$$

   用和角公式 $s_1 c_2 + c_1 s_2 = s_{12}$ 和 $c_1 c_2 - s_1 s_2 = c_{12}$ 化简：

$${}^{2}\dot{v}_2 = \begin{bmatrix} l_1\ddot{\theta}_1 s_2 - l_1\dot{\theta}_1^2 c_2 + g s_{12} \\ l_1\ddot{\theta}_1 c_2 + l_1\dot{\theta}_1^2 s_2 + g c_{12} \\ 0 \end{bmatrix}$$

3. 质心 $C_2$ 的线加速度与连杆 2 净惯性力（加上连杆 2 自身的切向与向心项）：

$${}^{2}\dot{v}_{C2} = \begin{bmatrix} 0 \\ l_2(\ddot{\theta}_1+\ddot{\theta}_2) \\ 0 \end{bmatrix} + \begin{bmatrix} -l_2(\dot{\theta}_1+\dot{\theta}_2)^2 \\ 0 \\ 0 \end{bmatrix} + {}^{2}\dot{v}_2$$

$${}^{2}F_2 = m_2\,{}^{2}\dot{v}_{C2} = \begin{bmatrix} m_2 l_1 \ddot{\theta}_1 s_2 - m_2 l_1 \dot{\theta}_1^2 c_2 + m_2 g s_{12} - m_2 l_2 (\dot{\theta}_1+\dot{\theta}_2)^2 \\ m_2 l_1 \ddot{\theta}_1 c_2 + m_2 l_1 \dot{\theta}_1^2 s_2 + m_2 g c_{12} + m_2 l_2 (\ddot{\theta}_1+\ddot{\theta}_2) \\ 0 \end{bmatrix}$$

---

#### 第二趟：后向递推（算力与关节力矩）

**▶ 连杆 2（$i=2$）**

末端无外载（$f_3 = n_3 = 0$），且质点 ${}^{2}N_2 = 0$，故：

$${}^{2}f_2 = {}^{2}F_2$$

$${}^{2}n_2 = {}^{2}P_{C2} \times {}^{2}F_2 = \begin{bmatrix} l_2 \\ 0 \\ 0 \end{bmatrix} \times \begin{bmatrix} {}^{2}F_{2x} \\ {}^{2}F_{2y} \\ 0 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \\ l_2 \cdot {}^{2}F_{2y} \end{bmatrix}$$

代入 ${}^{2}F_{2y}$ 立得：

$${}^{2}n_2 = \begin{bmatrix} 0 \\ 0 \\ m_2 l_1 l_2 c_2 \ddot{\theta}_1 + m_2 l_1 l_2 s_2 \dot{\theta}_1^2 + m_2 l_2 g c_{12} + m_2 l_2^2(\ddot{\theta}_1+\ddot{\theta}_2) \end{bmatrix}$$

提取 $Z$ 分量，**关节 2 的力矩 $\tau_2$ 已经出炉！**

$$\boxed{\;\tau_2 = m_2 l_1 l_2 c_2 \ddot{\theta}_1 + m_2 l_1 l_2 s_2 \dot{\theta}_1^2 + m_2 l_2 g c_{12} + m_2 l_2^2(\ddot{\theta}_1 + \ddot{\theta}_2)\;}$$

**▶ 连杆 1（$i=1$）**

把关节 2 的力转回 $\{1\}$ 系并加上连杆 1 自身的力：

$${}^{1}f_1 = {}^{1}R_2\,{}^{2}f_2 + {}^{1}F_1$$

力矩方程（${}^{1}N_1 = 0$）：

$${}^{1}n_1 = \underbrace{{}^{1}R_2\,{}^{2}n_2}_{\text{第 1 项}} + \underbrace{{}^{1}P_{C1} \times {}^{1}F_1}_{\text{第 2 项}} + \underbrace{{}^{1}P_2 \times \big({}^{1}R_2\,{}^{2}f_2\big)}_{\text{第 3 项}}$$

逐项把这 3 块的 $Z$ 分量算得清清楚楚（对应课件 Part 2 p.28）：
1. **第 1 项**（绕 $Z$ 轴旋转不改变 $Z$ 分量）：

$$({}^{1}R_2\,{}^{2}n_2)_z = m_2 l_1 l_2 c_2 \ddot{\theta}_1 + m_2 l_1 l_2 s_2 \dot{\theta}_1^2 + m_2 l_2 g c_{12} + m_2 l_2^2(\ddot{\theta}_1+\ddot{\theta}_2)$$

2. **第 2 项**（$[l_1,0,0]^\top \times {}^{1}F_1$，直接取 $l_1 \cdot {}^{1}F_{1y}$）：

$$({}^{1}P_{C1} \times {}^{1}F_1)_z = m_1 l_1^2 \ddot{\theta}_1 + m_1 l_1 g c_1$$
3. **第 3 项**（$[l_1,0,0]^\top \times ({}^{1}R_2\,{}^{2}f_2)$，直接取 $l_1 \cdot ({}^{1}R_2\,{}^{2}f_2)_y = l_1\big(s_2\,{}^{2}F_{2x} + c_2\,{}^{2}F_{2y}\big)$）：
   我们来一项一项展开合并（利用 $s_2^2 + c_2^2 = 1$、$-s_2 c_2 + c_2 s_2 = 0$ 以及差角公式 $s_2 s_{12} + c_2 c_{12} = \cos(\theta_1+\theta_2-\theta_2) = c_1$）：
   - $\ddot{\theta}_1$ 项：$m_2 l_1^2 \ddot{\theta}_1 (s_2^2 + c_2^2) = m_2 l_1^2 \ddot{\theta}_1$
   - $\dot{\theta}_1^2$ 项：$m_2 l_1^2 \dot{\theta}_1^2 (-s_2 c_2 + c_2 s_2) = 0$（完美抵消！）
   - 重力项：$m_2 l_1 g (s_2 s_{12} + c_2 c_{12}) = m_2 l_1 g c_1$
   - 连杆 2 向心/切向项：$-m_2 l_1 l_2 s_2 (\dot{\theta}_1 + \dot{\theta}_2)^2 + m_2 l_1 l_2 c_2 (\ddot{\theta}_1 + \ddot{\theta}_2)$

   把这 3 项全部加起来，展开 $-m_2 l_1 l_2 s_2 (\dot{\theta}_1^2 + 2\dot{\theta}_1\dot{\theta}_2 + \dot{\theta}_2^2)$ 后，它里面的 $-m_2 l_1 l_2 s_2 \dot{\theta}_1^2$ 与第 1 项里的 $+m_2 l_1 l_2 s_2 \dot{\theta}_1^2$ **刚好正负抵消**！最终得到**关节 1 的力矩 $\tau_1$**：

$$
\boxed{\begin{aligned}
\tau_1 = {} & m_2 l_2^2 (\ddot{\theta}_1 + \ddot{\theta}_2) + m_2 l_1 l_2 c_2 (2\ddot{\theta}_1 + \ddot{\theta}_2) + (m_1 + m_2) l_1^2 \ddot{\theta}_1 \\
& - m_2 l_1 l_2 s_2 \dot{\theta}_2^2 - 2 m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2 + m_2 l_2 g c_{12} + (m_1 + m_2) l_1 g c_1
\end{aligned}}
$$

---

## 8. 拉格朗日法（Lagrangian Formulation）：能量视角的“降维打击”

做完刚才的牛顿-欧拉推导，你是不是感觉满屏都是旋转矩阵和叉乘，稍微丢一个负号就全盘皆输？现在，请出机器人动力学的**第二大法宝——拉格朗日法**（课件 Part 2 p.31–41），它只和**能量（标量）**打交道，彻底告别三维向量叉乘和受力分析图！

### 8.1 物理直觉：为什么不画受力分析图也能算出关节力矩？

在牛顿力学里，两根连杆之间的轴承会产生复杂的**约束内力（Internal Constraint Forces）**（比如关节处互相拉扯的支撑力），牛顿-欧拉法必须把这些内力一个个算出来再消掉。
但机械臂的关节轴承是刚性的——**理想约束力永远垂直于运动方向，根本不做功！**
拉格朗日发现：既然约束力不做功，那我干脆只盯着整个系统的**总动能（Kinetic Energy）$E_k$** 和**总势能（Potential Energy）$E_p$**，把它们相减做成一个纯标量函数，然后机械地求几个偏导数，约束内力就**自动蒸发**了，剩下的直接就是驱动力矩 $\tau$！

> [!info]- 🔧 前置知识速补：广义坐标、偏导数 vs 全导数
> 1. **广义坐标（Generalized Coordinates）$q$**：能唯一且无冗余地确定整个机器人姿态的独立坐标集合。对机械臂来说，$q = [\theta_1, \theta_2, \dots, \theta_n]^\top$ 就是各关节变量。
> 2. **偏导数（Partial Derivative）$\dfrac{\partial \mathcal{L}}{\partial q_i}$ 和 $\dfrac{\partial \mathcal{L}}{\partial \dot{q}_i}$**：
>    - **极其重要！**在求偏导时，必须把 $q_1, \dots, q_n$ 和 $\dot{q}_1, \dots, \dot{q}_n$ 当作 **$2n$ 个完全独立的普通字母**！
>    - 比如 $\mathcal{L} = c_2 \dot{\theta}_1 \dot{\theta}_2$：对 $\dot{\theta}_1$ 求偏导时，把 $c_2$ 和 $\dot{\theta}_2$ 全当常数，得 $c_2 \dot{\theta}_2$；对 $\theta_2$ 求偏导时，把 $\dot{\theta}_1, \dot{\theta}_2$ 当常数，只对 $c_2 = \cos\theta_2$ 求导得 $-s_2 \dot{\theta}_1 \dot{\theta}_2$。
> 3. **对时间的全导数（Total Time Derivative）$\dfrac{d}{dt}(\cdots)$**：
>    - 此时**一切都恢复成时间 $t$ 的函数**！用链式法则，每个含 $\theta_i$ 或 $\dot{\theta}_i$ 的因子都要对 $t$ 求导：
>
> $$\frac{d}{dt}(\dot{\theta}_i) = \ddot{\theta}_i, \qquad \frac{d}{dt}(\cos\theta_2) = -\sin\theta_2 \cdot \dot{\theta}_2 = -s_2 \dot{\theta}_2$$

---

### 8.2 拉格朗日函数与欧拉-拉格朗日方程（课件 Part 2 p.31–33）

> **定义（拉格朗日函数，Lagrangian）**：系统总动能与总势能之差（标量函数）：
>
> $$\mathcal{L}(q, \dot{q}) = E_k(q, \dot{q}) - E_p(q)$$
>
> **定理（欧拉-拉格朗日方程，Euler–Lagrange Equation）**：
>
> $$\boxed{\;\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} = \tau_i, \qquad i = 1, \dots, n\;}$$

> [!info]- 📜 进阶选读：欧拉-拉格朗日方程是怎么从牛顿第二定律推导出来的？
> 从**达朗贝尔原理（d'Alembert's Principle）**（动态版虚功原理）出发：$\sum_i (F_i - m_i a_i)\cdot \delta r_i = 0$。
> 将每个质点的位置写成广义坐标的函数 $r_i = r_i(q)$，则 $\delta r_i = \sum_j \frac{\partial r_i}{\partial q_j}\delta q_j$，代入得：
>
> $$\sum_j \left(\underbrace{\sum_i F_i \cdot \frac{\partial r_i}{\partial q_j}}_{\text{广义力 } Q_j} - \sum_i m_i a_i \cdot \frac{\partial r_i}{\partial q_j}\right)\delta q_j = 0$$
>
> 由微积分恒等式可证 $\sum_i m_i a_i \cdot \frac{\partial r_i}{\partial q_j} = \frac{d}{dt}\left(\frac{\partial E_k}{\partial \dot{q}_j}\right) - \frac{\partial E_k}{\partial q_j}$。把保守力（重力、弹簧力）从 $Q_j$ 中分离写成 $-\frac{\partial E_p}{\partial q_j}$ 移到左边，且利用 $\frac{\partial E_p}{\partial \dot{q}_j} = 0$，即得 $\frac{d}{dt}\left(\frac{\partial (E_k-E_p)}{\partial \dot{q}_j}\right) - \frac{\partial (E_k-E_p)}{\partial q_j} = \tau_j$。

#### 能量计算公式（课件 Part 2 p.32）
- **动能（Kinetic Energy）**：
  - 单个质点：$k = \dfrac{1}{2} m v^2$
  - 单个三维刚体（平动动能 $+$ 绕质心转动动能）：$k = \dfrac{1}{2} m v^\top v + \dfrac{1}{2} \omega^\top I \omega$
  - 整台机器人：$E_k = \sum_{i=1}^{n} k_i$
- **势能（Potential Energy）**：
  - 通常是重力势能 $u_i = m_i g h_i$（或弹性势能 $\frac{1}{2}kx^2$）
  - 整台机器人：$E_p = \sum_{i=1}^{n} u_i$

#### 拉格朗日建模标准四步法（课件 Part 2 p.33）
1. **选坐标**：根据关节建立坐标系，选定广义坐标（关节变量 $q$）；
2. **算能量**：写出每个部件在世界坐标系下的动能 $k_i$ 和势能 $u_i$，相加得 $E_k, E_p$；
3. **造函数**：构造拉格朗日函数 $\mathcal{L} = E_k - E_p$；
4. **套方程**：代入 $\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} = \tau_i$ 展开求导。

> [!warning] 易错点警报：算动能千万别用错速度！
> 动能公式 $k_i = \frac{1}{2} m_i v_i^2$ 里的 $v_i$ 是**质心在静止世界系（笛卡尔空间）中的绝对线速度**，绝对不能直接把关节角速度 $\dot{\theta}_2$ 塞进去当 $v_2$！必须先用正运动学写出 $(x_i, y_i, z_i)$，对时间求导算出 $(\dot{x}_i, \dot{y}_i, \dot{z}_i)$，再求平方和 $v_i^2 = \dot{x}_i^2 + \dot{y}_i^2 + \dot{z}_i^2$。

---

### 8.3 【热身例题 1】一维弹簧-质量小车（课件 Part 2 p.34–35）

用拉格朗日法重算 7.2 节的小车：
1. **广义坐标**：小车水平位移 $q = x$，对应外广义力为水平拉力 $F$。
2. **算动能与势能**：

$$E_k = \frac{1}{2} m v^2 = \frac{1}{2} m \dot{x}^2, \qquad E_p = \frac{1}{2} k x^2$$

3. **构造拉格朗日函数**：

$$\mathcal{L} = E_k - E_p = \frac{1}{2} m \dot{x}^2 - \frac{1}{2} k x^2$$

4. **逐步求导并代入方程**：

$$\frac{\partial \mathcal{L}}{\partial \dot{x}} = m\dot{x} \;\implies\; \frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{x}}\right) = m\ddot{x}$$

$$\frac{\partial \mathcal{L}}{\partial x} = -kx$$

$$F = \frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{x}}\right) - \frac{\partial \mathcal{L}}{\partial x} = m\ddot{x} - (-kx) = \boxed{\;m\ddot{x} + kx\;}$$

和 7.2 节牛顿法的结果**分毫不差**！而且我们连“弹簧力方向向左所以带负号”都不用想，势能自动帮我们处理好了正负号！

---

### 8.4 【核心例题 2】平面二连杆机械臂——拉格朗日完整推导（课件 Part 2 p.36–41）

同样的平面 2R 机械臂（质点 $m_1, m_2$ 在各自连杆远端，故 ${}^{C1}I_1 = {}^{C2}I_2 = 0$，无自转能），现在看拉格朗日法有多丝滑！

#### Step 1：计算总动能 $E_k$

- **质点 1 的动能**：绕原点做半径为 $l_1$ 的圆周运动，线速度 $v_1 = l_1 \dot{\theta}_1$：

$$k_1 = \frac{1}{2} m_1 v_1^2 + \frac{1}{2} I_1 \omega_1^2 = \frac{1}{2} m_1 l_1^2 \dot{\theta}_1^2$$

- **质点 2 的位置与速度**（先用正运动学写世界坐标）：

$$x_2 = l_1 c_1 + l_2 c_{12}, \qquad y_2 = l_1 s_1 + l_2 s_{12}$$

  对时间 $t$ 求导（牢记链式法则 $\frac{d}{dt}c_{12} = -s_{12}(\dot{\theta}_1+\dot{\theta}_2)$）：

$$\dot{x}_2 = -l_1 s_1 \dot{\theta}_1 - l_2 s_{12}(\dot{\theta}_1 + \dot{\theta}_2)$$

$$\dot{y}_2 = l_1 c_1 \dot{\theta}_1 + l_2 c_{12}(\dot{\theta}_1 + \dot{\theta}_2)$$

- **一步不跳展开 $v_2^2 = \dot{x}_2^2 + \dot{y}_2^2$**：
  - $\dot{x}_2^2 = l_1^2 s_1^2 \dot{\theta}_1^2 + 2 l_1 l_2 s_1 s_{12} \dot{\theta}_1(\dot{\theta}_1+\dot{\theta}_2) + l_2^2 s_{12}^2 (\dot{\theta}_1+\dot{\theta}_2)^2$
  - $\dot{y}_2^2 = l_1^2 c_1^2 \dot{\theta}_1^2 + 2 l_1 l_2 c_1 c_{12} \dot{\theta}_1(\dot{\theta}_1+\dot{\theta}_2) + l_2^2 c_{12}^2 (\dot{\theta}_1+\dot{\theta}_2)^2$
  - 两式相加，利用 $s_1^2+c_1^2=1$、$s_{12}^2+c_{12}^2=1$，以及差角公式 **$s_1 s_{12} + c_1 c_{12} = \cos(\theta_1+\theta_2-\theta_1) = \cos\theta_2 = c_2$**：

$$v_2^2 = l_1^2 \dot{\theta}_1^2 + 2 l_1 l_2 c_2 \dot{\theta}_1(\dot{\theta}_1 + \dot{\theta}_2) + l_2^2 (\dot{\theta}_1 + \dot{\theta}_2)^2$$

  按 $\dot{\theta}_1^2$、$\dot{\theta}_1\dot{\theta}_2$、$\dot{\theta}_2^2$ 合并同类项：

$$v_2^2 = \big(l_1^2 + 2 l_1 l_2 c_2 + l_2^2\big)\dot{\theta}_1^2 + \big(2 l_1 l_2 c_2 + 2 l_2^2\big)\dot{\theta}_1\dot{\theta}_2 + l_2^2 \dot{\theta}_2^2$$

- **总动能**：

$$E_k = k_1 + k_2 = \frac{1}{2} m_1 l_1^2 \dot{\theta}_1^2 + \frac{1}{2} m_2 \Big[\big(l_1^2 + 2 l_1 l_2 c_2 + l_2^2\big)\dot{\theta}_1^2 + \big(2 l_1 l_2 c_2 + 2 l_2^2\big)\dot{\theta}_1\dot{\theta}_2 + l_2^2 \dot{\theta}_2^2\Big]$$

#### Step 2：计算总势能 $E_p$

取水平伸直位置 $\theta_1 = \theta_2 = 0$ 为零势能参考面（高度即 $y$ 坐标）：

$$u_1 = m_1 g l_1 s_1, \qquad u_2 = m_2 g (l_1 s_1 + l_2 s_{12})$$

$$E_p = u_1 + u_2 = (m_1 + m_2) g l_1 s_1 + m_2 g l_2 s_{12}$$

*关键观察*：$E_p$ 不含任何 $\dot{\theta}$ 或 $\ddot{\theta}$，所以它只出现在 $-\frac{\partial \mathcal{L}}{\partial \theta_i} = -\frac{\partial E_k}{\partial \theta_i} + \frac{\partial E_p}{\partial \theta_i}$ 中，专门负责产生重力力矩！

#### Step 3：构造 $\mathcal{L} = E_k - E_p$ 并逐个求导（课件 Part 2 p.39–40）

1. **势能对角度的偏导**：

$$\frac{\partial E_p}{\partial \theta_1} = (m_1 + m_2) g l_1 c_1 + m_2 g l_2 c_{12}, \qquad \frac{\partial E_p}{\partial \theta_2} = m_2 g l_2 c_{12}$$

2. **动能对角度的偏导**（注意 $E_k$ 里根本没出现 $\theta_1$，只通过 $c_2$ 出现了 $\theta_2$！）：

$$\frac{\partial E_k}{\partial \theta_1} = 0$$

$$\frac{\partial E_k}{\partial \theta_2} = \frac{1}{2} m_2 \big(-2 l_1 l_2 s_2 \dot{\theta}_1^2 - 2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2\big) = -m_2 l_1 l_2 s_2 \dot{\theta}_1^2 - m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2$$

3. **$\mathcal{L}$ 对 $\dot{\theta}_1$ 求偏导，再对时间 $t$ 求全导**：

$$\frac{\partial \mathcal{L}}{\partial \dot{\theta}_1} = \frac{\partial E_k}{\partial \dot{\theta}_1} = m_1 l_1^2 \dot{\theta}_1 + m_2 \Big[\big(l_1^2 + 2 l_1 l_2 c_2 + l_2^2\big)\dot{\theta}_1 + \big(l_1 l_2 c_2 + l_2^2\big)\dot{\theta}_2\Big]$$

   对 $t$ 求全导（牢记乘积求导法则，括号里的 $c_2$ 也要求导变成 $-s_2\dot{\theta}_2$！）：

$$\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{\theta}_1}\right) = m_1 l_1^2 \ddot{\theta}_1 + m_2 \Big[\underbrace{-2 l_1 l_2 s_2 \dot{\theta}_2 \dot{\theta}_1}_{\text{对 } c_2 \text{ 求导}} + \big(l_1^2 + 2 l_1 l_2 c_2 + l_2^2\big)\ddot{\theta}_1 \underbrace{- l_1 l_2 s_2 \dot{\theta}_2^2}_{\text{对 } c_2 \text{ 求导}} + \big(l_1 l_2 c_2 + l_2^2\big)\ddot{\theta}_2\Big]$$

4. **$\mathcal{L}$ 对 $\dot{\theta}_2$ 求偏导，再对时间 $t$ 求全导**：

$$\frac{\partial \mathcal{L}}{\partial \dot{\theta}_2} = \frac{\partial E_k}{\partial \dot{\theta}_2} = m_2 \Big[\big(l_1 l_2 c_2 + l_2^2\big)\dot{\theta}_1 + l_2^2 \dot{\theta}_2\Big]$$

   对 $t$ 求全导：

$$\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{\theta}_2}\right) = m_2 \Big[-l_1 l_2 s_2 \dot{\theta}_2 \dot{\theta}_1 + \big(l_1 l_2 c_2 + l_2^2\big)\ddot{\theta}_1 + l_2^2 \ddot{\theta}_2\Big]$$

#### Step 4：代入欧拉-拉格朗日方程组装最终结果（课件 Part 2 p.41）

- **关节 1**：$\tau_1 = \dfrac{d}{dt}\left(\dfrac{\partial \mathcal{L}}{\partial \dot{\theta}_1}\right) - \dfrac{\partial E_k}{\partial \theta_1} + \dfrac{\partial E_p}{\partial \theta_1}$

$$
\boxed{\begin{aligned}
\tau_1 = {} & m_2 l_2^2 (\ddot{\theta}_1 + \ddot{\theta}_2) + m_2 l_1 l_2 c_2 (2\ddot{\theta}_1 + \ddot{\theta}_2) + (m_1 + m_2) l_1^2 \ddot{\theta}_1 \\
& - m_2 l_1 l_2 s_2 \dot{\theta}_2^2 - 2 m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2 + m_2 l_2 g c_{12} + (m_1 + m_2) l_1 g c_1
\end{aligned}}
$$

- **关节 2**：$\tau_2 = \dfrac{d}{dt}\left(\dfrac{\partial \mathcal{L}}{\partial \dot{\theta}_2}\right) - \dfrac{\partial E_k}{\partial \theta_2} + \dfrac{\partial E_p}{\partial \theta_2}$

$$\tau_2 = m_2\big(l_1 l_2 c_2 + l_2^2\big)\ddot{\theta}_1 + m_2 l_2^2 \ddot{\theta}_2 \color{red}{- m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2} - \big(-m_2 l_1 l_2 s_2 \dot{\theta}_1^2 \color{red}{- m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2}\big) + m_2 g l_2 c_{12}$$

  注意两个红色的科里奥利交叉项 $-m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2 + m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2 = 0$ **精确抵消**！留下：

$$\boxed{\;\tau_2 = m_2 l_1 l_2 c_2 \ddot{\theta}_1 + m_2 l_1 l_2 s_2 \dot{\theta}_1^2 + m_2 l_2 g c_{12} + m_2 l_2^2(\ddot{\theta}_1 + \ddot{\theta}_2)\;}$$

> [!success] 终极核对成功！
> 牛顿-欧拉法（第 7.4 节）与拉格朗日法（第 8.4 节）得到的 $\tau_1$ 和 $\tau_2$ **每一项、每一个系数、每一个正负号 100% 完全相同**！

---

## 9. 标准机器人动力学方程与四大结构性质

把上面千辛万苦算出的长串方程，按“加速度 $\ddot{q}$”、“速度二次项 $\dot{q}$”、“纯位置项 $q$”打包成矩阵，就得到了整个机器人控制领域最著名的**标准操作臂动力学方程（Canonical Manipulator Dynamics Equation）**：

$$\boxed{\;M(q)\,\ddot{q} + C(q, \dot{q})\,\dot{q} + g(q) = \tau\;}$$

### 9.1 把二连杆方程“装进矩阵”，逐项看懂物理含义

令 $q = [\theta_1, \theta_2]^\top$，$\tau = [\tau_1, \tau_2]^\top$，刚才的二连杆方程可以严丝合缝地写成：

- **质量矩阵 / 惯性矩阵（Mass / Inertia Matrix）** $M(q)$：

$$
M(q) = \begin{bmatrix}
(m_1 + m_2) l_1^2 + m_2 l_2^2 + 2 m_2 l_1 l_2 c_2 & m_2 l_2^2 + m_2 l_1 l_2 c_2 \\[6pt]
m_2 l_2^2 + m_2 l_1 l_2 c_2 & m_2 l_2^2
\end{bmatrix}
$$

- **科里奥利与离心力矩阵（Coriolis and Centrifugal Matrix）** $C(q,\dot{q})$：

$$
C(q, \dot{q}) = \begin{bmatrix}
-m_2 l_1 l_2 s_2 \dot{\theta}_2 & -m_2 l_1 l_2 s_2 (\dot{\theta}_1 + \dot{\theta}_2) \\[6pt]
m_2 l_1 l_2 s_2 \dot{\theta}_1 & 0
\end{bmatrix}
$$

- **重力向量（Gravity Vector）** $g(q)$：

$$
g(q) = \begin{bmatrix}
(m_1 + m_2) g l_1 c_1 + m_2 g l_2 c_{12} \\[6pt]
m_2 g l_2 c_{12}
\end{bmatrix}
$$

#### 每一项的真实物理画面（绝不死记硬背！）

1. **$M_{11} = (m_1+m_2)l_1^2 + m_2 l_2^2 + 2m_2 l_1 l_2 c_2$（关节 1 的等效转动惯量）**：
   - 看余弦定理！质点 $m_2$ 到关节 1 的直线距离平方恰好是 $r_2^2 = l_1^2 + l_2^2 + 2l_1 l_2 \cos\theta_2$！
   - 当手臂伸直（$\theta_2=0, c_2=1$），$r_2 = l_1 + l_2$ 最大，$M_{11}$ 最大，甩起来最费力；当手臂完全折叠缩回（$\theta_2=\pi, c_2=-1$），$M_{11}$ 最小，最轻快！
2. **$M_{12} = M_{21} = m_2 l_2^2 + m_2 l_1 l_2 c_2$（惯性耦合项，Inertial Coupling）**：
   - 说明两个关节**互相牵连**：即使关节 1 保持不动（$\ddot{\theta}_1 = 0$），只要你猛地甩动小臂（$\ddot{\theta}_2 \neq 0$），大臂关节 1 也会感受到一股反冲力矩 $M_{12}\ddot{\theta}_2$！
3. **离心项（Centrifugal Terms）$-m_2 l_1 l_2 s_2 \dot{\theta}_2^2$ 和 $+m_2 l_1 l_2 s_2 \dot{\theta}_1^2$**：
   - 含单个关节速度的平方（$\dot{\theta}_i^2$）。比如大臂高速旋转（$\dot{\theta}_1 \neq 0$）且小臂弯着（$s_2 \neq 0$）时，离心效应会拼命想把小臂甩直，电机 2 必须出力 $m_2 l_1 l_2 s_2 \dot{\theta}_1^2$ 才能拉住它！
4. **科里奥利项（Coriolis Term）$-2 m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2$**：
   - 含**不同关节速度的乘积**（$\dot{\theta}_1 \dot{\theta}_2$）。大臂在转的同时小臂在往里缩或往外伸，就像花样滑冰收臂一样，需要额外（或更小）的力矩来维持角速度！
5. **重力项（Gravity Terms）$g_1(q), g_2(q)$**：
   - 就是初中“重量 $\times$ 水平力臂”！质点 1 水平力臂 $l_1 c_1$，质点 2 水平力臂 $l_1 c_1 + l_2 c_{12}$。手臂水平伸直（$\theta_1=\theta_2=0, c=1$）时重力矩最大；竖直指天（$\theta_1=\pi/2, \theta_2=0, c=0$）时重力矩为零！

---

### 9.2 标准动力学方程的四大结构性质（控制理论的四大支柱）

这四条性质不仅是考试必考重点，更是下一讲 [Lecture 8 机器人控制](/posts/air5023/08-robot-control/) 证明控制器稳定性的核心武器：

#### 性质 1：质量矩阵 $M(q)$ 是对称正定矩阵（Symmetric & Positive Definite）

$$M(q) = M(q)^\top \succ 0, \qquad \forall q \in \mathbb{R}^n$$

- **二连杆验算**：$M_{12} = M_{21}$ 显然对称；且 $M_{22} = m_2 l_2^2 > 0$，行列式

$$\det M = M_{11} M_{22} - M_{12}^2 = m_2 l_1^2 l_2^2 \big(m_1 + m_2 \sin^2\theta_2\big) > 0 \quad (\text{对所有 } \theta_2 \text{ 恒成立})$$

- **物理与工程意义**：
  1. 任何非零运动的总动能 $E_k = \frac{1}{2}\dot{q}^\top M(q)\dot{q}$ 必严格大于零；
  2. $M(q)$ **永远可逆**（不会像雅可比矩阵 $J$ 那样出现奇异点不可逆！），因此正向动力学 $\ddot{q} = M(q)^{-1}(\tau - C\dot{q} - g)$ 永远有唯一解。

#### 性质 2：$\dot{M}(q) - 2C(q,\dot{q})$ 是斜对称矩阵（Skew-Symmetry）与能量守恒

只要合理构造 $C(q,\dot{q})$（如利用克里斯托费尔符号 Christoffel Symbols，上述二连杆的 $C$ 矩阵即满足此构造），矩阵 $N(q,\dot{q}) = \dot{M}(q) - 2C(q,\dot{q})$ 必满足**斜对称性**：

$$N^\top = -N \quad \Longleftrightarrow \quad x^\top \big(\dot{M}(q) - 2C(q,\dot{q})\big) x = 0, \qquad \forall x \in \mathbb{R}^n$$

- **二连杆验算**：对 $M(q)$ 求时间导数（仅 $c_2$ 随时间变化，$\dot{c}_2 = -s_2\dot{\theta}_2$）：

$$\dot{M} = \begin{bmatrix} -2 m_2 l_1 l_2 s_2 \dot{\theta}_2 & -m_2 l_1 l_2 s_2 \dot{\theta}_2 \\ -m_2 l_1 l_2 s_2 \dot{\theta}_2 & 0 \end{bmatrix}$$

$$\dot{M} - 2C = \begin{bmatrix} 0 & m_2 l_1 l_2 s_2 (2\dot{\theta}_1 + \dot{\theta}_2) \\ -m_2 l_1 l_2 s_2 (2\dot{\theta}_1 + \dot{\theta}_2) & 0 \end{bmatrix} \quad (\text{完美斜对称！}\checkmark)$$

- **惊人推论——无源性与能量守恒（Passivity / Energy Conservation）**：
  对机械臂总机械能 $E = E_k + E_p = \frac{1}{2}\dot{q}^\top M\dot{q} + E_p(q)$ 求时间导数：

$$\frac{dE}{dt} = \dot{q}^\top M \ddot{q} + \frac{1}{2}\dot{q}^\top \dot{M} \dot{q} + \dot{q}^\top g(q) = \dot{q}^\top \big(M\ddot{q} + C\dot{q} + g\big) + \underbrace{\frac{1}{2}\dot{q}^\top (\dot{M} - 2C)\dot{q}}_{= \, 0} = \dot{q}^\top \tau$$

  **结论**：电机输入的瞬时功率 $\dot{q}^\top \tau$ 精确等于系统总机械能的增长率！科里奥利力与离心力永远不做净功。在下一讲构造李雅普诺夫函数（Lyapunov Function）证明 PD+重力补偿控制全局稳定时，就是靠这一步把讨厌的 $\dot{M}$ 和 $C$ 一次性消掉的！

#### 性质 3：对动力学惯性参数的线性性（Linearity in Dynamic Parameters）

虽然动力学方程对关节角 $q$ 和速度 $\dot{q}$ 高度非线性（充斥着 $\sin, \cos, \dot{\theta}^2$），但如果我们把质量、转动惯量等物理参数打包成一个常数向量 $\pi$（例如对二连杆取 $\pi = [m_1 l_1^2,\; m_2 l_1^2,\; m_2 l_2^2,\; m_2 l_1 l_2,\; m_1 l_1,\; m_2 l_1,\; m_2 l_2]^\top$），整个动力学方程对 $\pi$ 居然是**严格线性的**：

$$M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = Y(q, \dot{q}, \ddot{q})\,\pi = \tau$$

其中 $Y(q,\dot{q},\ddot{q})$ 称为**回归矩阵（Regressor Matrix）**。
- **工程意义**：当机器人抓起一个不知道多重的新物体时，可以利用最小二乘法在线辨识未知参数 $\pi$（**系统辨识 System Identification**），或者设计**自适应控制（Adaptive Control）**！

#### 性质 4：三项的物理起源与速度尺度分离（Physical Origin & Velocity Scaling）

| 项 | 依赖变量 | 物理名称 | 速度尺度特征 | 何时可忽略？ |
| :--- | :--- | :--- | :--- | :--- |
| $M(q)\ddot{q}$ | 位形 $q$、加速度 $\ddot{q}$ | 惯性项 | 与 $\ddot{q}$ 呈一次线性 | 匀速或静止（$\ddot{q}=0$） |
| $C(q,\dot{q})\dot{q}$ | 位形 $q$、速度平方 $\dot{q}^2$ | 离心 + 科氏项 | 与速度**平方**成正比 | **低速 / 准静态**运行（$\dot{q}$ 很小，$\dot{q}^2$ 极小） |
| $g(q)$ | 仅位形 $q$ | 重力项 | 与速度无关（$0$ 次方） | 太空失重或纯水平面机械臂 |

---

### 9.3 衔接下一讲：动力学如何赋能 [Lecture 8 机器人控制](/posts/air5023/08-robot-control/)？

我们费这么大劲建出 $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$，在下一讲 [Lecture 8 机器人控制](/posts/air5023/08-robot-control/) 中会立刻派上用场：
1. **低速定点控制（PD + 重力补偿）**：速度慢时 $C\dot{q} \approx 0$，只需把重力 $g(q)$ 提前抵消（$\tau = K_p e + K_d \dot{e} + g(q)$），利用**性质 2（斜对称性）**即可证明机械臂稳稳停在目标点，没有稳态下垂误差。
2. **高速轨迹跟踪（计算力矩控制，Computed-Torque Control）**：高速运动时 $M(q)$ 耦合和 $C(q,\dot{q})\dot{q}$ 极其剧烈，单纯 PID 根本跟不住！我们可以把逆向动力学模型直接塞进控制器里：

$$\tau = M(q)\big(\ddot{q}_d + K_d \dot{e} + K_p e\big) + C(q,\dot{q})\dot{q} + g(q)$$

   利用**性质 1（$M$ 永远可逆）**，把非线性耦合的多连杆机械臂瞬间“抵消线性化”成 $n$ 个互不干扰的简单二阶弹簧阻尼系统！

---

## 10. 全章总结：方法对比、公式速查与避坑指南

### 10.1 牛顿-欧拉法 vs 拉格朗日法终极对比

| 对比维度 | **牛顿-欧拉法（Newton–Euler）** | **拉格朗日法（Lagrangian）** |
| :--- | :--- | :--- |
| **物理出发点** | 矢量力学：隔离每根连杆做受力/力矩平衡 | 分析力学：整机标量能量 $E_k - E_p$ |
| **数学运算特征** | 旋转矩阵变换、大量三维向量叉乘 | 写位置坐标、求标量偏导与全导 |
| **计算复杂度** | 双向递推 **$O(n)$**（极快！） | 直接展开通常 $O(n^3)\sim O(n^4)$（符号冗长） |
| **能否得到关节内力？** | **能**（直接算出轴承承受的力 $f_i$ 与弯矩 $n_i$，利于机械结构强度设计） | **不能**（约束内力已被自动消去） |
| **手算友好度** | 2 自由度尚可，易在坐标转换与叉乘符号上出错 | **2–3 自由度极度友好**，步骤机械不易错 |
| **最佳适用场景** | **实时控制、物理仿真引擎（6 轴/人形机器人软件）** | **考试手算、理论推导、分析 $M, C, g$ 结构性质与控制证明** |

> [!tip] 实战口诀
> **考试手算 2 杆/3 杆选拉格朗日**（不容易漏项）；**写代码跑 6 轴/人形机器人选牛顿-欧拉递推**（$O(n)$ 毫秒级实时结算）。

---

### 10.2 核心公式速查表（12 条必背）

1. **力域雅可比（虚功原理）**：$\tau = J^\top \mathcal{F}$
2. **输运定理（动系速度）**：${}^{A}V_Q = {}^{A}V_{BORG} + {}^{A}R_B\,{}^{B}V_Q + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q$
3. **旋转矩阵导数与反对称矩阵**：$S = [\Omega]_\times = \dot{R}R^\top = -S^\top$，$\dot{R} = [\Omega]_\times R$
4. **一般线加速度**：${}^{A}\dot{V}_Q = {}^{A}\dot{V}_{BORG} + {}^{A}R_B\,{}^{B}\dot{V}_Q + 2{}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}V_Q + {}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q + {}^{A}\Omega_B \times ({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q)$
5. **刚体固连点线加速度（纯旋转关节）**：${}^{A}\dot{V}_Q = {}^{A}\dot{V}_{BORG} + {}^{A}\dot{\Omega}_B \times {}^{A}R_B\,{}^{B}Q + {}^{A}\Omega_B \times ({}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}Q)$
6. **角加速度合成**：${}^{A}\dot{\Omega}_C = {}^{A}\dot{\Omega}_B + {}^{A}R_B\,{}^{B}\dot{\Omega}_C + {}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}\Omega_C$
7. **惯性张量定义**：$I = \int \big[(r^\top r)I_3 - r r^\top\big] dm$，对角线 $I_{xx}=\iiint(y^2+z^2)\rho\,dv$，非对角线 $-I_{xy}=-\iiint xy\rho\,dv$
8. **均匀长方体质心惯性张量**：$I_{xx}=\frac{m}{12}(h^2+l^2)$，$I_{yy}=\frac{m}{12}(w^2+h^2)$，$I_{zz}=\frac{m}{12}(l^2+w^2)$（非对角为 $0$）
9. **平行轴定理**：${}^{A}I = {}^{C}I + m\big[(d^\top d)I_3 - d d^\top\big]$
10. **单刚体牛顿-欧拉方程**：$F = m\dot{v}_C$，$\tau = {}^{C}I\dot{\omega} + \omega \times ({}^{C}I\omega)$
11. **欧拉-拉格朗日方程**：$\mathcal{L} = E_k - E_p$，$\dfrac{d}{dt}\left(\dfrac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \dfrac{\partial \mathcal{L}}{\partial q_i} = \tau_i$
12. **机器人标准动力学方程**：$M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$（满足 $M = M^\top \succ 0$，$\dot{M} - 2C$ 斜对称）

---

### 10.3 考试高频易错点与课件勘误汇总

> [!warning] 五大高频失分陷阱
> 1. **角加速度忘记叉乘项**：3D 机械臂相邻两轴不平行时，${}^{A}\dot{\Omega}_C$ 千万别漏掉 ${}^{A}\Omega_B \times {}^{A}R_B\,{}^{B}\Omega_C$。
> 2. **惯性张量漏写负号 / 乱用平行轴定理**：非对角线是 $-I_{xy}$；平行轴定理只能以**质心系 $\{C\}$** 为基准平移。
> 3. **拉格朗日全导数 $\frac{d}{dt}$ 漏掉对 $\theta$ 的链式求导**：算 $\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{\theta}_1}\right)$ 时，千万别只把 $\dot{\theta}$ 改成 $\ddot{\theta}$——里面藏着的 $c_2 = \cos\theta_2$ 也要对 $t$ 求导产生 $-s_2\dot{\theta}_2$！科里奥利项全靠这一步生出来！
> 4. **移动关节误用简化加速度公式**：只要有 Prismatic 关节，${}^{B}V_Q \neq 0$，必须保留科里奥利项 $2\Omega \times V$。
> 5. **原课件两处已知印刷笔误（复习核对时注意）**：
>    - Part 1 p.21：反对称矩阵 $S$ 的 $(1,2)$ 和 $(2,1)$ 误印为 $-\Omega_x, \Omega_x$，应为 $-\Omega_z, \Omega_z$；
>    - Part 2 p.13：长方体顶点惯性张量 ${}^{A}I$ 的 $(1,2)$ 项误印为 $-\frac{m}{4}l$，应为 $-\frac{m}{4}wl$。

---

## 11. 零基础自测思考题

尝试先不看折叠答案，用大白话和简单公式检验一下自己是否真正打通了这一讲！

1. **【雅可比对偶直觉】** 某 2 自由度平面机械臂末端完全伸直（处于奇异位形，手臂沿 $X$ 轴平伸）。此时你在末端沿 $X$ 轴方向使劲往回推它（就像推一根笔直顶住墙的木棍），直观上两个电机需要输出多大的力矩来顶住你？用 $\tau = J^\top \mathcal{F}$ 解释背后的数学原因。

> [!faq]- 点击查看解析
> **答案：所需关节力矩 $\tau = 0$！**
> - **物理直觉**：推力完全沿着笔直的连杆传到了底座的刚性机械轴承上，由骨架硬件直接硬扛，电机完全不用费一点力气（力臂为零）。
> - **数学验证**：完全伸直时，$\theta_1 = \theta_2 = 0$，雅可比矩阵第一行（$x$ 方向速度行）全为 $0$（因为此刻怎么转关节，末端瞬时都只能往 $y$ 方向动，无法往 $x$ 方向动）。因此 $J^\top$ 的第一列全为 $0$，乘以 $\mathcal{F} = [f_x, 0]^\top$ 后，直接得到 $\tau = J^\top \mathcal{F} = [0, 0]^\top$！这也揭示了奇异点的另一面：失去某个方向的运动能力，恰恰意味着机械结构在该方向上拥有“无穷大的被动承载能力”。

2. **【科里奥利加速度判断】** 站在旋转机械臂的角度看：一台 6 轴全旋转关节（6R）工业机械臂，每根连杆的质心在自身连杆坐标系中都是固定不动的，因此在牛顿-欧拉前向递推公式里并没有出现 $2\Omega \times V$ 这一项；那为什么最终推出来的标准动力学方程 $M\ddot{q} + C\dot{q} + g = \tau$ 里依然出现了科里奥利项 $-2m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2$？两者矛盾吗？

> [!faq]- 点击查看解析
> **答案：完全不矛盾！区别在于“观察坐标系的选取”。**
> - 在牛顿-欧拉单杆递推中，我们把连杆 2 的质心写在**连杆 2 自己的坐标系 $\{2\}$** 里，质心相对 $\{2\}$ 静止，所以 $\{2\}$ 系内部没有 $2\Omega \times V$。
> - 但是站在**连杆 1 的坐标系 $\{1\}$** 眼里看，由于关节 2 在旋转（$\dot{\theta}_2 \neq 0$），质点 $m_2$ 正在 $\{1\}$ 系里做相对运动！因此站在 $\{1\}$ 系（以及关节 1 的驱动视角）看，关节 1 旋转（$\dot{\theta}_1$）与连杆 2 相对运动（$\dot{\theta}_2$）耦合，照样会产生 $-2 m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2$ 的科里奥利力矩（在牛顿-欧拉推导中，它隐藏在展开 $-m_2 l_1 l_2 s_2 (\dot{\theta}_1 + \dot{\theta}_2)^2$ 的交叉项里！）。

3. **【平行轴定理速算】** 已知一根质量为 $m$、长度为 $L$ 的均匀细杆，绕其**中心**垂直轴的转动惯量为 $I_C = \dfrac{1}{12}mL^2$。不通过积分，直接计算它绕**一端端点**垂直轴的转动惯量 $I_{\text{end}}$。

> [!faq]- 点击查看解析
> **答案：$I_{\text{end}} = \dfrac{1}{3} m L^2$。**
> - 从中心（质心）平移到端点，平行轴距离 $d = L/2$。
> - 套用平行轴定理：
>
> $$I_{\text{end}} = I_C + m d^2 = \frac{1}{12} m L^2 + m \left(\frac{L}{2}\right)^2 = \frac{1}{12} m L^2 + \frac{3}{12} m L^2 = \frac{1}{3} m L^2$$
>
> - 你也可以用长方体公式验证：把 $w \to 0, h \to 0$ 代入顶点系的 $I_{zz} = \frac{m}{3}(l^2 + w^2)$，立得 $\frac{1}{3}m l^2$！

4. **【拉格朗日法实操】** 想象一个在竖直平面内摆动的**单摆（Simple Pendulum）**：轻杆长 $l$，末端质量 $m$，摆角 $\theta$ 从竖直向下位置开始逆时针计量，关节处有电机力矩 $\tau$。请用拉格朗日四步法快速写出它的动力学方程。

> [!faq]- 点击查看解析
> **答案：$m l^2 \ddot{\theta} + m g l \sin\theta = \tau$。**
> 1. 广义坐标 $q = \theta$。
> 2. 质点速度 $v = l\dot{\theta}$，故动能 $E_k = \frac{1}{2} m l^2 \dot{\theta}^2$；取悬挂点为零势能面，质点高度 $h = -l\cos\theta$，故势能 $E_p = -mgl\cos\theta$。
> 3. 拉格朗日函数：$\mathcal{L} = E_k - E_p = \frac{1}{2} m l^2 \dot{\theta}^2 + m g l \cos\theta$。
> 4. 求导代入：
>    - $\dfrac{\partial \mathcal{L}}{\partial \dot{\theta}} = m l^2 \dot{\theta} \implies \dfrac{d}{dt}\left(\dfrac{\partial \mathcal{L}}{\partial \dot{\theta}}\right) = m l^2 \ddot{\theta}$
>    - $\dfrac{\partial \mathcal{L}}{\partial \theta} = -m g l \sin\theta$
>    - 相减得 $\tau = m l^2 \ddot{\theta} - (-m g l \sin\theta) = m l^2 \ddot{\theta} + m g l \sin\theta$。当 $\tau=0$ 时，正是高中熟悉的单摆微分方程 $\ddot{\theta} + \frac{g}{l}\sin\theta = 0$！

5. **【结构性质辨析】** 为什么机械臂动力学方程 $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$ 中的 $M(q)$ 永远不可能出现奇异（行列式为零），而上一讲的雅可比矩阵 $J(q)$ 却经常出现奇异？

> [!faq]- 点击查看解析
> **答案：因为物理世界里任何有质量的物体动起来，动能绝不可能为零！**
> - 雅可比矩阵 $J(q)$ 只是几何坐标映射，当手臂伸直或两轴重合时，末端会丢掉一个运动自由度，导致 $J$ 降秩奇异。
> - 而质量矩阵 $M(q)$ 来自系统总动能 $E_k = \frac{1}{2}\dot{q}^\top M(q)\dot{q}$。只要任意一个关节有速度（$\dot{q} \neq 0$），且连杆有真实质量/转动惯量，系统必然拥有严格大于零的动能（$E_k > 0$）。在数学上，这就强制保证了 $M(q)$ **严格正定（所有特征值 $>0$）**，行列式永远严格大于零，永远可逆！

---

## 12. 中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
| :--- | :--- | :--- |
| **Dynamics** | 动力学 | 研究“给多大力/力矩，物体就产生多大加速度”的力学分支 |
| **Forward Dynamics** | 正向动力学 | 已知电机力矩求机械臂怎么加速运动，用于物理仿真 |
| **Inverse Dynamics** | 逆向动力学 | 已知想走的轨迹求电机该出多大力矩，用于机器人控制 |
| **Principle of Virtual Work** | 虚功原理 | 末端做的假想微功等于关节做的假想微功，用来秒推 $\tau = J^\top \mathcal{F}$ |
| **Wrench / Force–Moment Vector** | 广义力 / 力-力矩向量 | 把三维力和三维力矩拼成的 $6\times 1$ 向量 $\mathcal{F}$ |
| **Transport Theorem** | 输运定理 | 站在静止地面给旋转坐标系里的向量求速度导数的总公式 |
| **Angular Velocity Vector** | 角速度向量 | 方向指旋转轴、长度表转速快慢的三维向量 $\Omega$ |
| **Skew-Symmetric Matrix** | 反对称 / 斜对称矩阵 | 满足 $S^\top = -S$ 的矩阵，用来把叉乘 $\Omega \times P$ 变成矩阵乘法 $SP$ |
| **Coriolis Acceleration** | 科里奥利加速度 | 在旋转平台上自己移动时产生的侧向耦合加速度 $2\Omega \times v$ |
| **Centripetal Acceleration** | 向心加速度 | 物体做圆周运动时永远指向圆心的加速度 $\Omega \times (\Omega \times r)$ |
| **Tangential Acceleration** | 切向加速度 | 旋转快慢变化（$\dot{\Omega}\neq 0$）引起的圆周切线方向加速度 $\dot{\Omega}\times r$ |
| **Moment of Inertia** | 转动惯量 | 衡量物体绕“某根固定轴”有多难转起来的标量 $J = \int r^2 dm$ |
| **Product of Inertia** | 惯性积 | 衡量物体质量相对坐标轴有多“歪斜不对称”的非对角项 $I_{xy}$ |
| **Inertia Tensor** | 惯性张量 | 把转动惯量和惯性积打包的 $3\times 3$ 对称矩阵，描述 3D 质量分布 |
| **Principal Axes / Principal Moments** | 主轴 / 主转动惯量 | 惯性张量的特征向量和特征值，绕主轴转最稳不抖 |
| **Parallel Axis Theorem** | 平行轴定理 | 把质心惯性张量快速平移到任意平行坐标系的免积分换算公式 |
| **Newton–Euler Formulation** | 牛顿-欧拉法 | 靠每根连杆的力与力矩平衡建立方程的矢量法，可做 $O(n)$ 双向递推 |
| **Gyroscopic Term** | 陀螺项 | 欧拉方程中的 $\omega \times I\omega$，非主轴旋转时导致晃动与进动的根源 |
| **Lagrangian Formulation** | 拉格朗日法 | 靠“动能减势能”标量函数求导建立方程，自动消去关节内力 |
| **Generalized Coordinates** | 广义坐标 | 无冗余描述整台机器人姿态的独立变量集合（如各关节角 $q$） |
| **Mass / Inertia Matrix** | 质量矩阵 / 惯性矩阵 | 标准动力学方程中的 $M(q)$，对称正定且含关节间的惯性耦合 |
| **Coriolis and Centrifugal Terms** | 科里奥利与离心力项 | 方程中与速度平方相关的非线性项 $C(q,\dot{q})\dot{q}$，高速时不可忽略 |
| **Gravity Vector** | 重力项 | 方程中纯由姿态决定的静态重力矩 $g(q)$ |
| **Passivity / Skew-Symmetry** | 无源性 / 斜对称性 | $\dot{M}-2C$ 斜对称保证了输入功率等于机械能变化率，是控制稳定的基石 |
