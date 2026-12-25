---
title: "Lecture 10: State Observer & Probability for Stochastic Estimation"
published: 2026-09-11
description: "全维状态观测器极点配置、工程不可观诊断、随机噪声模型、贝叶斯公式与多元高斯分布（通往卡尔曼滤波）。"
tags: ["AIR5023","AIR6023","Robotics","State-Observer","Control-Theory","Probability","Bayesian-Inference","Gaussian-Distribution","Kalman-Filter"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 10
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 9 能观性与观测器](/posts/air5023/09-observers/)

# Lecture 10：状态观测器与随机估计的概率基础

> [!abstract] 本讲定位与结构说明
> - **课程**：CUHK(SZ) AIR5023 / AIR6023 *Math Fundamentals for Robotics*（主讲：Prof. Xiaoqiang JI）
> - **覆盖课件**：
>   - **Part 1**：*Lecture 10: State Observer*（确定性线性系统的全维状态观测器推导、极点配置手算与工程失效诊断）
>   - **Part 2**：*Probability for Stochastic Estimation*（课件封面标为 "Lecture 11"，但在课程进度中作为第 10 讲下半部分讲授，系统搭建从确定性观测器迈向**卡尔曼滤波器（Kalman Filter）**所需的概率论地基）
> - **核心符号提醒**：本讲 Part 1 采用 $\dot{\hat{x}} = A\hat{x} + Bu + K(y - C\hat{x})$，误差动力学为 $\dot{e} = (A - KC)e$，这与第 9 讲教材记号 $L$ 恰好**差一个负号**（$K_{\text{Lec10}} = -L_{\text{Lec9}}$），详见 [§3.4 第 9 讲与第 10 讲正负号彻底理清](#34-第-9-讲-l-与第-10-讲-k-正负号彻底理清)。

---

## 本讲全景路线图：从确定性观测器到卡尔曼滤波

在深入公式之前，先用一张图看清本讲上下两半部分是如何无缝咬合的：**上半场解决“没有噪声时怎么把藏起来的状态算出来”，下半场解决“一旦有噪声，我们为什么必须把‘单点估计’升级为‘概率分布估计’”**。

```mermaid
flowchart TD
    A["机器人核心需求：控制/规划/导航都需要完整状态 x"] --> B{"所有状态都能直接测量吗？"}
    B -- "能直接测且无噪" --> C["直接状态反馈 u = Kx"]
    B -- "部分状态不可测" --> D["Part 1: 确定性系统 (Deterministic System)"]
    D --> E["全维状态观测器 (Full-Order Observer): x_hat_dot = A*x_hat + B*u + K*(y - C*x_hat)"]
    E --> F["误差方程 e_dot = (A - KC)e，靠极点配置让 A - KC 赫尔维茨"]
    F --> G["工程瓶颈：极点越靠左收敛越快，但传感器噪声被剧烈放大！"]
    G --> H["Part 2: 引入过程噪声 w 与量测噪声 v -> 随机系统 (Stochastic System)"]
    H --> I["状态不再是一个确定点，而是一个概率分布 p(x)"]
    I --> J["贝叶斯推断 (Bayesian Inference): 先验 x 似然 -> 后验"]
    J --> K["多元高斯分布 (Multivariate Gaussian): 线性变换封闭 + 条件分布封闭"]
    K --> L["下一讲终极武器：卡尔曼滤波器 (Kalman Filter) —— 最优动态增益 K_k"]
```

---

## 目录

- [一、为什么机器人离不开状态估计？](#一为什么机器人离不开状态估计)
- [二、确定性系统 vs 随机系统：点估计与分布估计](#二确定性系统-vs-随机系统点估计与分布估计)
- [三、全维状态观测器：定义、完整推导与极点配置](#三全维状态观测器定义完整推导与极点配置)
- [四、手算实战 1：两状态系统全维观测器设计](#四手算实战-1两状态系统全维观测器设计)
- [五、工程警示 2：汽轮机高压缸壁温不可观案例](#五工程警示-2汽轮机高压缸壁温不可观案例)
- [六、引入噪声：从确定性模型迈向随机状态空间模型](#六引入噪声从确定性模型迈向随机状态空间模型)
- [七、零基础概率论基石：PDF、条件概率与边缘化](#七零基础概率论基石pdf条件概率与边缘化)
- [八、贝叶斯公式与贝叶斯推断：递归估计的发动机](#八贝叶斯公式与贝叶斯推断递归估计的发动机)
- [九、概率矩：均值、协方差矩阵与误差椭球](#九概率矩均值协方差矩阵与误差椭球)
- [十、高斯分布与三大神级性质（直通卡尔曼滤波）](#十高斯分布与三大神级性质直通卡尔曼滤波)
- [十一、核心公式速查、符号对照与常见易错点](#十一核心公式速查符号对照与常见易错点)
- [十二、零基础自测思考题](#十二零基础自测思考题)
- [十三、中英双语核心术语表（Glossary）](#十三中英双语核心术语表glossary)

---

## 一、为什么机器人离不开状态估计？

### 1.1 生活化与机器人场景直觉

想象你在蒙着眼睛走过一间屋子：你想伸手去拿桌上的水杯，大脑必须先回答一个最基本的问题——**“我现在在哪？手伸到哪了？杯子在哪？”** 这组描述系统当前完整物理状况的数字，就是**状态（State）** $x$；而根据有限线索把它们推算出来的过程，就叫**状态估计（State Estimation）**。

在机器人学的几乎每一个核心模块中，状态都是不可或缺的输入：

| 机器人任务 | 英文术语 | 为什么必须依赖状态 $x$？ |
| --- | --- | --- |
| **位姿估计** | Pose | 回答“我在哪、朝哪看”（位置 + 姿态）——状态本身就是答案 |
| **灵巧操作** | Manipulation | 抓取规划必须同时知道机械臂各关节构型以及目标物体的 6D 位姿 |
| **运动控制** | Control | 如第 8 讲的**状态反馈（State Feedback）** $u = Kx$，没拿到 $x$ 就根本算不出控制力矩 $u$ |
| **路径规划** | Planning | 规划本质上是在高维状态空间里找一条无碰撞轨迹 |
| **自主导航** | Navigation | 定位（Localization）本质上就是持续的机器人位姿状态估计 |

> [!example] 课件真实案例：MID-Fusion 动态物体级 SLAM（Part 1 Slide 4）
> 课件展示了一个经典的机器人视觉状态估计流水线——**MID-Fusion**（*Octree-based Object-Level Multi-Instance Dynamic SLAM*, Binbin Xu et al., ICRA 2019）。面对桌面上被手不断移动的书本与水杯，机器人仅靠一台 RGB-D 相机，就要并行完成：
> 1. **语义分割（Segmentation）**：用 Mask R-CNN 做实例分割、边缘细化、计算交并比（IoU）并识别新出现的运动物体；
> 2. **位姿追踪（Tracking）**：估计相机自身位姿并持续追踪每个移动物体的 6D 位姿；
> 3. **多信息融合（Fusion & Raycasting）**：融合深度、前景、颜色与语义信息重建动态三维地图。
>
> 这直观说明：**真实机器人面对的状态绝不仅仅是简单的位置数字，往往需要把不完整的传感器信号“拼凑”成可用的物理状态。**

### 1.2 获取状态的两种途径

既然状态这么重要，工程上怎么拿到它？通常有两条路：

1. **传感器直接测量（Direct Measurement from Sensors）**：
   - 优点：直接、响应快；
   - 痛点：传感器天生带**噪声（Noise）**，且往往**不完整**（单个传感器测不全所有状态），因此现实中常常需要**多传感器融合（Multi-Sensor Fusion）**。
   - *例子*：无人机里 **IMU（惯性测量单元）** 频率极高（几百 Hz），但积分算位置会越飘越远（漂移）；**GPS** 不漂移，但频率很低（约 1 Hz）且室内失灵、精度只有米级。把两者融合才能得到又快又稳的位姿。
2. **状态观测器重构（State Observer）**：
   - 当某些关键状态**物理上无法直接测量**（比如机械臂的关节速度若直接对编码器角度做数值差分会剧烈放大噪声；再比如电机内部温度、外部接触力、或者后文汽轮机高压缸内壁温度根本没法打孔装传感器），只要系统满足**能观性（Observability）**，我们就可以用**状态观测器（State Observer）**，结合已知的物理模型、输入 $u$ 和可测输出 $y$，把隐藏状态“算”出来！

---

## 二、确定性系统 vs 随机系统：点估计与分布估计

### 2.1 生活化直觉

- **确定性系统（Deterministic System）**：就像高中物理里“不计空气阻力、不计摩擦”的理想单摆。只要你知道初始角度和初始速度，未来每一秒摆锤在哪都是**唯一确定**的，重做一万次实验结果分毫不差。
- **随机系统（Stochastic System）**：就像真实的室外无人机。一阵突如其来的侧风（环境扰动）、电机推力的微小抖动、以及 GPS 信号的跳变，都会让“同样的起点、同样的指令”在两次飞行中走出略微不同的轨迹。

### 2.2 核心对比表

| 对比维度 | 确定性系统（Deterministic System） | 随机系统（Stochastic System） |
| --- | --- | --- |
| **数学定义** | 系统未来状态演化中不含任何随机性；相同初始状态必产生相同结果 | 状态演化或量测过程中包含随机噪声、不确定性与未建模扰动 |
| **状态空间方程** | $\dot{x} = Ax + Bu,\quad y = Cx$ | $\dot{x} = Ax + Bu + w,\quad y = Cx + v$ |
| **时刻 $t$ 的状态描述** | 状态空间中的一个**确定点** $x(t)$ | 状态空间上的一个**概率分布** $p(x)$ |
| **核心计算目标** | 精确重构状态点 $\hat{x}(t)$ | 估计分布的**均值（Mean）** $\mathbb{E}[x]$ 与**协方差矩阵（Covariance Matrix）** $\operatorname{Cov}[x]$ |
| **经典估计器** | **龙伯格观测器（Luenberger Observer）** / 全维状态观测器 | **卡尔曼滤波器（Kalman Filter）** / 粒子滤波 |
| **本讲对应部分** | **Part 1**（点估计） | **Part 2**（分布估计的概率语言，衔接后续卡尔曼滤波） |

---

## 三、全维状态观测器：定义、完整推导与极点配置

### 3.1 闭环结构直觉：从“直接反馈”到“观测器反馈”

回顾第 8 讲的**状态反馈（State Feedback）**控制律 $u = Kx$（这里为了避免与后文观测器增益混淆，控制律可记作 $u = K_c x$）。课件 Part 1 第 7–8 页展示了两种截然不同的闭环架构：

1. **理想情况（物理上可测量，States are measurable）**：所有状态 $x$ 直接被传感器读出，送进控制律算出 $u$，驱动被控对象（Plant）。
2. **现实情况（物理上不可测量，但状态能观，Not measurable, but observable）**：在被控对象与控制律之间插入一个**状态观测器（State Observer）**。观测器同时偷看两个信号——**送给系统的控制输入 $u$** 和 **系统吐出来的测量输出 $y$**，在内部悄悄运行一套仿真算法，输出**估计状态 / 重构状态（Estimated / Reconstructed State）** $\hat{x}$，再由控制律用 $\hat{x}$ 去计算控制量 $u$！

```mermaid
flowchart LR
    subgraph S1["情况 A：状态物理可测（直接状态反馈）"]
        direction LR
        CL1["控制律 (Control Law)"] -- "控制输入 u" --> P1["被控对象 (Plant)"]
        P1 -- "输出 y" --> Y1((" "))
        P1 -- "真实状态 x" --> CL1
    end

    subgraph S2["情况 B：状态不可测但能观（观测器反馈）"]
        direction LR
        CL2["控制律 (Control Law)"] -- "控制输入 u" --> J1(("分流"))
        J1 --> P2["被控对象 (Plant)"]
        J1 --> OBS["状态观测器 (State Observer)"]
        P2 -- "输出 y" --> J2(("分流"))
        J2 --> Y2((" "))
        J2 --> OBS
        OBS -- "估计状态 x_hat" --> CL2
    end
```

### 3.2 严格定义与核心记号

> [!important] 定义：状态观测器（State Observer）
> **状态观测器**是一个动态系统（通常以代码形式运行在机器人控制器芯片里），它利用另一个被控系统的已知输入 $u$ 和可测输出 $y$，实时估计该系统的内部状态 $x$。

| 符号 | 英文名称 | 中文名称 | 物理含义 |
| --- | --- | --- | --- |
| $x(t)$ | True State | 真实状态 | 被控系统内部真实发生的物理量（往往无法全部直接测得） |
| $\hat{x}(t)$ | Estimated / Reconstructed State | 估计状态 / 重构状态 | 观测器内部算出来的状态近似值 |
| $e(t) = x(t) - \hat{x}(t)$ | Observation Error | 观测误差 | 真实状态减去估计状态 |

观测器必须满足的**核心收敛目标**：对于**任意**未知初始状态 $x(0)$ 和观测器初始猜测 $\hat{x}(0)$，误差都必须渐近消失：

$$\lim_{t \to \infty} e(t) = \lim_{t \to \infty} \big[x(t) - \hat{x}(t)\big] = 0$$

> [!tip] 为什么要“对任意初值收敛”，而不是直接设 $\hat{x}(0) = x(0)$？
> 因为真实初值 $x(0)$ 根本不知道（要是知道，还观测它干嘛！）。所以我们通常只能随便给观测器设一个初值（比如全零 $\hat{x}(0) = 0$），一开始必然存在初始误差 $e(0) = x(0) - \hat{x}(0) \neq 0$。好观测器的本事，就是让这个初始误差在几秒甚至几毫秒内被迅速“洗掉”。
>
> 此外，工程上还要求观测器满足**内部稳定性（Internal Stability）**：不仅误差 $e(t) \to 0$，观测器自身的状态变量也不能在内部发散爆炸。对于下面推导的线性全维观测器，只要误差系统稳定，内部稳定性就自动成立。

#### 全维 vs 降维观测器

考虑一个 $n$ 阶线性时不变（LTI）系统：

$$\dot{x} = Ax + Bu, \quad x(0) = x_0, \; t \ge 0; \qquad y = Cx$$

前提假设：① 系统状态**完全能观（Fully Observable）**；② 输入 $u$ 与输出 $y$ 可直接测量。

- **全维状态观测器（Full-Order State Observer）**：观测器自身的阶数（状态维数）与原系统完全相同，也是 $n$ 阶——即使 $y$ 已经直接测出了某些状态分量，它仍然把全部 $n$ 个状态一起重构。好处是结构规整、抗量测噪声能力更强（相当于顺便对 $y$ 做了平滑滤波）。
- **降维状态观测器（Reduced-Order State Observer）**：假设输出 $y \in \mathbb{R}^p$ 已经直接给出了 $p$ 个独立状态信息，那么只构造一个 $(n - p)$ 阶的观测器去估计剩下的不可测状态。好处是计算量小，但缺点是隐含对输出 $y$ 的求导，对传感器噪声非常敏感。

### 3.3 全维状态观测器的完整推导（一步不跳）

假设我们要设计一个最一般形式的 $n$ 阶线性观测器，它只能使用自己当前的状态 $\hat{x}$、已知输入 $u$ 和传感器输出 $y$：

$$\dot{\hat{x}} = \hat{A}\hat{x} + Ky + Hu$$

其中 $\hat{A} \in \mathbb{R}^{n \times n}$、$K \in \mathbb{R}^{n \times p}$、$H \in \mathbb{R}^{n \times m}$ 是三个待定的常数矩阵。我们的目标是选定 $(\hat{A}, K, H)$，使得无论真实状态 $x(t)$ 怎么动、控制输入 $u(t)$ 怎么给，误差 $e(t) = x(t) - \hat{x}(t)$ 都一定会衰减到 $0$。

**第 1 步：写出误差的导数 $\dot{e}$**

$$\dot{e} = \dot{x} - \dot{\hat{x}} = (Ax + Bu) - (\hat{A}\hat{x} + Ky + Hu)$$

**第 2 步：代入输出方程 $y = Cx$，并用 $\hat{x} = x - e$ 消去 $\hat{x}$**

> [!warning] 代数替换技巧（避坑关键！）
> 一定要用 $\hat{x} = x - e$ 去替换 $-\hat{A}\hat{x}$，千万不要把第一项 $Ax$ 拆成 $A(\hat{x}+e)$ 后却忘记把 $-KCx$ 也拆开——那样会把 $x$ 和 $\hat{x}$ 混在一起导致符号错乱！用 $\hat{x} = x - e$ 一步到位最干净：

$$\dot{e} = Ax + Bu - \hat{A}(x - e) - KCx - Hu$$

展开 $-\hat{A}(x - e) = -\hat{A}x + \hat{A}e$，然后按 $e$、$x$、$u$ 合并同类项：

$$\dot{e} = \hat{A}e + (A - \hat{A} - KC)x + (B - H)u$$

**第 3 步：消除对未知状态 $x$ 和任意输入 $u$ 的依赖**

我们希望误差自己就能收敛到 $0$，不能因为机器人突然加速（$u$ 很大）或者跑到很远的地方（$x$ 很大）就把误差带偏。要想让上式**与 $x$ 和 $u$ 完全无关**，它们前面的系数矩阵必须恒等于零矩阵：

$$A - \hat{A} - KC = 0 \implies \hat{A} = A - KC$$

$$B - H = 0 \implies H = B$$

**第 4 步：代入得到最终的误差方程与观测器方程**

误差动力学简化为一个纯粹的齐次线性微分方程：

$$\dot{e} = \hat{A}e = (A - KC)e$$

而**全维状态观测器（Full-Order State Observer）**的最终方程有两种完全等价的写法：

$$\dot{\hat{x}} = \underbrace{A\hat{x} + Bu}_{\text{① 模型预测 (Predict)}} + \underbrace{K(y - C\hat{x})}_{\text{② 误差校正 (Correct)}} = \underbrace{(A - KC)\hat{x} + Bu + Ky}_{\text{工程实现形式}}$$

> [!tip] 大白话读懂“预测—校正（Predict–Correct）”结构
> 这条公式简直就是整个现代估计理论的灵魂，以后学卡尔曼滤波依然是这个骨架：
> 1. **第一项 $A\hat{x} + Bu$（影子仿真器）**：把真实系统的物理方程原封不动抄一份跑在电脑里。如果我们的初值猜对、模型完美无缺，光靠这一项就能永远跟住真实状态。
> 2. **第二项 $K(y - C\hat{x})$（纠偏反馈项）**：把传感器真实读数 $y$ 和我们自己预测的读数 $\hat{y} = C\hat{x}$ 相减，得到**量测残差 / 新息（Innovation / Residual）** $y - C\hat{x}$。如果残差不为零，说明猜歪了，就乘以**观测器增益（Observer Gain）** $K$ 把 $\hat{x}$ 往回拉！

**第 5 步：求解误差方程，提炼核心设计问题**

因为 $\dot{e} = (A - KC)e$ 是线性时不变齐次方程，由矩阵指数解（回顾第 7 讲）直接得到：

$$e(t) = e^{(A - KC)t} e(0)$$

因此，对任意初值 $e(0)$ 都有 $\lim_{t \to \infty} e(t) = 0$，**当且仅当**矩阵 $A - KC$ 的所有特征值都具有**严格负实部**——即 $A - KC$ 是**赫尔维茨矩阵（Hurwitz Matrix）**！

> [!important] 观测器存在性定理（能观性的终极意义）
> 可以通过选取增益矩阵 $K$ 将 $A - KC$ 的特征值（即观测器极点）配置到复平面上**任意**期望位置（共轭成对），**当且仅当**系统 $(A, C)$ 是**完全能观（Observable）**的。
>
> - 如果 $(A, C)$ 不完全能观，但不可观模态本身是稳定的（即系统**能检测，Detectable**），我们依然可以让误差收敛，但无法任意加快不可观分量的收敛速度。
> - 如果不可观模态不稳定，那么**任何**观测器都无能为力。

### 3.4 第 9 讲 $L$ 与第 10 讲 $K$ 正负号彻底理清

很多同学做作业或看不同教材时，算出来的增益矩阵符号老是反着，根源在于控制理论界存在**两套完全等价但符号相反的标准记法**。本课程第 9 讲（参考 Dullerud & Paganini）和第 10 讲（Prof. Ji 课件）恰好各用了一套！请把下面这张对照表刻在脑子里：

| 对比项 | 第 9 讲记号（D&P 教材体系） | 第 10 讲记号（本讲课件体系） |
| --- | --- | --- |
| **观测器方程** | $\dot{\hat{x}} = A\hat{x} + Bu + L(\hat{y} - y)$ | $\dot{\hat{x}} = A\hat{x} + Bu + K(y - C\hat{x})$ |
| **误差动力学** | $\dot{e} = (A + LC)e$ | $\dot{e} = (A - KC)e$ |
| **设计目标** | 使 $A + LC$ 赫尔维茨 | 使 $A - KC$ 赫尔维茨 |
| **物理读法** | 加上 $L$ 乘以“预测值 $-$ 实测值” | 加上 $K$ 乘以“实测值 $-$ 预测值” |
| **两套增益换算** | $L = -K$ | $K = -L$ |

> [!warning] 考场与编程防错口诀
> 拿到一道题或一段代码，**先看括号里谁减谁**！
> - 如果是 $+K(y - C\hat{x})$（真值减预测，最常见于卡尔曼滤波与现代控制），误差矩阵必是 **$A - KC$**（减号！）。
> - 如果是 $+L(C\hat{x} - y)$（预测减真值），误差矩阵必是 **$A + LC$**（加号！）。
> - 比如后文例题 1 算出 $K = \begin{bmatrix} 53 \\ 32 \end{bmatrix}$，换成第 9 讲记号就是 $L = \begin{bmatrix} -53 \\ -32 \end{bmatrix}$，二者描述的是**同一个观测器**。

### 3.5 收敛速度 vs 噪声放大：一个无法回避的工程矛盾

设 $A - KC$ 的特征值为 $\lambda_i = -\sigma_i \pm j\omega_i$（$\sigma_i > 0$），记最慢衰减率为 $\sigma = \min_i \sigma_i$，则误差衰减包络满足：

$$\lVert e(t) \rVert \le \kappa \, e^{-\sigma t} \lVert e(0) \rVert$$

- **实部 $-\sigma_i$ 决定收敛快慢**：特征值越靠复平面左侧，$\sigma$ 越大，误差大约在 $4/\sigma$ 秒内就能衰减到 $2\%$ 以下。
- **虚部 $\pm j\omega_i$ 决定振荡**：带虚部的极点会让估计值 $\hat{x}$ 在收敛过程中来回超调振荡。

> [!warning] 既然极点越靠左收敛越快，干嘛不把极点直接配到 $-10000$？
> 这是一个极其深刻的工程权衡！
> - **极点太慢（太靠右）**：观测器还没追上真实状态，控制器就已经拿着过时的假状态 $\hat{x}$ 乱给指令，导致整个闭环失稳。经验法则通常让观测器极点比控制器闭环极点**快 $2 \sim 10$ 倍**。
> - **极点太快（太靠左）**：为了强行拉快收敛速度，算出来的增益 $K$ 数值会变得**极其巨大**！可别忘了观测器方程里有一项 $+Ky$。现实中传感器读数带着噪声 $y_{\text{real}} = Cx + v$，巨大的 $K$ 会直接变成一个**高通噪声放大器（High-Pass Noise Amplifier）**，把微小的传感器毛刺 $v$ 放大几十上百倍灌进 $\hat{x}$，让机械臂剧烈抖动甚至烧毁电机！
>
> **这就是确定性观测器的天花板——我们只能凭经验手动猜极点，没法科学地权衡“跟得快”还是“抗噪稳”。而下半场引入概率论后，卡尔曼滤波器将彻底用数学自动算出最优平衡点！**

---

## 四、手算实战 1：两状态系统全维观测器设计

> [!info]- 🔧 前置知识速补：矩阵的迹（Trace）、行列式（Determinant）与特征值的关系
> 对任意 $2 \times 2$ 矩阵 $M = \begin{bmatrix} m_{11} & m_{12} \\ m_{21} & m_{22} \end{bmatrix}$，设它的两个特征值为 $\lambda_1, \lambda_2$，则永远满足两条黄金恒等式：
> 1. **迹等于特征值之和**：$\operatorname{tr}(M) = m_{11} + m_{22} = \lambda_1 + \lambda_2$
> 2. **行列式等于特征值之积**：$\det(M) = m_{11}m_{22} - m_{12}m_{21} = \lambda_1 \lambda_2$
>
> **用处**：配完极点后，把算出来的 $k_1, k_2$ 代回 $A - KC$，花 30 秒口算一下主对角线之和（迹）与交叉相乘之差（行列式），只要分别等于期望极点之和与期望极点之积，就 $100\%$ 证明你没有算错！

### 4.1 题目（Part 1 Slides 14–17）

给定线性时不变系统：

$$\begin{cases} \dot{x} = \begin{bmatrix} 1 & 3 \\ 2 & -2 \end{bmatrix} x + \begin{bmatrix} 1 \\ 2 \end{bmatrix} u \\[10pt] y = \begin{bmatrix} 1 & -1 \end{bmatrix} x \end{cases}$$

请设计一个**全维状态观测器（Full-Order State Observer）**，使其闭环观测器极点位于 $-10$ 和 $-12$。

### 4.2 零跳步完整手算过程

#### Step 1：先检验能观性（Observability Check）

动手配极点之前，**必须先检查能不能配**！写出矩阵：

$$A = \begin{bmatrix} 1 & 3 \\ 2 & -2 \end{bmatrix}, \qquad B = \begin{bmatrix} 1 \\ 2 \end{bmatrix}, \qquad C = \begin{bmatrix} 1 & -1 \end{bmatrix}$$

计算 $CA$（$1 \times 2$ 行向量乘以 $2 \times 2$ 矩阵，结果是 $1 \times 2$ 行向量）：

$$CA = \begin{bmatrix} 1 & -1 \end{bmatrix} \begin{bmatrix} 1 & 3 \\ 2 & -2 \end{bmatrix} = \begin{bmatrix} 1 \cdot 1 + (-1) \cdot 2, & 1 \cdot 3 + (-1) \cdot (-2) \end{bmatrix} = \begin{bmatrix} -1 & 5 \end{bmatrix}$$

> [!tip] 防错速算技巧：行向量左乘矩阵 = 对矩阵的“行”做线性组合！
> $CA = c_1 \cdot (\text{第 1 行}) + c_2 \cdot (\text{第 2 行})$。这里 $c_1 = 1, c_2 = -1$，所以直接把 $A$ 的第 1 行减去第 2 行：
> $[1, 3] - [2, -2] = [-1, 5]$，一秒出答案！
> **最常见考场失误**：把 $C$ 误乘进 $A$ 的**列**里（算出 $[4, 4]$，实际上那是 $A^\top C^\top$ 的转置）。更坑的是，算错的 $CA$ 往往依然满秩，让你顺利通过能观性检验，最后在后面莫名其妙算错！用“行线性组合”口诀可以彻底杜绝这个错误。

拼出**能观性矩阵（Observability Matrix）** $Q_o$：

$$Q_o = \begin{bmatrix} C \\ CA \end{bmatrix} = \begin{bmatrix} 1 & -1 \\ -1 & 5 \end{bmatrix}$$

算行列式判秩：

$$\det Q_o = 1 \times 5 - (-1) \times (-1) = 5 - 1 = 4 \neq 0 \implies \operatorname{rank} Q_o = 2 = n$$

**结论**：系统**完全能观（Fully Observable）**，可以任意配置观测器极点！

#### Step 2：构造符号化的闭环观测器矩阵 $A - KC$

因为系统有 $n=2$ 个状态、$p=1$ 个输出，所以观测器增益 $K$ 是 $2 \times 1$ 列向量：

$$K = \begin{bmatrix} k_1 \\ k_2 \end{bmatrix}$$

先算外积 $KC$（$2 \times 1$ 乘以 $1 \times 2$ 得 $2 \times 2$ 矩阵）：

$$KC = \begin{bmatrix} k_1 \\ k_2 \end{bmatrix} \begin{bmatrix} 1 & -1 \end{bmatrix} = \begin{bmatrix} k_1 & -k_1 \\ k_2 & -k_2 \end{bmatrix}$$

再算 $A - KC$（注意负负得正！）：

$$A - KC = \begin{bmatrix} 1 & 3 \\ 2 & -2 \end{bmatrix} - \begin{bmatrix} k_1 & -k_1 \\ k_2 & -k_2 \end{bmatrix} = \begin{bmatrix} 1 - k_1 & 3 + k_1 \\ 2 - k_2 & -2 + k_2 \end{bmatrix}$$

#### Step 3：计算特征多项式 $\det[\lambda I - (A - KC)]$

写出矩阵 $\lambda I - (A - KC)$（注意对 $A - KC$ 的每一项都要取负号）：

$$\lambda I - (A - KC) = \begin{bmatrix} \lambda - (1 - k_1) & -(3 + k_1) \\ -(2 - k_2) & \lambda - (-2 + k_2) \end{bmatrix} = \begin{bmatrix} \lambda + k_1 - 1 & -k_1 - 3 \\ k_2 - 2 & \lambda - k_2 + 2 \end{bmatrix}$$

按 $2 \times 2$ 行列式公式 $ad - bc$ 逐步展开：

$$
\begin{aligned}
\det[\lambda I - (A - KC)] &= (\lambda + k_1 - 1)(\lambda - k_2 + 2) - (-k_1 - 3)(k_2 - 2) \\
&= \lambda^2 + \big[(k_1 - 1) + (-k_2 + 2)\big]\lambda + (k_1 - 1)(2 - k_2) + (k_1 + 3)(k_2 - 2)
\end{aligned}
$$

整理一次项系数：$(k_1 - 1) + (-k_2 + 2) = k_1 - k_2 + 1$。

整理常数项（巧妙提取公因式 $(2 - k_2)$，因为 $(k_2 - 2) = -(2 - k_2)$）：

$$(k_1 - 1)(2 - k_2) - (k_1 + 3)(2 - k_2) = (2 - k_2)\big[(k_1 - 1) - (k_1 + 3)\big] = (2 - k_2)(-4) = 4k_2 - 8$$

因此特征多项式为：

$$\det[\lambda I - (A - KC)] = \lambda^2 + (k_1 - k_2 + 1)\lambda + (4k_2 - 8)$$

#### Step 4：对比期望特征多项式，求解 $k_1, k_2$

期望极点为 $-10$ 和 $-12$，对应的期望特征多项式为：

$$(\lambda + 10)(\lambda + 12) = \lambda^2 + 22\lambda + 120$$

让两个多项式的同次幂系数一一相等：

$$
\begin{cases}
4k_2 - 8 = 120 & \Longrightarrow 4k_2 = 128 \Longrightarrow k_2 = 32 \\[6pt]
k_1 - k_2 + 1 = 22 & \Longrightarrow k_1 = 22 + 32 - 1 = 53
\end{cases}
$$

求得观测器增益矩阵：

$$K = \begin{bmatrix} 53 \\ 32 \end{bmatrix}$$

#### Step 5：组装观测器 + 30 秒迹/行列式验算

将 $k_1 = 53, k_2 = 32$ 代回 $A - KC$：

$$A - KC = \begin{bmatrix} 1 - 53 & 3 + 53 \\ 2 - 32 & -2 + 32 \end{bmatrix} = \begin{bmatrix} -52 & 56 \\ -30 & 30 \end{bmatrix}$$

写出最终的全维状态观测器方程：

$$\dot{\hat{x}} = (A - KC)\hat{x} + Bu + Ky = \begin{bmatrix} -52 & 56 \\ -30 & 30 \end{bmatrix} \hat{x} + \begin{bmatrix} 1 \\ 2 \end{bmatrix} u + \begin{bmatrix} 53 \\ 32 \end{bmatrix} y$$

**30 秒验算（强烈推荐每次必做）**：

- **验算迹（Trace）**：$\operatorname{tr}(A - KC) = -52 + 30 = -22$，与期望极点之和 $(-10) + (-12) = -22$ **完全一致！** $\checkmark$
- **验算行列式（Determinant）**：$\det(A - KC) = (-52)(30) - (56)(-30) = -1560 + 1680 = 120$，与期望极点之积 $(-10) \times (-12) = 120$ **完全一致！** $\checkmark$

> [!tip] 高维系统（$n \ge 4$）怎么办？
> 对于 $n \le 3$，上面这套“设符号 $K \to$ 展开特征多项式 $\to$ 对比系数”的手算法最稳妥；对于高阶系统，工程上直接调用 MATLAB / Python `control` 库的 `place(A.T, C.T, poles).T` 或阿克曼公式 `acker`（利用能观与能控的对偶性）。

---

## 五、工程警示 2：汽轮机高压缸壁温不可观案例

### 5.1 物理背景与问题（Part 1 Slides 18–19）

在火力发电厂的**汽轮机高压汽缸金属壁温调节系统**中，高温高压的主蒸汽（流量 $u$、温度 $T_i$）冲入汽缸内部，把汽缸内壁烤热。汽缸两侧由厚重的**法兰螺栓**夹紧，上下缸壁如果温差太大，就会产生巨大的热应力导致汽缸变形甚至开裂。

| 符号 | 物理量 | 能否直接安装传感器？ |
| --- | --- | --- |
| $u, \; T_i$ | 主蒸汽流量、主蒸汽温度 | 已知输入 |
| $x_1$ | **内上壁温**（Inner top wall temperature） | ❌ 汽缸内部高温高压，难以打孔直接测温 |
| $x_2$ | **内下壁温**（Inner bottom wall temperature） | ❌ 同上，不可直接测量 |
| $x_3$ | **外下壁温**（Outer bottom wall temperature） | ✅ **实际测温点** $y = x_3$ |

工程师的美好愿望是：**只在外部好装传感器的外下壁贴一个温度计（测 $y = x_3$），然后设计一个全维状态观测器，把藏在里面的内上壁温 $x_1$ 和内下壁温 $x_2$ 全部推算出来！** 能行吗？

### 5.2 补全完整状态方程与能观性矩阵核对

> [!info] 课件核对说明
> 原始 PDF（Part 1 第 19–20 页 / Slides 18–19）仅给出了高压汽缸横断面示意图和最终的能观性矩阵 $Q_o$，并未直接印出 $(A, B, C)$ 矩阵。下面我们根据汽缸导热的经典一阶热惯性物理模型，结合课件给出的 $Q_o$ **反推并补全其完整状态空间方程**，让你一眼看懂 $Q_o$ 里的每一项是怎么来的！

在经典集中参数热力学模型中，三条传热支路各自满足一阶热惯性方程（$\tau_i > 0$ 为热时间常数，$K_i > 0$ 为传热增益）：

1. 主蒸汽加热内上壁（独立上支路）：$\tau_1 \dot{x}_1 + x_1 = K_1 u \implies \dot{x}_1 = -\dfrac{1}{\tau_1} x_1 + \dfrac{K_1}{\tau_1} u$
2. 主蒸汽加热内下壁（下支路内侧）：$\tau_2 \dot{x}_2 + x_2 = K_2 u \implies \dot{x}_2 = -\dfrac{1}{\tau_2} x_2 + \dfrac{K_2}{\tau_2} u$
3. 内下壁通过缸壁厚度向**外下壁**导热：$\tau_3 \dot{x}_3 + x_3 = K_3 x_2 \implies \dot{x}_3 = \dfrac{K_3}{\tau_3} x_2 - \dfrac{1}{\tau_3} x_3$
4. 实际测温点装在外下壁：$y = x_3$

写成矩阵状态空间形式即为：

$$\dot{x} = \begin{bmatrix} -\dfrac{1}{\tau_1} & 0 & 0 \\[8pt] 0 & -\dfrac{1}{\tau_2} & 0 \\[8pt] 0 & \dfrac{K_3}{\tau_3} & -\dfrac{1}{\tau_3} \end{bmatrix} x + \begin{bmatrix} \dfrac{K_1}{\tau_1} \\[8pt] \dfrac{K_2}{\tau_2} \\[8pt] 0 \end{bmatrix} u, \qquad y = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix} x$$

**现在逐行验算能观性矩阵 $Q_o$**（与 PDF 第 20 页逐项核对）：

- 第 1 行：$C = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}$
- 第 2 行：$CA = \text{第 3 行}(A) = \begin{bmatrix} 0 & \dfrac{K_3}{\tau_3} & -\dfrac{1}{\tau_3} \end{bmatrix}$
- 第 3 行：$CA^2 = (CA)A = \begin{bmatrix} 0 & \dfrac{K_3}{\tau_3} & -\dfrac{1}{\tau_3} \end{bmatrix} \begin{bmatrix} -\dfrac{1}{\tau_1} & 0 & 0 \\ 0 & -\dfrac{1}{\tau_2} & 0 \\ 0 & \dfrac{K_3}{\tau_3} & -\dfrac{1}{\tau_3} \end{bmatrix} = \begin{bmatrix} 0 & -\dfrac{K_3}{\tau_2\tau_3} - \dfrac{K_3}{\tau_3^2} & \dfrac{1}{\tau_3^2} \end{bmatrix}$

拼装成完整的 $Q_o$（与原始 PDF Part 1 Slide 19 完全一致）：

$$Q_o = \begin{bmatrix} C \\ CA \\ CA^2 \end{bmatrix} = \begin{bmatrix} 0 & 0 & 1 \\[6pt] 0 & \dfrac{K_3}{\tau_3} & -\dfrac{1}{\tau_3} \\[10pt] 0 & -\dfrac{K_3}{\tau_2\tau_3} - \dfrac{K_3}{\tau_3^2} & \dfrac{1}{\tau_3^2} \end{bmatrix}$$

> [!warning] 核对勘误提示
> 注意 $Q_o$ 右下角 $(3,3)$ 元素应为 $\dfrac{1}{\tau_3^2}$（由 $(-\frac{1}{\tau_3})(-\frac{1}{\tau_3})$ 得来），旧笔记中曾误抄为 $\frac{1}{\tau_2} + \frac{K_3}{\tau_3^2}$，现已对照原始 PDF 第 20 页彻底修正。

### 5.3 工程诊断：如何一眼读懂“全零列”的物理死刑？

观察 $Q_o$，立刻发现一个触目惊心的现象：**第 1 列全是 $0$！** 而右下角 $2 \times 2$ 子阵（第 1、2 行的第 2、3 列）行列式为 $0 - 1 \cdot \frac{K_3}{\tau_3} = -\frac{K_3}{\tau_3} \neq 0$，因此：

$$\operatorname{rank} Q_o = 2 < 3 = n \implies \textbf{不完全能观（Not Fully Observable）} \implies \textbf{无法设计全维状态观测器！}$$

**怎么从物理上读懂这个数学结论？**
- $Q_o$ 的第 $j$ 列，本质上记录了状态 $x_j$ 在输出 $y$、一阶导 $\dot{y}$、二阶导 $\ddot{y}$ 中的“影子有多重”。
- **第 1 列全为 $0$** 意味着：无论怎么对 $y$ 求导，内上壁温 $x_1$ 在外下壁温度计 $y$ 上都**不留下任何蛛丝马迹**！原因就在上面补全的 $A$ 矩阵里——在这个传热模型中，上缸壁和下缸壁在左右法兰处被视作热解耦的两条独立分支，下壁传感器根本“听不见”上壁的温度变化。

> [!important] 工程师的深刻教训：不可观是“传感器布局”的锅，算法救不了！
> 遇到能观性失败，再高明的数学算法也无米下炊。面对 $\operatorname{rank} Q_o = 2$，工程上只有三条现实出路：
> 1. **根本解决（改硬件 / 改 $C$ 矩阵）**：在上缸壁外壁增设一个热电偶测温点（相当于给输出矩阵 $C$ 加一行），打通 $x_1$ 到输出的信息通道；
> 2. **折中方案（降维观测）**：只用外下壁温 $y$ 重构可观的 $2$ 维子状态 $(x_2, x_3)$，放弃靠 $y$ 闭环修正 $x_1$；
> 3. **补充洞察（能检测性 Detectability）**：注意到 $x_1$ 对应的不可观特征值是 $-\frac{1}{\tau_1} < 0$（自身热力学稳定），理论上可以只靠输入 $u$ 对 $x_1$ 做开环仿真。但只要初温不准、或蒸汽传热系数存在微小误差，开环仿真没有任何纠偏机制——在电厂防裂安全监控中这是绝对不可接受的，因此必须从硬件上加传感器！

---

## 六、引入噪声：从确定性模型迈向随机状态空间模型

到目前为止，Part 1 的所有推导都建立在一个“童话假设”上：物理模型分毫不差，传感器读数一尘不染。然而在真实机器人世界里，噪声无处不在。

### 6.1 机器人学中的随机过程场景（Part 2 Slides 4–6）

课件 Part 2 用三个极其经典的机器人场景，把我们正式带入**随机估计（Stochastic Estimation）**的世界：

1. **自主机器人三大核心问题的交集（Slide 4）**：
   - **建图（Mapping）** $\cap$ **定位（Localization）** $=$ **同步定位与建图（SLAM, Simultaneous Localization and Mapping）**；
   - **建图（Mapping）** $\cap$ **运动控制（Motion Control）** $=$ **主动探索（Exploration）**；
   - **定位（Localization）** $\cap$ **运动控制（Motion Control）** $=$ **主动定位（Active Localization）**；
   - 三者共同交集 $=$ **一体化自主导航框架（Integrated Approaches）**。
   这三件事全都在不确定环境中进行，无一不需要随机状态估计。
2. **多传感器融合实战：ROS `robot_localization`（Slide 5）**：
   Clearpath 无人车同时挂载了 **IMU**（提供姿态角、角速度、三轴线加速度）、**相机**（角速度）、**GPS**（$x, y, z$ 位置）、**3D 感知**和**轮式里程计（Odometry）**（线速度 $\dot{x}$、偏航角速度 $\dot{\psi}$）。每个传感器频率不同、噪声特性不同、观测量也残缺不全，全部送进基于卡尔曼滤波的 `robot_localization` 节点，才能融合出平滑、准确的完整 **3D 状态估计**。
3. **鼠标指针追踪 Demo（Slide 6）**：
   把鼠标在屏幕上的真实运动建模为 $4$ 维状态（二维坐标 + 二维速度），给鼠标位置人为叠加高斯观测噪声（屏幕上的散乱白点），通过配置状态转移矩阵 $A$、过程噪声协方差 $Q$ 和传感器噪声协方差 $R$，卡尔曼滤波器能把跳来跳去的噪点实时还原成光滑精准的绿色追踪轨迹。

### 6.2 连续时间与离散时间随机状态空间模型（Part 2 Slides 7–8）

把确定性系统升级为**随机系统（Stochastic System）**，只需在状态方程和输出方程中分别加上两项随机噪声：

**连续时间形式（Continuous-Time）**：

$$\dot{x} = Ax + Bu + w, \qquad y = Cx + v$$

**离散时间形式（Discrete-Time，计算机与传感器按采样周期 $k$ 工作时的实际形态）**：

$$x_k = A_k x_{k-1} + B_k u_k + w_k, \qquad y_k = C_k x_k + v_k$$

逐项拆解两个新主角：
- $w$ 或 $w_k$：**过程噪声（Process Noise）**——代表一切让“实际运动偏离公式预测”的随机因素，如地面打滑、阵风扰动、未建模的摩擦力、电机执行误差等。
- $v$ 或 $v_k$：**量测噪声（Measurement Noise）**——代表一切让“传感器读数偏离真实值”的随机误差，如 GPS 多径效应、激光雷达测距抖动、ADC 量化噪声等。

> [!warning] 读论文防晕指南：随机估计领域的符号“马甲”
> 控制理论和机器人/SLAM 论文经常对同一个方程用不同字母！课件 Slide 8 专门提醒了以下等价替换，以后读卡尔曼滤波论文请随时对照：
>
> $$x_k = F_k x_{k-1} + B_k u_k + w_k, \qquad z_k = H_k x_k + v_k$$
>
> | 控制理论记法（本讲常用） | 机器人/滤波文献常见记法 | 物理含义 |
> | --- | --- | --- |
> | $A_k$ | $F_k$ | 状态转移矩阵（State Transition Matrix） |
> | $C_k$ | $H_k$ | 观测矩阵 / 量测矩阵（Observation Matrix） |
> | $y_k$ | $z_k$ | 传感器量测值（Measurement / Observation） |

### 6.3 卡尔曼滤波器的一句话直觉（Part 2 Slide 9）

> [!important] 卡尔曼滤波器（Kalman Filter）的定义
> **卡尔曼滤波器**是一种针对**带有高斯噪声的线性系统**，能够最小化**后验估计误差（Posterior Estimate Error）**的**最优滤波器（Optimal Filter）**。

拆开这句话里三个最值钱的关键词：
1. **最优（Optimal）**：它最小化的是均方误差 $\mathbb{E}\big[(x - \hat{x})^\top (x - \hat{x})\big]$——在所有可能的估计器（甚至包括非线性估计器）里，线性高斯条件下没人能比它更准。
2. **后验（Posterior）**：它不是光靠模型盲猜（先验），而是把最新收到的传感器读数融合进来之后的最佳估计。
3. **线性 + 高斯（Linear + Gaussian）**：这是让无限维的概率密度更新坍缩成几行矩阵加减乘除的“魔法开关”（详见第十节）。

**与上半场全维观测器的血缘关系**：全维观测器是用一个**死板的固定增益 $K$** 去做“预测 + $K \times$ 残差”；而卡尔曼滤波器在**每一个时刻 $k$** 都根据“此刻模型有多不靠谱（过程噪声）”和“此刻传感器有多不靠谱（量测噪声）”，动态算出当下最完美的**卡尔曼增益（Kalman Gain）** $K_k$！

要想彻底看懂卡尔曼滤波器是怎么算出来的，我们现在从零开始补齐 4 块概率论基石。

---

## 七、零基础概率论基石：PDF、条件概率与边缘化

> [!info]- 🔧 前置知识速补：离散概率 vs 连续概率，以及“定积分 = 面积”
> - **掷骰子（离散随机变量）**：结果只有 $1,2,3,4,5,6$ 六个点，每个点可以直接分配概率 $\frac{1}{6}$，加起来等于 $1$。
> - **测体温或测机器人坐标（连续随机变量）**：坐标可以是 $1.500000\dots\,\text{m}$ 或 $1.500001\dots\,\text{m}$，区间里有无穷多个实数！如果你给每个单独的实数都分配哪怕一丁点大于 $0$ 的概率，无穷多个正数加起来一定会爆掉（趋于无穷大），不可能等于 $1$。
> - **数学家的妙招**：不再谈“落在某一个精确点的概率”，而是定义**概率密度（Probability Density）** $p(x)$——就像物理学里的“线密度（每米有多少克）”一样，**密度乘以一小段长度 $dx$ 才是那一小段的质量（概率）**，把所有小段拼起来求和就是**定积分（面积）** $\int_c^d p(x)\,dx$！

### 7.1 概率密度函数（Probability Density Function, PDF）

设连续随机变量 $x$ 取值于区间 $[a, b]$（通常是 $(-\infty, +\infty)$），它的分布由一个非负函数 $p(x) \ge 0$ 描述，称为**概率密度函数（Probability Density Function, PDF）**。

- **全概率公理（Axiom of Total Probability）**：曲线下方的**总面积必须等于 $1$**（$x$ 必然落在某个地方）：

$$\int_a^b p(x)\,dx = 1$$

- **区间概率 = 曲线下面积**：$x$ 落在子区间 $[c, d]$ 内的概率为：

$$\Pr(c \le x \le d) = \int_c^d p(x)\,dx$$

> [!warning] 新手最常踩的大坑：为什么 $p(x)$ 可以大于 $1$？
> **密度不是概率！** 只有**面积（积分）**才是概率（必须在 $[0, 1]$ 之间）。
> - 举个极简例子：假设一把高精度激光尺的误差均匀分布在 $[-0.1\,\text{mm}, +0.1\,\text{mm}]$ 这段宽 $0.2\,\text{mm}$ 的窄区间里。为了保证矩形面积 $\text{宽} \times \text{高} = 1$，高度（密度）必须是 $p(x) = \frac{1}{0.2} = 5 > 1$！
> - 同理，一个非常精准（标准差 $\sigma$ 很小）的高斯分布，钟形曲线又窄又高，峰值 $\frac{1}{\sqrt{2\pi}\sigma}$ 可以高达几百甚至几千，完全合法！
> - 另外，对连续随机变量，落在任意**单个精确点**的概率恒为零：$\Pr(x = x_0) = \int_{x_0}^{x_0} p(x)\,dx = 0$（一条竖线的面积是 $0$）。

### 7.2 条件概率密度（Conditional PDF）

**生活直觉**：如果我什么都不告诉你，让你猜一位路人的身高 $x$，分布可能很宽（$1.50\,\text{m} \sim 1.95\,\text{m}$）；但如果我告诉你“他是一名职业篮球中锋”（给定条件 $y$），你对 $x$ 的概率分布就会瞬间收窄并右移到 $2.05\,\text{m}$ 附近！

> [!important] 定义：条件概率密度（Conditional PDF）
> 记 $p(x \mid y)$ 为**在已知 $y \in [r, s]$ 的条件下**，随机变量 $x \in [a, b]$ 的概率密度函数。对**每一个固定的 $y$**，它关于 $x$ 本身都是一条合法的 PDF，满足归一化条件：
>
> $$(\forall y) \qquad \int_a^b p(x \mid y)\,dx = 1$$

**读法提醒**：竖线“$\mid$”读作“在给定……的条件下（given）”。条件概率改变的是分布的**形状和位置**，但不改变“总面积必须为 $1$”的铁律。

### 7.3 联合概率密度（Joint PDF）与边缘化（Marginalization）

机器人状态往往不是一个数，而是 $N$ 维向量 $x = (x_1, x_2, \dots, x_N)$（比如位置 $x, y$ 和朝向 $\theta$）。描述这 $N$ 个变量**同时**取某组值的密度函数，称为**联合概率密度（Joint PDF）**，记作 $p(x_1, x_2, \dots, x_N)$ 或简记为 $p(x)$。

此时全概率公理推广为 $N$ 重积分（高维超体积等于 $1$）：

$$\int_a^b p(x)\,dx = \int_{a_N}^{b_N} \cdots \int_{a_2}^{b_2} \int_{a_1}^{b_1} p(x_1, x_2, \dots, x_N)\,dx_1\,dx_2\cdots dx_N = 1$$

**边缘化（Marginalization）**——从联合分布中“消掉不关心的变量”：

假设你知道了机器人位置 $x_1$ 和电池电量 $x_2$ 的联合密度 $p(x_1, x_2)$，现在你只关心位置 $x_1$ 的分布，不管电量是多少，只需把 $x_2$ 的所有可能取值**积分累加（积掉）**即可：

$$p(x_1) = \int p(x_1, x_2)\,dx_2$$

> [!tip] 几何直觉：把三维“山峰”压扁成二维剪影
> 想象二元联合密度 $p(x_1, x_2)$ 是桌面上的一座三维土丘，总土方体积为 $1$。沿着 $x_2$ 方向把土丘彻底推平压扁到 $x_1$ 轴的墙面上，墙上留下的轮廓曲线就是边缘密度 $p(x_1)$！在后文的贝叶斯公式里，分母 $p(y)$ 就是通过把所有可能状态 $x$ 边缘化积掉算出来的。

---

## 八、贝叶斯公式与贝叶斯推断：递归估计的发动机

### 8.1 联合密度的乘法分解与统计独立

联合密度 $p(x, y)$ 永远可以按两种对称顺序拆成“条件密度 $\times$ 边缘密度”（链式法则）：

$$p(x, y) = p(x \mid y)\,p(y) = p(y \mid x)\,p(x)$$

> [!info]- 🔧 前置知识速补：为什么联合概率 = 条件概率 × 边缘概率？
> 用离散例子一秒秒懂：假设全校有 $1000$ 人，其中 $200$ 人戴眼镜（占 $p(\text{眼镜}) = 0.2$）；在戴眼镜的人里，有 $50\%$ 是男生（即 $p(\text{男} \mid \text{眼镜}) = 0.5$）。那么“既是男生又戴眼镜”的人占全校多少？显然是 $0.2 \times 0.5 = 0.1$（$100$ 人）！反过来，也可以先看男生占比再乘以男生里戴眼镜的比例，算出来是同一批人。连续变量的密度函数遵循完全相同的逻辑！

**特殊情况——统计独立（Statistically Independent）**：
如果知道 $y$ 对猜测 $x$ 没有任何帮助（即 $p(x \mid y) = p(x)$），就称 $x$ 与 $y$ 统计独立，此时联合密度直接拆成乘积：

$$p(x, y) = p(x)\,p(y)$$

*(例如：机器人当前状态 $x_k$ 与此刻传感器的白噪声 $v_k$ 通常是统计独立的。)*

### 8.2 贝叶斯公式（Bayes' Rule）的一行推导

把上面的对称等式 $p(x \mid y)\,p(y) = p(y \mid x)\,p(x)$ 两边同除以 $p(y)$（只要 $p(y) > 0$），立刻得到大名鼎鼎的**贝叶斯公式（Bayes' Rule）**：

$$p(x \mid y) = \frac{p(y \mid x)\,p(x)}{p(y)}$$

> [!tip] 揭开神秘面纱
> 贝叶斯公式根本不是一条新公理，只是乘法公式移个项！它的真正威力在于**倒转了因果推理的方向**：
> - **正向（物理建模很容易）**：我知道“若机器人真在位置 $x$，激光雷达会吐出什么样的读数 $y$”，这就是 $p(y \mid x)$；
> - **反向（机器人真正需要的）**：现在传感器吐出了读数 $y$，反推“机器人最可能在哪个位置 $x$”，这就是 $p(x \mid y)$！
>
> 贝叶斯公式就是连接“正演传感器模型”与“反演状态估计”的唯一桥梁。

其中分母 $p(y)$ 可以由边缘化公式写出：

$$p(y) = \int p(y, x)\,dx = \int p(y \mid x)\,p(x)\,dx$$

可以看到分母里已经把 $x$ 积掉了，它**不依赖于 $x$**，纯粹是一个**归一化常数（Normalizer）**，确保分子算出来的曲线总面积重新等于 $1$。因此在推导分布形状时，常简写为正比形式：

$$p(x \mid y) \propto p(y \mid x)\,p(x) \qquad \text{（后验 } \propto \text{ 似然 } \times \text{ 先验）}$$

### 8.3 生活化类比：为什么医生看体检报告就是一次贝叶斯更新？

想象你去医院查一种罕见病（$x = 1$ 代表患病，$x = 0$ 代表健康），检验结果 $y = +$ 代表阳性：
1. **先验概率（Prior）** $p(x)$：在看化验单之前，医生根据人群发病率对你的初步判断（比如该病发病率仅 $0.1\%$，极低）。
2. **似然 / 检测模型（Likelihood）** $p(y \mid x)$：试剂盒说明书上的指标——“如果真患病，测出阳性的概率是 $99\%$；如果健康，误报阳性的假阳性率是 $5\%$”。
3. **后验概率（Posterior）** $p(x \mid y)$：拿到阳性报告后，医生结合**极低的先验**和**试剂盒的准确率**做贝叶斯更新，发现你真正患病的概率其实还不到 $2\%$，因此不会立刻动手术，而是让你做一次更精准的复查——把这一次的**后验**当成下一次复查的**新先验**！

### 8.4 机器人状态估计中的贝叶斯推断（Bayesian Inference）

把上面四要素直接映射到机器人状态估计（Part 2 Slides 16–17）：

| 数学符号 | 英文术语 | 中文术语 | 机器人中的物理含义 |
| --- | --- | --- | --- |
| $p(x \mid y)$ | **Posterior** | **后验概率** | 拿到传感器观测 $y$ **之后**，对机器人状态 $x$ 的更新信念 |
| $p(x)$ | **Prior** | **先验概率** | 拿到观测 $y$ **之前**的信念（通常由上一时刻状态经运动模型预测得到） |
| $p(y \mid x)$ | **Likelihood / Sensor Model** | **似然 / 传感器模型** | 假设机器人处在状态 $x$ 时，观测到读数 $y$ 的概率密度（如 $y = Cx + v$ 对应的噪声分布） |
| $p(y)$ | **Evidence / Marginal** | **证据 / 边缘概率** | 观测到读数 $y$ 的总概率，起到面积归一化常数的作用 |

#### 拉丁词源辨析：`a priori` vs `a posteriori`（Part 2 Slide 17）

| 拉丁词（正确拼写） | 中文 | 韦氏词典释义与记忆法 |
| --- | --- | --- |
| **a priori** | 先验的 | 源于既有前提或理论推演（seeing **before** data）。记忆：**pri-** = prior = 之前（还没看传感器） |
| **a posteriori** | 后验的 | 源于实际观测到的事实（seeing **after** data）。记忆：**post-** = after = 之后（看完传感器） |

*(注：原始 PDF 第 17 页标题和正文存在轻微拼写笔误 "a poriori / a poseriori"，标准拉丁文与学术拼写为 **a priori** 与 **a posteriori**。)*

#### 递归贝叶斯滤波闭环（卡尔曼滤波与 SLAM 的统一母体）

```mermaid
flowchart LR
    P["先验预测 Prior p(x_k ∣ y_1..k-1)：用运动模型推算当前位置"] --> U["贝叶斯更新 Bayes Update：乘以传感器似然 p(y_k ∣ x_k) 并归一化"]
    S["新传感器观测 y_k"] --> U
    U --> Post["后验信念 Posterior p(x_k ∣ y_1..k)：当下最准的状态分布"]
    Post -- "时间推进 k -> k+1：后验成为下一拍的新先验！" --> P
```

---

## 九、概率矩：均值、协方差矩阵与误差椭球

如果要在机器人有限的内存里存储一个任意形状的高维概率分布 $p(x)$，存下每个点的函数值是不可能的（维度灾难）。怎么办？用几个最核心的数字特征——**概率矩（Probability Moments）**——来抓住分布的“中心在哪”和“有多胖、朝哪歪”。

### 9.1 零阶、一阶与二阶中心矩（Part 2 Slide 18）

| 阶数 | 名称 | 数学公式 | 物理与几何直觉 |
| --- | --- | --- | --- |
| **0 阶矩** | 全概率归一化 | $\int_a^b p(x)\,dx = 1$ | 保证分布“总质量”等于 $1$ |
| **1 阶矩** | **期望 / 均值（Mean / Expectation）** | $\mu = \mathbb{E}[x] = \int x\,p(x)\,dx$ | 概率分布的**质心（重心）**，即单点最优代表值 |
| **2 阶中心矩** | **协方差矩阵（Covariance Matrix）** | $\Sigma = \mathbb{E}\big[(x - \mu)(x - \mu)^\top\big]$ | 刻画各维度偏离均值的**离散程度与相关性** |

### 9.2 协方差矩阵的展开推导（高频必考公式）

在实际推导和计算中，最常用的等价展开式是：

$$\Sigma = \mathbb{E}\big[xx^\top\big] - \mu\mu^\top$$

**一步不跳完整推导**：

1. 把定义式内部的外积 $(x - \mu)(x - \mu)^\top$ 按矩阵分配律展开：

   $$(x - \mu)(x - \mu)^\top = xx^\top - x\mu^\top - \mu x^\top + \mu\mu^\top$$

2. 对两边同时取数学期望 $\mathbb{E}[\cdot]$，利用期望的**线性性质**（和的期望等于期望的和，常数矩阵 $\mu, \mu^\top$ 可以直接提到期望外面）：

   $$
   \begin{aligned}
   \Sigma &= \mathbb{E}[xx^\top] - \mathbb{E}[x]\mu^\top - \mu\mathbb{E}[x]^\top + \mu\mu^\top \\
   &= \mathbb{E}[xx^\top] - \mu\mu^\top - \mu\mu^\top + \mu\mu^\top \\
   &= \mathbb{E}[xx^\top] - \mu\mu^\top \qquad \square
   \end{aligned}
   $$

### 9.3 彻底看懂协方差矩阵的每一个元素与几何意义

以 2D 平面上的移动机器人位置 $x = \begin{bmatrix} x_1 \\ x_2 \end{bmatrix}$ 为例，它的 $2 \times 2$ 协方差矩阵长这样：

$$\Sigma = \begin{bmatrix} \sigma_1^2 & \sigma_{12} \\ \sigma_{21} & \sigma_2^2 \end{bmatrix}, \qquad \sigma_{12} = \sigma_{21} = \mathbb{E}\big[(x_1 - \mu_1)(x_2 - \mu_2)\big]$$

- **主对角线元素 $\sigma_1^2, \sigma_2^2$**：各自维度的**方差（Variance）**。越大表示该方向越不确定（点云越散），开根号 $\sigma_i$ 就是**标准差（Standard Deviation）**，与原物理量同单位（如米）。
- **非对角线元素 $\sigma_{12}$**：两维误差之间的**协方差（Cross-Covariance）**：
  - $\sigma_{12} = 0$：两个方向的误差不相关，误差椭圆规规矩矩沿着坐标轴水平/竖直摆放；
  - $\sigma_{12} > 0$：正相关（$x_1$ 估偏大时 $x_2$ 也倾向于估偏大），误差椭圆向右上方 $45^\circ$ 倾斜；
  - $\sigma_{12} < 0$：负相关，误差椭圆向左上方倾斜！

> [!info]- 🔧 前置知识速补：回顾 [对称正定矩阵与谱分解](/posts/air5023/04-matrix-decomposition-svd/)
> 协方差矩阵 $\Sigma$ 永远满足两条绝佳的线性代数性质：
> 1. **对称性**：$\Sigma^\top = \mathbb{E}\big[((x-\mu)(x-\mu)^\top)^\top\big] = \Sigma$；
> 2. **半正定性（非退化时严格正定）**：对任意非零向量 $v \in \mathbb{R}^N$，
>
>    $$v^\top \Sigma v = \mathbb{E}\big[v^\top (x-\mu)(x-\mu)^\top v\big] = \mathbb{E}\big[(v^\top(x-\mu))^2\big] \ge 0$$
>
>    （平方的期望绝不可能是负数！这就是“方差非负”的高维推广。）
>
> 由第 4 讲的**谱分解定理（Spectral Theorem）**，实对称正定矩阵必可正交对角化为：
>
> $$\Sigma = U \Lambda U^\top = \sum_{i=1}^{N} \lambda_i u_i u_i^\top$$
>
> 其中特征向量 $u_1, \dots, u_N$ 彼此正交，特征值 $\lambda_1, \dots, \lambda_N > 0$！
> - **几何翻译（误差椭球怎么画？）**：把 $\Sigma$ 的特征向量 $u_i$ 画出来，它们就是**误差椭球（Error Ellipsoid）的主轴方向**；把对应特征值开根号 $\sqrt{\lambda_i}$，就是椭球沿该主轴方向的**$1\sigma$ 半轴长度**！这就是你在自动驾驶或 SLAM 可视化界面里看到的机器人周围那个“时大时小、斜着转动的绿色不确定性椭圆”的数学真身！

---

## 十、高斯分布与三大神级性质（直通卡尔曼滤波）

### 10.1 一维高斯分布（1D Gaussian PDF，Part 2 Slide 19）

一维随机变量 $x$ 服从**高斯分布 / 正态分布（Gaussian / Normal Distribution）**，其 PDF 为：

$$p(x \mid \mu, \sigma^2) = \frac{1}{\sqrt{2\pi\sigma^2}} \exp\!\left(-\frac{1}{2} \frac{(x - \mu)^2}{\sigma^2}\right)$$

其中：$\mu$ 为**均值（Mean）**（既是中心也是最高峰/众数 Mode），$\sigma^2$ 为**方差（Variance）**，$\sigma$ 为**标准差（Standard Deviation）**（控制钟形曲线的“胖瘦”——$\sigma$ 越小越瘦高，越笃定；$\sigma$ 越大越矮胖，越没谱）。

> [!warning] 符号小陷阱：$\mathcal{N}(\mu, \sigma^2)$ 还是 $\mathcal{N}(\mu, \sigma)$？
> 课件 Part 2 第 19 页顶部简写成了 $x \sim \mathcal{N}(\mu, \sigma)$，但紧接着公式里写的是 $p(x \mid \mu, \sigma^2)$。在概率论标准教材以及高维推广 $\mathcal{N}(\mu, \Sigma)$ 中，括号里第二个位置放的通常是**方差 $\sigma^2$**（因为一维的协方差矩阵 $\Sigma$ 就是 $\sigma^2$），而部分软件库（如 NumPy `np.random.normal(loc, scale)`）要求传标准差 $\sigma$。写代码和看公式时**务必核对第二个参数是方差还是标准差！**

> [!info]- 🔧 前置知识速补：系数 $\frac{1}{\sqrt{2\pi\sigma^2}}$ 从哪来？
> 它绝不是装饰品，而是为了满足全概率公理 $\int_{-\infty}^{\infty} p(x)\,dx = 1$！
> 借助微积分名公式——高斯积分 $\int_{-\infty}^{\infty} e^{-u^2}\,du = \sqrt{\pi}$：
> 令换元 $u = \frac{x - \mu}{\sqrt{2}\sigma}$，则 $dx = \sqrt{2}\sigma\,du$，于是：
>
> $$\int_{-\infty}^{\infty} \exp\!\left(-\frac{(x-\mu)^2}{2\sigma^2}\right) dx = \sqrt{2}\sigma \int_{-\infty}^{\infty} e^{-u^2}\,du = \sqrt{2}\sigma \cdot \sqrt{\pi} = \sqrt{2\pi\sigma^2}$$
>
> 所以前面必须除以 $\sqrt{2\pi\sigma^2}$，总面积才恰好等于 $1$！

**工程必备的 $3\sigma$ 经验法则**：对任意一维高斯分布，
- $\Pr(\lvert x - \mu \rvert \le 1\sigma) \approx 68.3\%$
- $\Pr(\lvert x - \mu \rvert \le 2\sigma) \approx 95.4\%$
- $\Pr(\lvert x - \mu \rvert \le 3\sigma) \approx 99.7\%$

这就是为什么几乎所有激光雷达、IMU 说明书上的标称精度都喜欢标“$\pm 3\sigma$ 误差”。

### 10.2 多元高斯分布（Multivariate Gaussian PDF，Part 2 Slides 20–21）

对于 $N$ 维连续随机向量 $x \in \mathbb{R}^N$，记 $x \sim \mathcal{N}(\mu, \Sigma)$，其**多元高斯概率密度函数**为：

$$p(x \mid \mu, \Sigma) = \frac{1}{\sqrt{(2\pi)^N \det \Sigma}} \exp\!\left(-\frac{1}{2} (x - \mu)^\top \Sigma^{-1} (x - \mu)\right)$$

其中：
- $\mu \in \mathbb{R}^N$：均值向量；
- $\Sigma \in \mathbb{R}^{N \times N}$：**协方差矩阵（Covariance Matrix）**，要求**对称正定（Symmetric Positive-Definite）**（保证 $\det \Sigma > 0$ 且 $\Sigma^{-1}$ 存在）。

#### 检验 1：退化回一维（$N = 1$）
当 $N = 1$ 时，$\Sigma = [\sigma^2]$ 是一个 $1 \times 1$ 矩阵，$\det \Sigma = \sigma^2$，$\Sigma^{-1} = \frac{1}{\sigma^2}$，代入上式立刻得到：

$$p(x \mid \mu, \sigma^2) = \frac{1}{\sqrt{(2\pi)^1 \sigma^2}} \exp\!\left(-\frac{1}{2} (x - \mu)\frac{1}{\sigma^2}(x - \mu)\right) = \frac{1}{\sqrt{2\pi\sigma^2}} \exp\!\left(-\frac{1}{2}\frac{(x - \mu)^2}{\sigma^2}\right) \;\checkmark$$

#### 检验 2：读懂指数上的二次型——马氏距离与误差椭球
指数里的核心表达式 $d_M^2 = (x - \mu)^\top \Sigma^{-1} (x - \mu)$ 称为**马氏距离（Mahalanobis Distance）**的平方——它是按各个方向不确定性归一化之后的“加权欧氏距离”。

把谱分解 $\Sigma = U \Lambda U^\top$（因而 $\Sigma^{-1} = U \Lambda^{-1} U^\top$）代入，令旋转后的新坐标 $\tilde{x} = U^\top (x - \mu)$：

$$(x - \mu)^\top \Sigma^{-1} (x - \mu) = \tilde{x}^\top \Lambda^{-1} \tilde{x} = \sum_{i=1}^N \frac{\tilde{x}_i^2}{\lambda_i} = c^2$$

这正是标准高维椭球方程！当 $c = 1$ 时，沿主轴 $u_i$ 的半轴长恰好是 $\sqrt{\lambda_i}$。因此，**多元高斯分布的等高线，就是一圈圈同心的误差椭球**。

#### 均值与协方差的积分验证（Part 2 Slide 21）
参数 $\mu$ 与 $\Sigma$ 恰好就是该分布自身的一阶矩和二阶中心矩：

$$\mu = \mathbb{E}[x] = \int_{-\infty}^{\infty} x \, \frac{1}{\sqrt{(2\pi)^N \det \Sigma}} \exp\!\left(-\frac{1}{2}(x-\mu)^\top \Sigma^{-1} (x-\mu)\right) dx$$

$$\Sigma = \mathbb{E}\big[(x-\mu)(x-\mu)^\top\big] = \int_{-\infty}^{\infty} (x-\mu)(x-\mu)^\top \frac{1}{\sqrt{(2\pi)^N \det \Sigma}} \exp\!\left(-\frac{1}{2}(x-\mu)^\top \Sigma^{-1} (x-\mu)\right) dx$$

这意味着：**只要你告诉我 $\mu$ 和 $\Sigma$ 这两个有限维数组，整个无限维的高斯分布就被 $100\%$ 唯一锁定了！**

### 10.3 为什么机器人学如此偏爱高斯分布？三大神级性质

绝大多数现实分布做一次加减乘除或者贝叶斯更新后，形状就会变得奇形怪状、没法用公式写出来。唯独高斯分布拥有三条“逆天”的数学性质，直接撑起了整个卡尔曼滤波器：

#### 性质 1：线性变换封闭（Closed under Linear Transformations）——对应卡尔曼“预测步”
若 $x \sim \mathcal{N}(\mu, \Sigma)$，对它做任意仿射/线性变换 $y = Ax + b$，结果**依然是精确的高斯分布**：

$$y = Ax + b \sim \mathcal{N}\!\left(A\mu + b, \; A \Sigma A^\top\right)$$

- **机器人意义**：只要上一时刻状态 $x_{k-1}$ 是高斯的，经过线性运动方程 $x_k = A_k x_{k-1} + B_k u_k + w_k$（加独立高斯过程噪声 $w_k \sim \mathcal{N}(0, Q_k)$）往前推一步，预测出的新状态**依然是高斯的**，且均值直接传为 $A_k \mu_{k-1} + B_k u_k$，协方差直接传为 $A_k \Sigma_{k-1} A_k^\top + Q_k$！

#### 性质 2：条件分布封闭（Closed under Conditioning）——直接就是卡尔曼“更新步”！
若 $x$ 和 $y$ 联合服从多元高斯分布：

$$\begin{bmatrix} x \\ y \end{bmatrix} \sim \mathcal{N}\!\left( \begin{bmatrix} \mu_x \\ \mu_y \end{bmatrix}, \; \begin{bmatrix} \Sigma_{xx} & \Sigma_{xy} \\ \Sigma_{yx} & \Sigma_{yy} \end{bmatrix} \right)$$

那么在观测到具体读数 $y$ 之后，后验条件分布 $p(x \mid y)$ **依然是精确的高斯分布**，且均值和协方差有闭式解析解：

$$x \mid y \sim \mathcal{N}\!\left( \underbrace{\mu_x + \Sigma_{xy}\Sigma_{yy}^{-1}(y - \mu_y)}_{\text{后验均值 } \mu_{\text{post}}}, \;\; \underbrace{\Sigma_{xx} - \Sigma_{xy}\Sigma_{yy}^{-1}\Sigma_{yx}}_{\text{后验协方差 } \Sigma_{\text{post}}} \right)$$

> [!important] 震撼时刻：你刚刚已经推导出了卡尔曼滤波的更新公式！
> 盯着后验均值里的矩阵 $\Sigma_{xy}\Sigma_{yy}^{-1}$ 看：
>
> $$K_{\text{KF}} \triangleq \Sigma_{xy}\Sigma_{yy}^{-1}$$
>
> 把它写进均值更新里，就是：
>
> $$\mu_{\text{post}} = \mu_x + K_{\text{KF}}(y - \mu_y)$$
>
> 对比 Part 1 的确定性全维观测器 $A\hat{x} + Bu + K(y - C\hat{x})$：**结构一模一样！** 唯一的区别是，这里的增益 $K_{\text{KF}} = \Sigma_{xy}\Sigma_{yy}^{-1}$ 不再是人拍脑袋配极点算出来的，而是由**先验不确定性与传感器不确定性的比值自动算出来的最优权衡**！

#### 性质 3：最大熵原理（Maximum Entropy Principle）——信息论的终极背书
在所有具有相同均值 $\mu$ 和相同协方差 $\Sigma$ 的连续概率分布中，**高斯分布的信息熵（不确定度）最大**。
- **大白话翻译**：当你只知道一个噪声的均值和方差、对它的高阶细节一无所知时，假设它是高斯分布，等价于**“不做任何额外多余的主观脑补，保持最诚实、最保守的估计”**。此外，由**中心极限定理（Central Limit Theorem）**，自然界大量独立微小误差叠加起来，天然就会趋近高斯分布。

### 10.4 手算实战 3：一维机器人定位的贝叶斯/高斯融合（彻底看懂卡尔曼增益！）

光看矩阵公式可能还有点抽象，现在我们用一个小学生的算术就能算明白的**标量 1D 机器人定位数字例子**，亲手做一次贝叶斯更新，亲眼见证卡尔曼增益是怎么自动干活的！

> [!example] 场景设定
> 一台巡检小车在笔直的走廊（1D 坐标轴）上行走：
> 1. **先验预测（里程计推算）**：根据轮子转了多少圈，小车估计自己现在位于 $\mu_p = 10.0\,\text{m}$，但由于轮子会打滑，这次预测的不确定性方差为 $\sigma_p^2 = 4.0\,\text{m}^2$（标准差 $\sigma_p = 2.0\,\text{m}$，比较不准）。即：
>
>    $$p(x) = \mathcal{N}(x;\, 10.0,\, 4.0)$$
>
> 2. **传感器观测（激光测距仪）**：此时走廊尽头的激光测距仪读出 $y = 13.0\,\text{m}$。该激光仪很精准，量测模型为 $y = x + v$，其中噪声 $v \sim \mathcal{N}(0, \sigma_v^2)$，方差仅 $\sigma_v^2 = 1.0\,\text{m}^2$（标准差 $\sigma_v = 1.0\,\text{m}$）。因此似然函数为：
>
>    $$p(y \mid x) = \mathcal{N}(y;\, x,\, 1.0)$$
>
> **问题**：融合里程计（$10.0\,\text{m}$）和激光仪（$13.0\,\text{m}$）之后，小车最可能在几米处？新的不确定性方差是多少？

#### 方法 A：直接套贝叶斯公式（两个高斯相乘配方）

由 $p(x \mid y) \propto p(y \mid x)\,p(x)$，把两个高斯函数的指数直接相加（乘积的指数 = 指数的和）：

$$p(x \mid y) \propto \exp\!\left( -\frac{(y - x)^2}{2\sigma_v^2} - \frac{(x - \mu_p)^2}{2\sigma_p^2} \right) = \exp\!\left( -\frac{(x - 13)^2}{2 \times 1} - \frac{(x - 10)^2}{2 \times 4} \right)$$

把指数里的二次式通分展开并配方（去掉与 $x$ 无关的常数项）：

$$
\begin{aligned}
\frac{(x - 13)^2}{2} + \frac{(x - 10)^2}{8} &= \frac{1}{2}\left[ (x^2 - 26x + 169) + \frac{1}{4}(x^2 - 20x + 100) \right] \\
&= \frac{1}{2}\left[ \frac{5}{4}x^2 - 31x + 194 \right] \\
&= \frac{1}{2 \times 0.8}\left( x^2 - 24.8x \right) + \text{const} \\
&= \frac{(x - 12.4)^2}{2 \times 0.8} + \text{const}
\end{aligned}
$$

直接读出后验高斯分布的参数：

$$\mu_{\text{post}} = 12.4\,\text{m}, \qquad \sigma_{\text{post}}^2 = 0.8\,\text{m}^2 \;\; (\sigma_{\text{post}} \approx 0.894\,\text{m})$$

#### 方法 B：套用多元高斯条件分布公式（卡尔曼更新视角）

因为 $y = x + v$ 且 $x$ 与 $v$ 独立，立刻算出联合高斯块的四个数：
- $\mu_x = \mu_p = 10.0$，$\mu_y = \mathbb{E}[x + v] = 10.0$
- $\Sigma_{xx} = \sigma_p^2 = 4.0$
- $\Sigma_{xy} = \operatorname{Cov}(x, x + v) = \operatorname{Var}(x) + 0 = 4.0$
- $\Sigma_{yy} = \operatorname{Var}(x + v) = \sigma_p^2 + \sigma_v^2 = 4.0 + 1.0 = 5.0$

算出**卡尔曼增益（Kalman Gain）**：

$$K_{\text{KF}} = \Sigma_{xy}\Sigma_{yy}^{-1} = \frac{\sigma_p^2}{\sigma_p^2 + \sigma_v^2} = \frac{4.0}{4.0 + 1.0} = 0.8$$

代入更新公式：

$$\mu_{\text{post}} = \mu_p + K_{\text{KF}}(y - \mu_p) = 10.0 + 0.8 \times (13.0 - 10.0) = 10.0 + 2.4 = 12.4\,\text{m}$$

$$\sigma_{\text{post}}^2 = \Sigma_{xx} - K_{\text{KF}}\Sigma_{yx} = (1 - K_{\text{KF}})\sigma_p^2 = (1 - 0.8) \times 4.0 = 0.8\,\text{m}^2$$

#### 三个拍案叫绝的物理洞察！
1. **谁更靠谱就更信谁**：激光仪方差 $1.0$ 比里程计方差 $4.0$ 小得多（激光仪精度是里程计的 $4$ 倍），于是卡尔曼增益自动算出了 $K_{\text{KF}} = 0.8$——最终结果 $12.4\,\text{m}$ 给了激光仪 $80\%$ 的话语权，只给里程计 $20\%$！
2. **两个极端自动退化**：
   - 若传感器完美无噪（$\sigma_v^2 \to 0$），则 $K_{\text{KF}} \to 1$，完全相信传感器（$\mu_{\text{post}} \to y$）；
   - 若传感器彻底坏了噪声无穷大（$\sigma_v^2 \to \infty$），则 $K_{\text{KF}} \to 0$，彻底忽略传感器（$\mu_{\text{post}} \to \mu_p$），彻底解决了 Part 1 固定增益 $K$ 放大传感器噪声的死结！
3. **融合永远减少不确定性**：融合后的后验方差 $0.8\,\text{m}^2$，不仅远小于里程计的 $4.0\,\text{m}^2$，甚至**比最准的激光仪本身的 $1.0\,\text{m}^2$ 还要更小**！多一份独立信息，就多一分笃定！

---

## 十一、核心公式速查、符号对照与常见易错点

### 11.1 核心公式速查表

| 模块 | 核心公式 | 一句话用途 |
| --- | --- | --- |
| **全维状态观测器** | $\dot{\hat{x}} = A\hat{x} + Bu + K(y - C\hat{x}) = (A - KC)\hat{x} + Bu + Ky$ | 预测 + 残差校正重构全部 $n$ 维状态 |
| **观测误差动力学** | $\dot{e} = (A - KC)e,\quad e(t) = e^{(A-KC)t}e(0)$ | 收敛充要条件：$A - KC$ 赫尔维茨 |
| **能观性判据** | $\operatorname{rank} Q_o = \operatorname{rank}\begin{bmatrix} C \\ CA \\ \vdots \\ CA^{n-1} \end{bmatrix} = n$ | 可任意配置观测器极点的充要条件 |
| **2D 极点验算** | $\operatorname{tr}(A-KC) = \lambda_1 + \lambda_2,\quad \det(A-KC) = \lambda_1\lambda_2$ | 30 秒核查极点配置是否算错 |
| **离散随机模型** | $x_k = A_k x_{k-1} + B_k u_k + w_k,\quad y_k = C_k x_k + v_k$ | 含过程噪声 $w_k$ 与量测噪声 $v_k$ 的机器人模型 |
| **PDF 面积公理** | $\int_a^b p(x)\,dx = 1,\quad \Pr(c \le x \le d) = \int_c^d p(x)\,dx$ | 连续变量的概率是积分面积而非函数值 |
| **边缘化与条件** | $p(x_1) = \int p(x_1, x_2)\,dx_2,\quad \int p(x \mid y)\,dx = 1$ | 积掉不关心的变量；固定条件后仍归一 |
| **贝叶斯公式** | $p(x \mid y) = \dfrac{p(y \mid x)\,p(x)}{p(y)}$ | 后验 $\propto$ 似然 $\times$ 先验，递归滤波核心 |
| **均值与协方差** | $\mu = \mathbb{E}[x],\quad \Sigma = \mathbb{E}[(x-\mu)(x-\mu)^\top] = \mathbb{E}[xx^\top] - \mu\mu^\top$ | 描述分布质心与误差椭球形状 |
| **多元高斯 PDF** | $p(x \mid \mu, \Sigma) = \dfrac{1}{\sqrt{(2\pi)^N \det\Sigma}} \exp\!\left(-\frac{1}{2}(x-\mu)^\top \Sigma^{-1}(x-\mu)\right)$ | 完全由 $(\mu, \Sigma)$ 唯一确定的钟形分布 |
| **高斯线性变换** | $x \sim \mathcal{N}(\mu, \Sigma) \implies Ax + b \sim \mathcal{N}(A\mu + b,\; A\Sigma A^\top)$ | 卡尔曼滤波“预测步”的数学基础 |
| **高斯条件更新** | $\mu_{x \mid y} = \mu_x + \Sigma_{xy}\Sigma_{yy}^{-1}(y - \mu_y),\quad \Sigma_{x \mid y} = \Sigma_{xx} - \Sigma_{xy}\Sigma_{yy}^{-1}\Sigma_{yx}$ | 卡尔曼滤波“更新步”与最优增益 $K_{\text{KF}}$ |

### 11.2 跨讲与跨文献符号对照表

| 物理对象 | Lecture 9 (D&P) | Lecture 10 Part 1 (本讲) | Lecture 10 Part 2 / SLAM 常见文献 |
| --- | --- | --- | --- |
| **状态转移矩阵** | $A$ | $A$ | $A_k$ 或 $F_k$ |
| **观测/输出矩阵** | $C$ | $C$ | $C_k$ 或 $H_k$ |
| **传感器量测值** | $y$ | $y$ | $y_k$ 或 $z_k$ |
| **观测器增益** | $L$（配 $\hat{y} - y$） | $K = -L$（配 $y - \hat{y}$） | 卡尔曼增益 $K_k = \Sigma_{xy}\Sigma_{yy}^{-1}$ |
| **误差闭环矩阵** | $A + LC$ | $A - KC$ | $(I - K_k C_k)$（离散协方差收缩因子） |

### 11.3 常见易错点警报（考前必扫）

> [!warning] 避坑清单 Top 6
> 1. **算 $CA$ 时错乘成列组合**：记住 $CA$ 是对 $A$ 的**行**做线性组合，不是列！
> 2. **搞混 $A - KC$ 与 $A + LC$ 的正负号**：永远先看观测器方程是 $+K(y - C\hat{x})$ 还是 $+L(C\hat{x} - y)$；若算完忘记做 $\operatorname{tr}$ 和 $\det$ 验算，极易丢分。
> 3. **以为极点配得越左越好**：忽略了极大增益 $K$ 乘以带噪输出 $y$ 会导致剧烈的噪声放大。
> 4. **以为不可观系统能靠调大增益救回来**：像汽轮机案例里 $Q_o$ 出现全零列，说明硬件传感器本身“瞎了”，只能加传感器（改 $C$）或改用降维观测器。
> 5. **误把 PDF 的函数值当概率**：连续变量的 $p(x)$ 完全可以大于 $1$，只有 $\int p(x)\,dx$ 才是概率；单点概率 $\Pr(x = x_0) = 0$。
> 6. **混淆 $\mathcal{N}(\mu, \sigma^2)$ 与 $\mathcal{N}(\mu, \sigma)$**：代入公式算方差、卡尔曼增益或写代码时，务必确认题目给的是方差 $\sigma^2$ 还是标准差 $\sigma$！

---

## 十二、零基础自测思考题

1. **概念辨析**：如果把全维状态观测器 $\dot{\hat{x}} = A\hat{x} + Bu + K(y - C\hat{x})$ 中的增益 $K$ 直接设为零矩阵 $K = 0$，会发生什么？它还能保证 $\hat{x}(t) \to x(t)$ 吗？

> [!faq]- 点击查看参考答案
> 当 $K = 0$ 时，观测器退化成纯粹的开环仿真器 $\dot{\hat{x}} = A\hat{x} + Bu$，误差动力学变为 $\dot{e} = Ae$。
> - 如果原系统本身**不稳定**（$A$ 有右半平面特征值），哪怕初始误差 $e(0)$ 只有 $0.0001$，误差也会指数爆炸！
> - 即使原系统本身**稳定**（$A$ 赫尔维茨），我们也完全无法加快收敛速度，而且一旦模型参数有一点点偏差或外界有一点扰动，开环仿真就会永远漂走、毫无纠偏能力。这就是必须引入残差反馈项 $K(y - C\hat{x})$ 的根本原因。

2. **结构诊断**：某三阶系统算出的能观性矩阵 $Q_o$ 第 2 列全为零，而第 1 列与第 3 列线性无关。这说明了什么？如果我们强行写代码算极点配置，会发生什么？

> [!faq]- 点击查看参考答案
> - 说明 $\operatorname{rank} Q_o = 2 < 3$，系统**不完全能观**，具体来说是**第 2 个状态变量 $x_2$** 及其动态在输出 $y$ 和各阶导数中完全没有体现。
> - 如果强行用全维观测器极点配置，$A - KC$ 中对应 $x_2$ 的那个特征值无论你怎么调 $K$ 都纹丝不动（矩阵方程无解或奇异报错）。正确做法是检查硬件能否增加观测 $x_2$ 的传感器（给 $C$ 加一行），或者仅对可观子空间设计 $2$ 阶降维观测器。

3. **概率直觉**：某温度传感器的测量误差服从均匀分布，误差一定落在 $[-0.05^\circ\text{C}, +0.05^\circ\text{C}]$ 之间。请问它的概率密度函数 $p(x)$ 在该区间内等于多少？为什么它大于 $1$ 却不违反概率公理？

> [!faq]- 点击查看参考答案
> 区间总宽度为 $0.05 - (-0.05) = 0.1$。由全概率公理 $\int_{-0.05}^{0.05} p(x)\,dx = 1$，均匀分布为常数高度，故 $p(x) = \frac{1}{0.1} = 10$。
> 这完全不违反概率公理，因为 $p(x)$ 是**概率密度**（单位温度区间上的概率），不是概率本身；任意子区间内的**积分面积**依然严格落在 $[0, 1]$ 之间。

4. **高斯与卡尔曼直觉**：在 [§10.4 的 1D 机器人定位例题](#104-手算实战-3一维机器人定位的贝叶斯高斯融合彻底看懂卡尔曼增益) 中，如果现在换了一台极烂的廉价超声波测距仪，读数依然是 $y = 13.0\,\text{m}$，但它的量测方差高达 $\sigma_v^2 = 16.0\,\text{m}^2$（而里程计先验不变，仍是 $\mu_p = 10.0\,\text{m}, \sigma_p^2 = 4.0\,\text{m}^2$）。请手算新的卡尔曼增益 $K_{\text{KF}}$、后验均值 $\mu_{\text{post}}$ 和后验方差 $\sigma_{\text{post}}^2$，并解释变化方向。

> [!faq]- 点击查看参考答案
> - **卡尔曼增益**：$K_{\text{KF}} = \dfrac{\sigma_p^2}{\sigma_p^2 + \sigma_v^2} = \dfrac{4.0}{4.0 + 16.0} = 0.2$（从 $0.8$ 大幅降到 $0.2$，自动降低对廉价传感器的信任！）。
> - **后验均值**：$\mu_{\text{post}} = 10.0 + 0.2 \times (13.0 - 10.0) = 10.6\,\text{m}$（紧密贴近更靠谱的里程计预测 $10.0\,\text{m}$）。
> - **后验方差**：$\sigma_{\text{post}}^2 = (1 - 0.2) \times 4.0 = 3.2\,\text{m}^2$（虽然传感器很烂，但依然带来了一点新信息，使方差从 $4.0$ 微降至 $3.2$！）。

5. **高维几何**：给定二维高斯分布的协方差矩阵 $\Sigma = \begin{bmatrix} 9 & 0 \\ 0 & 4 \end{bmatrix}$，请不用查表直接说出它的 $1\sigma$ 误差椭圆长什么样（方向、长半轴、短半轴各是多少）？如果把非对角线从 $0$ 改成 $+3$，椭圆会发生什么变化？

> [!faq]- 点击查看参考答案
> - $\Sigma$ 已经是对角矩阵，特征向量就是标准坐标轴 $e_1 = [1, 0]^\top$ 和 $e_2 = [0, 1]^\top$，特征值分别为 $\lambda_1 = 9, \lambda_2 = 4$。
> - 因此 $1\sigma$ 误差椭圆水平摆放：沿 $x_1$ 轴的**长半轴为 $\sqrt{9} = 3$**，沿 $x_2$ 轴的**短半轴为 $\sqrt{4} = 2$**。
> - 若非对角线变为 $+3$（正相关），说明两维误差倾向于同增同减，椭圆的主轴不再平行于坐标轴，而是会**逆时针旋转一定角度向右上方倾斜**。

---

## 十三、中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
| --- | --- | --- |
| State Estimation | 状态估计 | 根据有限且带噪声的传感器线索，推算机器人当前完整物理状态的过程 |
| State Observer | 状态观测器 | 运行在计算机里的“影子系统”，靠已知输入 $u$ 和可测输出 $y$ 重构藏起来的状态 |
| Full-Order State Observer | 全维状态观测器 | 阶数与原系统相同的观测器，把全部 $n$ 个状态一起估计，结构整洁且更抗噪 |
| Reduced-Order State Observer | 降维状态观测器 | 只估计没被传感器直接测出的那 $(n-p)$ 个状态，计算量小但对量测噪声敏感 |
| Estimated / Reconstructed State | 估计状态 / 重构状态 | 观测器实时算出来的状态近似值 $\hat{x}(t)$ |
| Observation Error | 观测误差 | 真实状态减去估计状态 $e(t) = x(t) - \hat{x}(t)$，目标是让它迅速归零 |
| Observer Gain | 观测器增益 | 决定把“量测残差 $y - C\hat{x}$”放大多少倍去拉回估计值的权重矩阵 $K$ |
| Internal Stability | 内部稳定性 | 不仅误差趋于零，观测器内部所有状态量都不会发散爆炸的性质 |
| Hurwitz Matrix | 赫尔维茨矩阵 | 所有特征值实部都严格小于 $0$ 的矩阵，保证线性系统指数稳定收敛 |
| Deterministic System | 确定性系统 | 没有任何随机因素的理想系统，同样起点永远走出完全相同的轨迹 |
| Stochastic System | 随机系统 | 掺杂了环境扰动和传感器误差等随机噪声的真实物理系统 |
| Process Noise | 过程噪声 | 让机器人实际运动偏离公式预测的随机干扰 $w$（如打滑、阵风） |
| Measurement Noise | 量测噪声 | 让传感器读数偏离真实值的随机误差 $v$（如 GPS 漂移、测距抖动） |
| Multi-Sensor Fusion | 多传感器融合 | 把多种各有所长的传感器数据（如 IMU + GPS + 相机）合并成更准的状态估计 |
| Kalman Filter | 卡尔曼滤波器 | 针对线性高斯系统的最优递归滤波器，能动态算出最优权衡增益最小化后验误差 |
| Probability Density Function (PDF) | 概率密度函数 | 描述连续随机变量分布疏密的函数 $p(x)$，曲线下面积才是概率且总面积恒为 $1$ |
| Conditional PDF | 条件概率密度 | 在已知事件 $y$ 发生的条件下，变量 $x$ 的更新分布 $p(x \mid y)$ |
| Joint PDF | 联合概率密度 | 描述多个随机变量同时落入某区域的联合分布函数 $p(x_1, \dots, x_N)$ |
| Marginalization | 边缘化 | 通过把不关心的变量全部积分“压扁消掉”，从联合分布提取单个变量分布的操作 |
| Statistically Independent | 统计独立 | 知道其中一个变量的值对猜测另一个变量毫无帮助，联合密度等于各自密度乘积 |
| Bayes' Rule | 贝叶斯公式 | 倒转因果推理的核心等式 $p(x \mid y) = p(y \mid x)p(x)/p(y)$ |
| Bayesian Inference | 贝叶斯推断 | 用“先验 $\times$ 似然 $\to$ 后验”不断融合新证据、循环更新信念的推理框架 |
| Prior / A Priori | 先验概率 | 在看到最新传感器数据之前，仅凭历史信息或运动模型推算出的初始信念 $p(x)$ |
| Posterior / A Posteriori | 后验概率 | 结合了最新传感器观测数据之后，更新得到的更准确信念 $p(x \mid y)$ |
| Likelihood / Sensor Model | 似然 / 传感器模型 | 给定机器人真在状态 $x$ 时，传感器吐出读数 $y$ 的概率模型 $p(y \mid x)$ |
| Evidence / Marginal Probability | 证据 / 边缘概率 | 贝叶斯公式的分母 $p(y)$，起面积归一化常数的作用 |
| Mean / Expectation | 期望 / 均值 | 概率分布的一阶矩（质心）$\mu = \mathbb{E}[x]$，代表最核心的单点位置 |
| Covariance Matrix | 协方差矩阵 | 二阶中心矩 $\Sigma = \mathbb{E}[(x-\mu)(x-\mu)^\top]$，决定高维误差椭球的大小与倾角 |
| Multivariate Gaussian Distribution | 多元高斯分布 | 完全由均值 $\mu$ 和对称正定协方差矩阵 $\Sigma$ 决定的高维钟形分布，满足线性与条件封闭 |
| Error Ellipsoid | 误差椭球 | 多元高斯分布的等高面，主轴由 $\Sigma$ 的特征向量决定，半轴长为对应特征值的平方根 |
| Kalman Gain | 卡尔曼增益 | 由先验不确定性与量测不确定性比值自动决定的最优融合权重 $K_{\text{KF}} = \Sigma_{xy}\Sigma_{yy}^{-1}$ |

---

*下一讲预告：手握全维观测器的“预测—校正”骨架、贝叶斯递归更新思想，以及多元高斯分布的线性封闭与条件封闭两大神技，我们将正式推导出完整的**卡尔曼滤波器（Kalman Filter）**与**扩展卡尔曼滤波器（EKF）**！*
