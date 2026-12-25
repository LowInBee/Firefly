---
title: "Lecture 9 — 状态观测器、能观性与分离原理（Observers, Observability & Separation Principle）"
published: 2026-09-10
description: "状态空间模型、能观性矩阵与对偶性、格拉姆椭球、PBH 判据、龙伯格观测器设计与分离原理。"
tags: ["AIR5023","AIR6023","robotics","control-theory","observability","luenberger-observer","separation-principle"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 9
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 8 机器人控制](/posts/air5023/08-robot-control/) | 下一讲：[Lecture 10 状态观测器与概率估计基础](/posts/air5023/10-state-observer/)

# Lecture 9 — 状态观测器：能观性、龙伯格设计与分离原理

> [!abstract] 本讲定位与核心脉络
> - **课程**：CUHK(SZ) AIR5023 / AIR6023 *Math Fundamentals for Robotics*（Prof. Xiaoqiang JI）
> - **参考教材**：Dullerud & Paganini (D&P), *A Course in Robust Control Theory: A Convex Approach*, Springer
> - **一句话剧透**：上一讲假设机器人身上的**每一个内部状态 $x$ 都能直接测出来**，从而设计 $u = Kx$；但现实里传感器很少，只能看到局部量测输出 $y$。本讲解决三个递进的核心问题：
>   1. **能不能猜出来？** $\longrightarrow$ **能观性（Observability）** 与 **可检测性（Detectability）**
>   2. **怎么在线实时猜？** $\longrightarrow$ **龙伯格观测器（Luenberger Observer）**
>   3. **用猜出来的 $\hat{x}$ 代替真值 $x$ 去控制，系统会不会炸？** $\longrightarrow$ **分离原理（Separation Principle）**

```mermaid
flowchart LR
    A["现实痛点<br/>只有输出 y, 测不到完整状态 x"] --> B["结构诊断<br/>能观性 Observability<br/>rank(O)=n / Gramian / PBH"]
    B --> C["在线重构<br/>龙伯格观测器<br/>预测 + L(y_hat - y) 校正"]
    C --> D["增益设计<br/>对偶原理 + 极点配置 / LMI<br/>使 A + LC 赫尔维茨稳定"]
    D --> E["闭环联调<br/>分离原理 Separation Principle<br/>eig(M) = eig(A+BF) U eig(A+LC)"]
```

---

## 1. 为什么要学观测器？从“状态反馈”到“输出反馈”

### 1.1 大白话直觉：蒙着眼开车怎么猜引擎温度？

想象你在开一辆赛车，想让车跑得又稳又快，你心里需要知道这辆车的**完整内部状态（State）** $x(t)$：位置、速度、加速度、引擎内部温度、轮胎打滑率……

- 在上一讲（Lecture 8）里，我们开了一个“上帝视角”外挂：假设所有内部状态 $x(t)$ 都有现成的传感器直接读出来，于是控制器只需要把状态乘以一个静态增益矩阵 $F$（或 $K$），就能算出控制指令 $u(t) = Fx(t)$。这叫 **状态反馈（State Feedback）**（对应课件 Slide 6）。
- 但回到真实的机器人世界：**传感器又贵、又占空间、甚至物理上根本装不上**。比如机械臂关节里装了测量角度的编码器，却没装测角速度的传感器；或者电机里没有直接测转子磁通量的传感器；又或者你只能通过车速表和发动机声音（**量测输出（Measured Output）** $y(t)$），去反推引擎内部的温度。

既然直接测不到 $x(t)$，工程师想出了一个极度自然的替代方案：
> **在电脑里造一个“虚拟数字孪生体”**——它接收我们发给机器人的控制指令 $u(t)$ 和传感器传回来的真实测量值 $y(t)$，实时算出一个对真实状态的估计值 $\hat{x}(t)$，然后把 $\hat{x}(t)$ 喂给控制器：$u(t) = F\hat{x}(t)$。

这个“实时猜状态的虚拟程序/动力学系统”，就是 **观测器（Observer）**，也叫 **状态估计器（State Estimator）**；整个闭环架构称为 **输出反馈（Output Feedback）**（对应课件 Slide 8、Slide 21）。

### 1.2 状态反馈 vs 输出反馈（一目了然对比）

| 对比维度 | **状态反馈（State Feedback）** | **输出反馈（Output Feedback）** |
| :--- | :--- | :--- |
| 传感器假设 | 假设完整状态 $x(t)$ 全部可直接测量 | 只能测到部分组合或降维输出 $y(t)$ |
| 控制律 | $u(t) = Fx(t)$（或 $u(t) = Kx(t)$） | $u(t) = F\hat{x}(t)$（用估计值替代真值） |
| 控制器类型 | 静态增益矩阵（无内部记忆） | 动态控制器（内部包含带记忆的观测器） |
| 额外需求 | 只需要 $(A,B)$ 能控/可镇定 | 还需要 $(A,C)$ 能观/可检测 + 设计观测器 |

> [!tip] 概念防混淆：千万别把“能观性”和“观测器”混为一谈！
> - **能观性（Observability）** 是被控对象（机器人 + 传感器安装方式）天生的**物理属性**（是/否问题）。如果传感器装瞎了，你算法写得再花哨也救不了。
> - **观测器（Observer）** 是你作为控制工程师写出来的**软件/算法装置**（设计问题）。只要系统能观，观测器收敛得有多快，完全由你说了算。

> [!warning] 记号提醒（课件内的小切换）
> 细心的同学看原始 PDF 会发现：课件 Slide 5、21、28 用 $K$ 表示状态反馈增益（$u = Kx$），而 Slide 6、29–32 改用 $F$ 表示状态反馈增益（$u = Fx$ 或 $u = F\hat{x}$）。它们指的都是**同一个状态反馈增益矩阵**，换字母只是为了避免和后面某些教材里的观测器增益 $K$ 撞车。

---

## 2. 线性时不变（LTI）状态空间框架全景

在正式研究能观性之前，先把现代控制理论的通用舞台——**状态空间模型（State-Space Model）**（对应课件 Slide 3–5）从零搭起来。

### 2.1 四大矩阵 $(A, B, C, D)$ 的物理意义

一个最一般的连续时间 **线性时不变系统（Linear Time-Invariant System, LTI）** 写成两条方程：

$$
\begin{aligned}
\dot{x}(t) &= A x(t) + B u(t), \qquad x(0) = x_0 \\
y(t) &= C x(t) + D u(t)
\end{aligned}
$$

如果你是第一次见到这四个大写字母，请按下面这张“机器人翻译表”逐项吃透：

| 符号 | 维度 | 中文名称与物理意义 | 大白话类比（以自动巡航小车为例） |
| :--- | :--- | :--- | :--- |
| $x(t)$ | $\mathbb{R}^{n}$ | **状态向量（State Vector）**：描述系统当前全部内部记忆的最小变量集合 | $x = \begin{bmatrix} \text{位置 } p \\ \text{速度 } v \end{bmatrix}$ |
| $u(t)$ | $\mathbb{R}^{m}$ | **输入向量（Input Vector）**：外界（控制器）施加的操控指令 | 油门推力 / 电机力矩 |
| $y(t)$ | $\mathbb{R}^{p}$ | **输出向量（Output Vector）**：传感器实际能读到的数值 | GPS 读数（只测到位置 $p$） |
| $A$ | $\mathbb{R}^{n \times n}$ | **状态矩阵 / 系统矩阵（State Matrix）**：描述没有外力时，状态自己如何演化 | 惯性、阻尼、弹簧回复力（速度带动位置变化） |
| $B$ | $\mathbb{R}^{n \times m}$ | **输入矩阵（Input Matrix）**：描述控制指令 $u$ 如何推动各个状态变化 | 油门力矩通过质量 $1/m$ 影响加速度 |
| $C$ | $\mathbb{R}^{p \times n}$ | **输出矩阵（Output Matrix）**：描述传感器“看见”了哪些状态的线性组合 | $C = \begin{bmatrix} 1 & 0 \end{bmatrix}$ 表示只能看见位置，看不见速度 |
| $D$ | $\mathbb{R}^{p \times m}$ | **直通矩阵（Feedthrough Matrix）**：输入 $u$ 不经系统惯性直接窜到输出 $y$ 的通道 | 多数机械系统 $D=0$（推一下车，位置不会瞬间跳变） |

### 2.2 现代控制理论的三层核心问题（课件 Slide 3–5 总结）

课件开篇帮我们把整个线性系统理论梳理成三大块，本讲正是补齐最后一块拼图：

1. **自治系统分析（Autonomous Systems）**——四元组 $(A, 0, I, 0)$：
   $$
   \dot{x}(t) = Ax(t), \qquad x(0) = x_0
   $$
   没有外力输入，映射“初始条件 $x_0 \mapsto$ 状态轨迹 $x(t)$”。核心关注 **内部稳定性（Internal Stability）**（放手后会不会自己回到原点），核心工具是特征值（极点）、**李雅普诺夫方程（Lyapunov Equation）** $A^\top P + PA = -Q$、李雅普诺夫函数和 **线性矩阵不等式（Linear Matrix Inequality, LMI）**。
2. **含输入系统分析（Systems with Inputs）**：
   $$
   \dot{x}(t) = Ax(t) + Bu(t), \qquad x(0) = 0
   $$
   映射“输入信号 $u(\cdot) \mapsto$ 终端状态 $x(T)=x_d$”。核心关注 **能达性（Reachability）**、**能控性（Controllability）** 与 **可镇定性（Stabilizability）**，核心工具是秩判据、能控性格拉姆矩阵和 LMI。
3. **控制器综合（Synthesis）**——给一个被控对象，造出控制器：
   - **状态反馈控制（State Feedback Control）**：找 $u(t) = Kx(t)$ 使 $\dot{x} = (A+BK)x$ 内部稳定。
   - **最小范数控制（Minimum-Norm Control）**：求解 $\min \lVert u \rVert_{L_2(-\infty,0]}$ 满足 $\Psi_c u = x_0$（花最少能量把系统推到 $x_0$）。
   - **线性二次调节器（Linear Quadratic Regulator, LQR）**：离散形式下最小化状态误差与控制代价的加权和
     $$
     \min_{u_0,\dots,u_{T-1}} \sum_{k=0}^{T-1}\left(x_k^\top Q x_k + u_k^\top R u_k\right) + x_T^\top Q_f x_T \qquad \text{s.t. } x_{k+1} = Ax_k + Bu_k.
     $$

**痛点**：以上三种控制器全都默认 $x(t)$ 是已知的！本讲的任务就是把“已知 $x(t)$”这个前提彻底拿掉。

> [!info]- 🔧 前置知识速补：矩阵指数 $e^{At}$ 与赫尔维茨稳定（Hurwitz Stability）
> **1. 什么是矩阵指数 $e^{At}$？为什么 $\dot{x}=Ax$ 的解是 $x(t)=e^{At}x_0$？**
> 回想高中/大一微积分的标量微分方程 $\dot{x}(t) = a x(t),\; x(0)=x_0$，它的唯一解是 $x(t) = e^{at}x_0$。
> 把标量 $a$ 换成 $n\times n$ 矩阵 $A$ 后，我们照着 $e^{at}$ 的泰勒级数定义 **矩阵指数（Matrix Exponential）**：
>
> $$
> e^{At} := I + At + \frac{(At)^2}{2!} + \frac{(At)^3}{3!} + \cdots = \sum_{k=0}^{\infty} \frac{A^k t^k}{k!}
> $$
>
> 逐项对时间 $t$ 求导：
>
> $$
> \frac{d}{dt}\big(e^{At}\big) = 0 + A + A^2 t + \frac{A^3 t^2}{2!} + \cdots = A\left(I + At + \frac{A^2 t^2}{2!} + \cdots\right) = A e^{At} = e^{At} A
> $$
>
> 所以 $x(t) = e^{At}x_0$ 完美满足 $\dot{x}(t) = A e^{At} x_0 = A x(t)$，且 $t=0$ 时 $e^{A\cdot 0}x_0 = I x_0 = x_0$！
> - **特例秒算**：如果 $A = \mathrm{diag}(\lambda_1, \dots, \lambda_n)$ 是对角矩阵，那么 $e^{At} = \mathrm{diag}(e^{\lambda_1 t}, \dots, e^{\lambda_n t})$。
>
> **2. 什么是赫尔维茨稳定（Hurwitz Stability）？**
> 矩阵 $A$ 被称为 **赫尔维茨稳定（Hurwitz）**，当且仅当 $A$ 的**所有特征值** $\lambda_i$ 的实部都严格小于零：
>
> $$
> \mathrm{Re}(\lambda_i(A)) < 0, \qquad \forall i = 1, \dots, n
> $$
>
> 即所有特征值都严格落在复平面的**开左半平面（Open Left Half-Plane）**。
> - **直觉**：设某个复特征值 $\lambda = \sigma + j\omega$，那么对应的模态按 $e^{\lambda t} = e^{\sigma t}(\cos\omega t + j\sin\omega t)$ 演化。虚部 $\omega$ 只管振荡，决定振幅衰减还是爆炸的是实部 $\sigma$！只有当 $\sigma < 0$ 时，$e^{\sigma t} \xrightarrow{t\to\infty} 0$，从而对任意初值 $x_0$ 都有 $x(t) = e^{At}x_0 \to 0$。
> - **反面记号**：本讲课件中 $\mathbb{C}^+$ 表示**开右半平面（Open Right Half-Plane）**（工程中常把包含虚轴的闭右半平面 $\mathrm{Re}(\lambda)\ge 0$ 统称为不稳定区域，需注意区分）。

---

## 3. 能观性（Observability）的定义与黑箱直觉

### 3.1 大白话直觉：“黑箱倒推初始状态”

假设你面前有一个封死的黑箱，你知道它内部的物理规律（$A$ 和 $C$ 已知），但你**不知道 $t=0$ 时刻里面的初始状态 $x_0$ 是什么**。
现在你盯着黑箱外面的仪表盘 $y(t)$ 看了一小段时间（比如从 $t=0$ 到 $t=T$）。
> 如果凭着这段时间看到的输出曲线 $y(t)$，你能够**唯一、准确无误地反推出**初始状态 $x_0$，就说这个系统是 **能观的（Observable）**！

为什么只要求反推出“初始状态 $x_0$”就够了？因为一旦知道了 $x_0$，由于系统规律 $A$ 已知，未来任意时刻的状态 $x(t) = e^{At}x_0$ 就全被算出来了！

### 3.2 严格数学定义（课件 Slide 9）

先考虑没有控制输入 $u(t) \equiv 0$ 的自治系统：

$$
\dot{x}(t) = A x(t), \qquad x(0) = x_0, \qquad y(t) = C x(t)
$$

由矩阵指数公式，输出信号完全由初始状态 $x_0$ 决定：

$$
y(t) = C e^{At} x_0, \qquad t \ge 0
$$

> [!note] 定义：能观性（Observability）
> 如果通过观测某段时间区间上的输出 $y(t)$，可以**唯一确定**初始状态 $x_0$，则称矩阵对 $(C, A)$（等价地，系统 $(A, C)$）是 **能观的（Observable）**。

**三个关键补充说明**：
1. **为什么可以忽略输入 $u(t)$？** 当系统有输入 $\dot{x} = Ax + Bu, y = Cx + Du$ 时，控制指令 $u(t)$ 是我们自己下达的（完全已知！）。根据线性系统的叠加原理，输出由“零输入响应（只与 $x_0$ 有关）”加“零状态响应（只与 $u$ 有关）”组成。把已知的 $u$ 产生的那部分直接减掉，剩下的问题就一模一样退化回无输入情况。因此**能观性只取决于矩阵对 $(A, C)$，与 $B, D$ 和控制器完全无关**。
2. **映射视角**：能观性本质上问的是线性映射 $x_0 \mapsto y(\cdot) = C e^{At} x_0$ 是不是 **单射（Injective，一对一）**——不同的初始状态，必须产生不同的输出轨迹；绝不允许两个不同的 $x_0^{(1)} \neq x_0^{(2)}$ 给出完全相同的输出曲线！
3. **时间区间长短**：对于连续时间 LTI 系统，只要能观，原则上**任意短**的正时间区间 $[0, T]$（$T>0$）内观测 $y(t)$ 都足以唯一确定 $x_0$。

---

## 4. 经典不可观反例与不可观状态点（含双水箱案例）

### 4.1 经典不可观反例：被藏起来的“隐形子系统”（课件 Slide 10）

考虑如下 2 状态、单输出系统 $(A, C)$：

$$
\begin{bmatrix} \dot{x}_1 \\ \dot{x}_2 \end{bmatrix} = \begin{bmatrix} a_1 & 0 \\ a_2 & a_3 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix}, \qquad y = \begin{bmatrix} c & 0 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix}
$$

我们来动手把微分方程直接解出来：
- 第一行方程是 $\dot{x}_1 = a_1 x_1 + 0 \cdot x_2 = a_1 x_1$，**完全不受 $x_2$ 影响**！直接解得：
  $$
  x_1(t) = e^{a_1 t} x_1(0)
  $$
- 再看输出方程：$y(t) = c x_1(t) + 0 \cdot x_2(t) = c e^{a_1 t} x_1(0)$。

**结论**：无论你盯着仪表盘 $y(t)$ 看一秒还是一万年，$y(t)$ 的公式里**压根就没有出现过 $x_2(0)$**！哪怕 $x_2(0)$ 是 $0$、$1$ 还是 $10^6$，屏幕上看到的输出波形都一模一样。因此 $x_2(0)$ 永远无法从 $y(t)$ 中推断出来，$(C, A)$ **不可观（Unobservable）**。

> [!tip] 一眼识破的“块下三角”结构
> 观察上面矩阵的零块位置：
> $$
> A = \begin{bmatrix} A_{11} & \mathbf{0} \\ A_{21} & A_{22} \end{bmatrix}, \qquad C = \begin{bmatrix} C_1 & \mathbf{0} \end{bmatrix}
> $$
> 第二组状态 $x_2$ 既**不被传感器直接看见**（$C$ 右边为 $0$），也**不会去影响能被看见的 $x_1$**（$A$ 右上角为 $0$）。它就像一个单向听广播的“隐形乘客”，对外界彻底失声。后面第 8 节的 **卡尔曼分解（Kalman Decomposition）** 会证明：**世界上所有不可观系统，换个坐标系看，本质上全都是这种结构！**

### 4.2 不可观状态点（Unobservable Point）（课件 Slide 11）

把“系统是否能观”细化到状态空间里的每一个具体的点 $x_0$，能帮我们获得极其锐利的几何直觉。

> [!note] 定义：不可观状态点（Unobservable Point）
> 状态空间中的初始点 $x_0$ 被称为 **不可观状态点（Unobservable Point）**，如果从它出发，整个未来的输出永远恒为零：
> $$
> x(0) = x_0 \implies y(t) = 0, \qquad \forall t \ge 0
> $$

于是立刻得到等价判据：

$$
(C, A)\text{ 能观} \iff \text{状态空间中除了原点 } x_0 = 0 \text{ 之外，没有任何不可观状态点}
$$

**为什么一定要强调“除了 $x_0 = 0$ 之外”？**
因为 $x_0 = 0$ 代入 $y(t) = C e^{At} \cdot 0 \equiv 0$，原点永远产生零输出，这是线性系统不可避免的。
而假设有两个不同的初始状态 $x_0^{(1)} \neq x_0^{(2)}$ 产生了完全相同的输出 $y^{(1)}(t) \equiv y^{(2)}(t)$，由于线性性，它们的差 $\Delta x_0 := x_0^{(1)} - x_0^{(2)} \neq 0$ 产生的输出就是 $y^{(1)}(t) - y^{(2)}(t) \equiv 0$！也就是说，**“分不清两个不同的初始状态” $\iff$ “存在非零初始状态让输出恒为零”**。

此外，如果 $x_a, x_b$ 都是不可观状态点，它们的任意线性组合 $\alpha x_a + \beta x_b$ 也是不可观状态点——所以不可观状态点构成的其实是一个 **线性子空间（不可观子空间）**。只要存在哪怕一个非零不可观状态点，就存在一整条“隐形直线/方向”！

### 4.3 经典物理案例：对称双水箱（Two Water Tanks）（课件 Slide 7 & Slide 12）

> [!example] 双水箱不可观案例（对照课件 Slide 7 与 Slide 12 图示）
> **物理场景**：地面上并排放着两个**完全一模一样**的水箱，底部各有相同的排水管。状态 $x_1(t)$ 和 $x_2(t)$ 分别是左、右两个水箱的水位高度。
> 但我们手里只有一个**差压传感器**，只能测量两个水箱的**水位高度差**：
> $$
> y(t) = x_2(t) - x_1(t) = \begin{bmatrix} -1 & 1 \end{bmatrix} \begin{bmatrix} x_1(t) \\ x_2(t) \end{bmatrix}
> $$
> **直觉推理**：
> 假设 $t=0$ 时两个水箱装了同样高度的水：$x_1(0) = x_2(0) = c$。因为两个水箱完全对称，排水速度一模一样，所以此后每一秒它们的水位依然完全相等：$x_1(t) = x_2(t)$，于是传感器读数永远是：
> $$
> y(t) = x_2(t) - x_1(t) \equiv 0, \qquad \forall t \ge 0
> $$
> 无论最初两个水箱都是 $1\,\text{cm}$ 浅，还是都是 $10\,\text{m}$ 深，仪表盘都死死指着 $0$！
>
> **严格数学建模验证**：
> 设单水箱排水动力学为 $\dot{x}_1 = -a x_1,\; \dot{x}_2 = -a x_2$（$a > 0$ 为排水系数），即：
> $$
> A = \begin{bmatrix} -a & 0 \\ 0 & -a \end{bmatrix}, \qquad C = \begin{bmatrix} -1 & 1 \end{bmatrix}
> $$
> 对任意 $x_0 = \begin{bmatrix} c \\ c \end{bmatrix}$（$c \in \mathbb{R}$），其输出为：
> $$
> y(t) = C e^{At} x_0 = \begin{bmatrix} -1 & 1 \end{bmatrix} \begin{bmatrix} e^{-at} & 0 \\ 0 & e^{-at} \end{bmatrix} \begin{bmatrix} c \\ c \end{bmatrix} = (-c + c) e^{-at} \equiv 0
> $$
> 所有形如 $x_0 = \begin{bmatrix} c \\ c \end{bmatrix}$ 的点（整条 $45^\circ$ 对角线）全都是 **不可观状态点**！
> $\implies$ **系统不可观！**

**工程启示**：在机器人里，这种“只测相对量、丢失绝对量”的坑极其常见（例如只测两个关节的相对夹角却没测绝对零位、或只用 IMU 测相对增量而没有 GPS/视觉绝对参考）。想治好不可观，**唯一办法是改硬件/加传感器**（给 $C$ 增加新的行，比如给水箱 1 单独装个水位计），纯软件算法绝对无能为力！

---

## 5. 对偶原理（Duality Principle）：白嫖能控性的全部工具

直接硬算微分方程去判断能观性太麻烦了，有没有现成的代数测试？答案是控制理论里最漂亮的定理之一——**对偶原理（Duality Principle）**（课件 Slide 13）。

### 5.1 大白话直觉：“把系统倒过来放，传感器就变成了执行器”

- **能控性（Controllability）** 问的是：**执行器 $B$** 能不能把控制能量“推”到状态空间的每一个角落？
- **能观性（Observability）** 问的是：状态空间每一个角落里的信息，能不能通过 **传感器 $C$** “漏”到外面的输出里？

一个是“从外往里推”（输入 $B$），一个是“从里往外看”（输出 $C$）。数学上把所有箭头反向——即把矩阵统统**转置（Transpose）**——它们竟然是**完全同一件事**！

### 5.2 定理与一步不跳的证明

> [!note] 定理：对偶原理（Duality Theorem）
> 以下两个命题完全等价：
> 1. 系统 $(A, C)$ 是 **能观的（Observable）**；
> 2. 对偶系统 $(A^\top, C^\top)$ 是 **能控的（Controllable）**。（复数域下为 $(A^*, C^*)$ 能控）

**证明**：
根据 Lecture 8 的能控性秩判据，$(A^\top, C^\top)$ 能控，当且仅当其能控性矩阵

$$
Z = \begin{bmatrix} C^\top & A^\top C^\top & (A^\top)^2 C^\top & \cdots & (A^\top)^{n-1} C^\top \end{bmatrix} \in \mathbb{R}^{n \times np}
$$

具有满行秩 $\mathrm{rank}(Z) = n$。
利用矩阵转置运算法则 $(XY)^\top = Y^\top X^\top$，可知 $(A^\top)^k C^\top = (C A^k)^\top$。将 $Z$ 整体转置，得到：

$$
Z^\top = \begin{bmatrix} C \\ CA \\ CA^2 \\ \vdots \\ CA^{n-1} \end{bmatrix} =: \mathcal{O} \in \mathbb{R}^{np \times n}
$$

因为线性代数中**矩阵转置不改变秩**（$\mathrm{rank}(Z) = \mathrm{rank}(Z^\top)$），所以：

$$
(A^\top, C^\top)\text{ 能控} \iff \mathrm{rank}(Z) = n \iff \mathrm{rank}(\mathcal{O}) = n \iff (A, C)\text{ 能观} \qquad \square
$$

### 5.3 为什么说这是本章最划算的定理？——对偶映射全览表

靠这一条定理，你**不需要发明任何新理论、也不需要写任何新代码**，把能控性的所有定理、公式、MATLAB/Python 函数（如 `place`, `lqr`, `acker`）里把 $(A, B)$ 换成 $(A^\top, C^\top)$，瞬间全部变成能观性和观测器设计的现成工具！

| 概念 | **能控性 / 状态反馈侧** | **能观性 / 观测器侧（对偶）** |
| :--- | :--- | :--- |
| 关键接口矩阵 | $B \in \mathbb{R}^{n \times m}$（执行器/输入） | $C^\top \in \mathbb{R}^{n \times p}$（传感器/输出转置） |
| 核心系统对 | $(A, B)$ 能控 | $(A^\top, C^\top)$ 能控 $\iff (A, C)$ 能观 |
| 闭环极点配置矩阵 | $A + BK$（或 $A + BF$） | $A + LC \longleftrightarrow (A + LC)^\top = A^\top + C^\top L^\top$ |
| 秩判据矩阵 | $\mathcal{C} = \begin{bmatrix} B & AB & \cdots & A^{n-1}B \end{bmatrix}$（胖矩阵，行满秩） | $\mathcal{O} = \begin{bmatrix} C \\ CA \\ \vdots \\ CA^{n-1} \end{bmatrix}$（瘦矩阵，列满秩） |
| 格拉姆矩阵 | $W_c = \int_0^\infty e^{At} B B^\top e^{A^\top t} dt$ | $Y = \int_0^\infty e^{A^\top t} C^\top C e^{At} dt$ |
| 弱化条件 | **可镇定性（Stabilizability）** | **可检测性（Detectability）** |

---

## 6. 能观性矩阵（Observability Matrix）与秩判据的由来

上一节虽然用对偶性秒证了 $\mathrm{rank}(\mathcal{O}) = n$，但很多零基础同学心里还是犯嘀咕：“**为什么非得把 $C, CA, CA^2, \dots, CA^{n-1}$ 竖着叠在一起？为什么刚好叠到 $n-1$ 次方就停了？**”
课件 Slide 16–18 用了一个超级接地气的**离散时间方程组推导**，把这层神秘面纱扒得一干二净！

### 6.1 能观性矩阵的定义（课件 Slide 15）

> [!note] 定义：能观性矩阵（Observability Matrix）
> 对 $n$ 维状态、$p$ 维输出的系统 $(A, C)$，定义其 **能观性矩阵（Observability Matrix）**（课件中也记作 $\mathcal{C}_{CA}$ 或 $O$）：
> $$
> \mathcal{O} := \begin{bmatrix} C \\ CA \\ CA^2 \\ \vdots \\ CA^{n-1} \end{bmatrix} \in \mathbb{R}^{np \times n}
> $$
> **能观性秩判据**：$(A, C)$ 能观 $\iff \mathrm{rank}(\mathcal{O}) = n$（列满秩）。

> [!warning] 课件 Slide 15（PDF 第 17 页）小笔误提示
> 原始 PDF 第 17 页写的是 `rank(C_CA) = n <=> range(C_CA) = R^n`。严格来说，因为 $\mathcal{C}_{CA}$ 是 $np \times n$ 的**瘦高矩阵**，它的列空间 $\mathrm{range}(\mathcal{C}_{CA})$ 住在高维空间 $\mathbb{R}^{np}$ 里，而不是 $\mathbb{R}^n$ 里！严谨的等价写法应当是：
> $$
> \mathrm{rank}(\mathcal{O}) = n \iff \mathrm{range}(\mathcal{O}^\top) = \mathbb{R}^n \iff \mathrm{null}(\mathcal{O}) = \{0\}
> $$
> 考试写 $\mathrm{rank}(\mathcal{O}) = n$ 或 $\mathrm{null}(\mathcal{O}) = \{0\}$ 最稳妥！

### 6.2 一步不跳的直觉推导：从离散采样方程解 $x_0$（课件 Slide 16–18）

把系统放到离散时间下（每拍采样一次，$k = 0, 1, 2, \dots, t_f$）：

$$
x_{k+1} = A x_k + B u_k, \qquad y_k = C x_k + D u_k
$$

**第一步：把状态递推一层层剥洋葱展开**

$$
\begin{aligned}
x_1 &= A x_0 + B u_0 \\
x_2 &= A x_1 + B u_1 = A(Ax_0 + Bu_0) + Bu_1 = A^2 x_0 + AB u_0 + B u_1 \\
&\;\;\vdots \\
x_k &= A^k x_0 + \sum_{j=0}^{k-1} A^{k-1-j} B u_j
\end{aligned}
$$

**第二步：左乘 $C$ 并加上 $D u_k$，写出每一拍的传感器读数 $y_k$**

$$
\begin{aligned}
y_0 &= C x_0 + D u_0 \\
y_1 &= CA x_0 + CB u_0 + D u_1 \\
y_2 &= CA^2 x_0 + CAB u_0 + CB u_1 + D u_2 \\
&\;\;\vdots \\
y_{t_f} &= CA^{t_f} x_0 + CA^{t_f-1} B u_0 + \cdots + CB u_{t_f-1} + D u_{t_f}
\end{aligned}
$$

**第三步：已知量全移到右边，未知数 $x_0$ 单独留在左边！**
注意：所有的 $y_k$（传感器测到了）和 $u_k$（我们自己发出去的）以及 $A,B,C,D$ **全都是已知数字**！整套方程里**唯一的未知向量就是 $x_0$**！竖着拼成矩阵乘法：

$$
\underbrace{\begin{bmatrix} C \\ CA \\ CA^2 \\ \vdots \\ CA^{t_f} \end{bmatrix}}_{=: O_{t_f}} x_0 = \begin{bmatrix} y_0 - D u_0 \\ y_1 - CB u_0 - D u_1 \\ y_2 - CAB u_0 - CB u_1 - D u_2 \\ \vdots \\ y_{t_f} - CA^{t_f-1} B u_0 - \cdots - CB u_{t_f-1} - D u_{t_f} \end{bmatrix}
$$

太震撼了！原来**判断能观性，就是在解一个最基础的线性方程组 $O_{t_f} x_0 = b$**！
线性代数告诉我们：方程组 $M x_0 = b$ 对任意合法右端项 $b$ 都有**唯一解** $x_0$，当且仅当系数矩阵 $M$ **列满秩**（即 $\mathrm{rank}(O_{t_f}) = n$）！

**第四步：为什么要截断到 $CA^{n-1}$？——凯莱-哈密顿定理登场！**
眼尖的同学会问：“如果我多采几拍数据（比如 $t_f = 100$），矩阵 $O_{t_f}$ 越来越高，会不会原本秩不够，多采几拍就够了？”
答案是：**过了 $n-1$ 拍之后，再多采一万拍也绝对不会增加任何一点新信息（新秩）！** 背后的数学大杀器就是 **凯莱-哈密顿定理（Cayley–Hamilton Theorem）**。

> [!info]- 🔧 前置知识速补：凯莱-哈密顿定理（Cayley–Hamilton Theorem）
> **定理内容**：任意一个 $n \times n$ 方阵 $A$，都满足它自己的特征多项式方程！
> 设 $A$ 的特征多项式为：
> $$
> p(\lambda) = \det(\lambda I - A) = \lambda^n + a_{n-1}\lambda^{n-1} + \cdots + a_1 \lambda + a_0
> $$
> 把标量 $\lambda$ 替换成矩阵 $A$（常数项 $a_0$ 乘上单位阵 $I$），结果**必然严格等于零矩阵**：
> $$
> p(A) = A^n + a_{n-1} A^{n-1} + \cdots + a_1 A + a_0 I = \mathbf{0}
> $$
> **2×2 手算验证**：取 $A = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix}$。
> - 特征多项式：$p(\lambda) = \det\begin{bmatrix} \lambda - 1 & -1 \\ 0 & \lambda - 1 \end{bmatrix} = (\lambda - 1)^2 = \lambda^2 - 2\lambda + 1$。
> - 代入 $A$ 计算 $A^2 - 2A + I$：
>   $$
>   \begin{bmatrix} 1 & 2 \\ 0 & 1 \end{bmatrix} - 2\begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix} + \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} 0 & 0 \\ 0 & 0 \end{bmatrix} \quad \checkmark
>   $$
> **神效**：移项即得 $A^n = -a_{n-1} A^{n-1} - \cdots - a_1 A - a_0 I$！这意味着 $A^n$（以及归纳法可得的所有更高次幂 $A^{n+1}, A^{n+2}, \dots$）**全都可以写成低次幂 $\{I, A, \dots, A^{n-1}\}$ 的线性组合**！

把 $A^n = -\sum_{i=0}^{n-1} a_i A^i$ 两边左乘 $C$：

$$
CA^n = -\sum_{i=0}^{n-1} a_i \, CA^i \in \mathrm{span}\{C, CA, \dots, CA^{n-1}\}
$$

所以从 $CA^n$ 往后的每一行，全都是前面 $n$ 个块行 $\{C, CA, \dots, CA^{n-1}\}$ 的线性组合（纯属“车轱辘话”）！因此对任何 $t_f \ge n - 1$，都有：

$$
\mathrm{rank}(O_{t_f}) = \mathrm{rank}(\mathcal{O}), \qquad \mathcal{O} = \begin{bmatrix} C \\ CA \\ \vdots \\ CA^{n-1} \end{bmatrix}
$$

并且如果你真的算出了 $\mathcal{O} x_0 = 0$，那这个 $x_0$ 就是让所有时刻输出都恒为零的 **不可观状态点**（$\mathrm{null}(\mathcal{O})$ 就是不可观子空间）。

### 6.3 手算数字小例子：靠“只测位置”反推小车的初始位置和速度

> [!example] 例题 1：匀速移动机器人的批量初态重构
> 一台在直线轨道上匀速行驶的小车（采样周期 $\Delta t = 1\,\text{s}$，无控制输入 $u_k = 0$），状态 $x_k = \begin{bmatrix} p_k \\ v_k \end{bmatrix}$（位置、速度），动力学为 $p_{k+1} = p_k + v_k,\; v_{k+1} = v_k$。我们只有 GPS，**只能测位置** $y_k = p_k$：
> $$
> A = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix}, \qquad C = \begin{bmatrix} 1 & 0 \end{bmatrix}
> $$
> **步骤 1：判断能观性**（$n=2$，只需算到 $CA^{2-1} = CA$）
> $$
> C = \begin{bmatrix} 1 & 0 \end{bmatrix}, \qquad CA = \begin{bmatrix} 1 & 0 \end{bmatrix}\begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} 1 & 1 \end{bmatrix}
> $$
> 拼出能观性矩阵：
> $$
> \mathcal{O} = \begin{bmatrix} C \\ CA \end{bmatrix} = \begin{bmatrix} 1 & 0 \\ 1 & 1 \end{bmatrix}, \qquad \det(\mathcal{O}) = 1 \neq 0 \implies \mathrm{rank}(\mathcal{O}) = 2 = n
> $$
> **结论**：虽然没装速度计，但系统完全能观！（直觉：连拍两张位置照片一减，速度就出来了！）
>
> **步骤 2：实测反推 $x_0$**
> 假设测得 $y_0 = 2\,\text{m}$，$y_1 = 5\,\text{m}$，解方程 $\mathcal{O} x_0 = \begin{bmatrix} y_0 \\ y_1 \end{bmatrix}$：
> $$
> \begin{bmatrix} 1 & 0 \\ 1 & 1 \end{bmatrix} \begin{bmatrix} p_0 \\ v_0 \end{bmatrix} = \begin{bmatrix} 2 \\ 5 \end{bmatrix} \implies p_0 = 2\,\text{m}, \quad v_0 = 5 - 2 = 3\,\text{m/s}
> $$
> **步骤 3：验证凯莱-哈密顿截断**
> 若再测第 2 秒 $CA^2 = \begin{bmatrix} 1 & 2 \end{bmatrix}$，注意到 $\begin{bmatrix} 1 & 2 \end{bmatrix} = 2\begin{bmatrix} 1 & 1 \end{bmatrix} - \begin{bmatrix} 1 & 0 \end{bmatrix} = 2CA - C$，确实没有任何新秩！

---

## 7. 能观性算子、格拉姆矩阵与能观椭球

前面学到的秩判据只能回答一个“非黑即白”的问题：**0（不可观）还是 1（能观）**？
但在真实机器人工程里，我们更关心一个**定量问题**：“同样都是能观的系统，**哪个状态方向特别容易看清楚，哪个状态方向模模糊糊、稍微来点噪声就看瞎了？**”
这就是 **能观性算子（Observability Operator）**、**能观性格拉姆矩阵（Observability Gramian）** 和 **能观椭球（Observability Ellipsoid）** 要解决的事（对应课件 Slide 14–15, 19）。

### 7.1 大白话直觉：“扯着嗓子喊，谁的声音能量最大？”

想象状态空间里的每个初始状态 $x_0$（假设大家模长都是 $1$，站在单位球面上）都是一个站在房间里的人，输出 $y(t) = Ce^{At}x_0$ 就是门外麦克风录到的声波。
- 录下从 $t=0$ 到 $t=\infty$ 整段声音的**总能量**：
  $$
  E_{\text{out}}(x_0) = \int_0^\infty \lVert y(t) \rVert^2 \, dt
  $$
- 如果某个方向 $x_0$ 喊出来的总声音能量很大，说明它**非常容易被传感器捕捉到（强能观）**；
- 如果某个方向几乎哑巴（能量接近 $0$），说明稍微有一点传感器噪声就会把它淹没（弱能观）；
- 如果某个非零方向总能量严格等于 $0$，那就是彻底失声的 **不可观方向**！

> [!info]- 🔧 前置知识速补：$L_2[0,\infty)$ 信号空间与伴随算子 $\Psi_o^*$
> 1. **$L_2[0,\infty)$ 空间**：所有“总能量有限”的连续时间信号 $z(t)$ 的集合，要求 $\lVert z \rVert_{L_2[0,\infty)}^2 := \int_0^\infty z(\tau)^* z(\tau)\, d\tau < \infty$。两个信号的内积定义为 $\langle z_1, z_2 \rangle_{L_2} := \int_0^\infty z_1(\tau)^* z_2(\tau)\, d\tau$（注：对实信号，共轭转置 $*$ 就是普通转置 $\top$）。
> 2. **为什么要假设 $A$ 是赫尔维茨稳定的？** 如果 $A$ 不稳定，$y(t) = Ce^{At}x_0$ 会指数发散，积分 $\int_0^\infty \lVert y(t)\rVert^2 dt = \infty$ 根本算不出来！$A$ Hurwitz 保证了输出信号指数衰减，总能量必然有限，即 $y \in L_2[0,\infty)$。
> 3. **什么是伴随算子（Adjoint Operator）$\Psi_o^*$？** 它是有限维矩阵共轭转置 $M^*$ 在函数空间上的推广：对于任意向量 $x_0$ 和信号 $z$，满足“把算子从内积右边挪到左边”的等式：
>    $$
>    \langle z, \, \Psi_o x_0 \rangle_{L_2} = \langle \Psi_o^* z, \, x_0 \rangle_{\mathbb{C}^n}
>    $$

### 7.2 能观性算子 $\Psi_o$ 与其伴随 $\Psi_o^*$（课件 Slide 14）

对自治系统 $\dot{x}=Ax, y=Cx, x(0)=x_0 \in \mathbb{C}^n$（假设 $A$ Hurwitz），定义 **能观性算子（Observability Operator）** $\Psi_o: \mathbb{C}^n \to L_2[0,\infty)$：

$$
(\Psi_o x_0)(t) := \begin{cases} C e^{At} x_0, & t \ge 0 \\ 0, & t < 0 \end{cases}
$$

- 它把初始状态 $x_0$ 映射成整条输出波形 $y = \Psi_o x_0$。
- **能观性等价表述**：$(A,C)$ 能观 $\iff \mathrm{null}(\Psi_o) = \{0\}$（注意：这一条零空间等价性本身**不依赖稳定性**，只是定义在 $L_2$ 上时需要 $A$ Hurwitz 保证算子有界）。
- **推导其伴随算子 $\Psi_o^*: L_2[0,\infty) \to \mathbb{C}^n$**：
  $$
  \langle z, \Psi_o x_0 \rangle_{L_2} = \int_0^\infty z(\tau)^* C e^{A\tau} x_0 \, d\tau = \left(\int_0^\infty e^{A^*\tau} C^* z(\tau) \, d\tau\right)^* x_0 = \langle \Psi_o^* z, x_0 \rangle_{\mathbb{C}^n}
  $$
  因此立刻读出伴随算子公式：
  $$
  \Psi_o^* z = \int_0^\infty e^{A^*\tau} C^* z(\tau) \, d\tau
  $$

### 7.3 能观性格拉姆矩阵 $Y$ 与李雅普诺夫方程（课件 Slide 15）

把 $\Psi_o^*$ 和 $\Psi_o$ 复合起来，就得到一个 $n \times n$ 半正定对称矩阵——**能观性格拉姆矩阵（Observability Gramian）** $Y$（实系统下）：

$$
Y := \Psi_o^* \Psi_o = \int_0^\infty e^{\tau A^\top} C^\top C e^{\tau A} \, d\tau \in \mathbb{R}^{n \times n}
$$

**它的物理意义一目了然**：对任意初始状态 $x_0$，计算二次型 $x_0^\top Y x_0$：

$$
x_0^\top Y x_0 = \int_0^\infty x_0^\top e^{\tau A^\top} C^\top C e^{\tau A} x_0 \, d\tau = \int_0^\infty \lVert C e^{A\tau} x_0 \rVert^2 \, d\tau = \lVert \Psi_o x_0 \rVert_{L_2[0,\infty)}^2
$$

- $x_0^\top Y x_0$ 就是初始状态 $x_0$ 产生的**总输出信号能量**！
- $(A, C)$ 能观 $\iff$ 对所有 $x_0 \neq 0$ 都有 $x_0^\top Y x_0 > 0 \iff Y \succ 0$（正定）$\iff \mathrm{range}(Y) = \mathbb{R}^n$！

**怎么不用算无穷积分就求出 $Y$？——李雅普诺夫方程！**
当 $A$ 赫尔维茨稳定时，$Y$ 是如下线性矩阵方程——**李雅普诺夫方程（Lyapunov Equation）**——的唯一解：

$$
A^\top Y + Y A + C^\top C = 0
$$

**一步不跳的推导**：
对被积函数 $f(t) := e^{A^\top t} C^\top C e^{At}$ 求时间导数（用乘积法则，注意矩阵指数导数 $\frac{d}{dt} e^{At} = e^{At} A$ 且 $\frac{d}{dt} e^{A^\top t} = A^\top e^{A^\top t}$）：

$$
\frac{d}{dt}\left(e^{A^\top t} C^\top C e^{At}\right) = A^\top e^{A^\top t} C^\top C e^{At} + e^{A^\top t} C^\top C e^{At} A
$$

两边同时从 $t=0$ 积分到 $t=\infty$：
- **左边**（牛顿-莱布尼茨公式）：
  $$
  \Big[ e^{A^\top t} C^\top C e^{At} \Big]_0^\infty = \underbrace{0}_{\text{因为 }A\text{ Hurwitz, }e^{At}\to 0} - \; I \cdot C^\top C \cdot I = -C^\top C
  $$
- **右边**（把常矩阵 $A^\top$ 和 $A$ 提到积分号外）：
  $$
  A^\top \underbrace{\left(\int_0^\infty e^{A^\top t} C^\top C e^{At} \, dt\right)}_{Y} + \underbrace{\left(\int_0^\infty e^{A^\top t} C^\top C e^{At} \, dt\right)}_{Y} A = A^\top Y + Y A
  $$

左右相等即得 $A^\top Y + Y A = -C^\top C$，即 $A^\top Y + YA + C^\top C = 0$。$\square$

### 7.4 能观椭球（Observability Ellipsoid）与手算例题（课件 Slide 19）

> [!note] 定义：能观椭球（Observability Ellipsoid）
> 所有满足“输出总能量不超过 $1$”的初始状态集合，称为 **能观椭球（Observability Ellipsoid）**：
> $$
> \mathcal{E}_o = \left\{ x \in \mathbb{C}^n \;\middle|\; \lVert \Psi_o x \rVert_{L_2[0,\infty)}^2 \le 1 \right\} = \left\{ x \in \mathbb{C}^n \;\middle|\; x^* Y x \le 1 \right\}
> $$

**几何直觉（为什么轴越短反而越好观？）**：
因为 $Y$ 是对称半正定矩阵，可以特征值分解为 $Y = U \Lambda U^*$，特征值 $\lambda_i \ge 0$。在特征向量坐标 $\tilde{x} = U^* x$ 下，不等式变成标准椭球方程：

$$
\sum_{i=1}^{n} \lambda_i |\tilde{x}_i|^2 \le 1 \iff \sum_{i=1}^{n} \frac{|\tilde{x}_i|^2}{\left(\dfrac{1}{\sqrt{\lambda_i}}\right)^2} \le 1
$$

椭球沿着第 $i$ 个特征向量 $u_i$ 方向的 **半轴长度** 就是 $\dfrac{1}{\sqrt{\lambda_i}}$（对应课件 Slide 19 的椭球图示）：
- **$\lambda_i$ 很大** $\implies$ 半轴 $\frac{1}{\sqrt{\lambda_i}}$ **很短** $\implies$ 只需很小的初始位移 $x_0$ 就能在输出里弄出 $1$ 单位能量 $\implies$ **这个方向极易观测（强能观）**！
- **$\lambda_i$ 很小** $\implies$ 半轴 $\frac{1}{\sqrt{\lambda_i}}$ **很长** $\implies$ 得把初始状态拉得非常大，传感器里才勉强有 $1$ 单位能量 $\implies$ **这个方向很难观测（弱能观）**！
- **存在某个 $\lambda_i = 0$** $\implies$ 半轴 $\frac{1}{\sqrt{0}} = \infty$，椭球在这个方向被拉成无限长的“圆柱筒” $\implies$ **$(A, C)$ 不可观**！

> [!example] 例题 2：手算格拉姆矩阵 $Y$ 与能观椭球半轴
> 设二维稳定系统 $A = \begin{bmatrix} -1 & 0 \\ 0 & -4 \end{bmatrix}$，$C = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix}$（两个独立衰减的状态，$x_1$ 衰减慢，$x_2$ 衰减快）。
>
> **步骤 1：用李雅普诺夫方程 $A^\top Y + Y A + C^\top C = 0$ 求 $Y$**
> 设对称矩阵 $Y = \begin{bmatrix} y_{11} & y_{12} \\ y_{12} & y_{22} \end{bmatrix}$，代入计算：
> $$
> \begin{bmatrix} -1 & 0 \\ 0 & -4 \end{bmatrix} \begin{bmatrix} y_{11} & y_{12} \\ y_{12} & y_{22} \end{bmatrix} + \begin{bmatrix} y_{11} & y_{12} \\ y_{12} & y_{22} \end{bmatrix} \begin{bmatrix} -1 & 0 \\ 0 & -4 \end{bmatrix} + \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} = \begin{bmatrix} 0 & 0 \\ 0 & 0 \end{bmatrix}
> $$
> 逐项对比得：
> - $(1,1)$ 项：$-2 y_{11} + 1 = 0 \implies y_{11} = \dfrac{1}{2}$
> - $(1,2)$ 项：$-5 y_{12} = 0 \implies y_{12} = 0$
> - $(2,2)$ 项：$-8 y_{22} + 1 = 0 \implies y_{22} = \dfrac{1}{8}$
>
> 所以 $Y = \begin{bmatrix} 1/2 & 0 \\ 0 & 1/8 \end{bmatrix}$，特征值 $\lambda_1 = \frac{1}{2},\; \lambda_2 = \frac{1}{8}$ 均大于 $0$（系统能观）。
>
> **步骤 2：解读能观椭球 $\frac{1}{2} x_1^2 + \frac{1}{8} x_2^2 \le 1$**
> - $x_1$ 方向半轴长：$\frac{1}{\sqrt{1/2}} = \sqrt{2} \approx 1.414$（**短轴**）
> - $x_2$ 方向半轴长：$\frac{1}{\sqrt{1/8}} = 2\sqrt{2} \approx 2.828$（**长轴**）
>
> **物理理解**：因为 $x_2$ 按 $e^{-4t}$ 瞬间就衰减没了，传感器还没来得及看清它就消失了，所以 $x_2$ 的初值比 $x_1$ 难估计得多，表现为椭球在 $x_2$ 方向更“胖/长”！

---

## 8. 卡尔曼分解、可检测性与 PBH 判据

如果一个系统算出来 $\mathrm{rank}(\mathcal{O}) < n$（不可观），是不是就彻底判死刑、没法造观测器了呢？
**不是！** 举个生活例子：假如你家客厅里有个看不见的角落（不可观），但那个角落里的灰尘会**自己自动蒸发消失**（内部稳定衰减），你根本不需要盯着它，过一会儿你猜它等于 $0$ 就自动猜对了！
这就是本节三个大杀器：**卡尔曼分解（Kalman Decomposition）**、**可检测性（Detectability）** 与 **PBH 判据（Popov–Belevitch–Hautus Test）**（对应课件 Slide 20, 23）。

### 8.1 卡尔曼能观性分解（Kalman Observability Decomposition）

> [!note] 定理：卡尔曼能观性分解（课件 Slide 20 & 23）
> 对**任意**线性系统 $(A, C)$，总存在可逆坐标变换矩阵 $T \in \mathbb{R}^{n \times n}$，使得在新坐标 $\tilde{x} = Tx = \begin{bmatrix} \tilde{x}_1 \\ \tilde{x}_2 \end{bmatrix}$ 下：
> $$
> T A T^{-1} = \begin{bmatrix} \widetilde{A}_{11} & \mathbf{0} \\ \widetilde{A}_{21} & \widetilde{A}_{22} \end{bmatrix}, \qquad C T^{-1} = \begin{bmatrix} \widetilde{C}_1 & \mathbf{0} \end{bmatrix}
> $$
> 其中 $(\widetilde{A}_{11}, \widetilde{C}_1)$ 是**完全能观的**（维度 $n_1 = \mathrm{rank}(\mathcal{O})$）。

把新坐标下的方程写开，瞬间就明白了：

$$
\begin{aligned}
\dot{\tilde{x}}_1 &= \widetilde{A}_{11} \tilde{x}_1 \\
\dot{\tilde{x}}_2 &= \widetilde{A}_{21} \tilde{x}_1 + \widetilde{A}_{22} \tilde{x}_2 \\
y &= \widetilde{C}_1 \tilde{x}_1
\end{aligned}
$$

- **$\tilde{x}_1$（可见子系统）**：维度等于 $\mathrm{rank}(\mathcal{O})$，自己独立演化，并驱动传感器输出 $y$。
- **$\tilde{x}_2$（隐形子系统）**：维度等于 $n - \mathrm{rank}(\mathcal{O})$，永远不出现在 $y$ 里，也不会反过来影响 $\tilde{x}_1$。
- 这就是第 4.1 节经典反例的终极一般化！

### 8.2 可检测性（Detectability）与观测器存在的充要条件

> [!note] 定义与存在性定理（课件 Slide 23）
> - **可检测性（Detectability）**：若卡尔曼分解中隐藏子系统的矩阵 $\widetilde{A}_{22}$ 是 **赫尔维茨稳定（Hurwitz）** 的，则称 $(A, C)$ 是 **可检测的（Detectable）**。
> - **观测器存在性定理**：系统 $\begin{bmatrix} A & B \\ C & D \end{bmatrix}$ 存在渐近收敛观测器，**当且仅当** $(A, C)$ 是 **可检测的**！

记住这条黄金逻辑链：

$$
\text{能观（Observable）} \;\Longrightarrow\; \text{可检测（Detectable）} \;\Longleftrightarrow\; \text{存在收敛观测器}
$$

- **回头再看第 4.3 节的双水箱**：虽然只测水位差 $y = x_2 - x_1$ 导致“总水位之和” $\tilde{x}_2 = x_1 + x_2$ 不可观，但由于水箱在不断漏水（$\dot{\tilde{x}}_2 = -a \tilde{x}_2,\; -a < 0$），$\widetilde{A}_{22} = [-a]$ 是赫尔维茨稳定的！所以双水箱**虽然不可观，但它是可检测的**——观测器依然能渐近收敛（只是在看不见的方向上，你没法人为加快它的收敛速度，只能干等它按 $e^{-at}$ 自己慢慢漏干）。

### 8.3 PBH 判据（Popov–Belevitch–Hautus Test）

手动算卡尔曼分解变换矩阵 $T$ 很麻烦，有没有不换坐标就能直接判定“哪个特征值模态看得见、哪个看不见”的绝招？有！就是 **PBH 判据（PBH Test）**。

> [!note] 定理：PBH 能观性与可检测性判据
> 1. **PBH 能观性判据**：$(A, C)$ 能观 $\iff$ 对**所有**复数 $\lambda \in \mathbb{C}$（实际只需检验 $A$ 的每一个特征值 $\lambda$），均有：
>    $$
>    \mathrm{rank}\begin{bmatrix} A - \lambda I \\ C \end{bmatrix} = n
>    $$
> 2. **PBH 可检测性判据**：$(A, C)$ 可检测（即 $\widetilde{A}_{22}$ Hurwitz） $\iff$ 对所有**不稳定区域特征值** $\mathrm{Re}(\lambda) \ge 0$（课件 Slide 20 记作 $\lambda \in \mathbb{C}^+$），均有：
>    $$
>    \mathrm{rank}\begin{bmatrix} A - \lambda I \\ C \end{bmatrix} = n
>    $$

**一步不跳的直觉证明（为什么盯住特征向量就够了？）**：
假设矩阵 $\begin{bmatrix} A - \lambda I \\ C \end{bmatrix}$ 在某个 $\lambda$ 处不满秩（秩 $< n$），那么就存在一个**非零向量** $v \neq 0$ 在它的零空间里：

$$
\begin{bmatrix} A - \lambda I \\ C \end{bmatrix} v = \begin{bmatrix} 0 \\ 0 \end{bmatrix} \iff \begin{cases} Av = \lambda v & (v \text{ 是 } A \text{ 的特征向量}) \\ Cv = 0 & (\text{传感器对 } v \text{ 读数为零}) \end{cases}
$$

现在令初始状态 $x_0 = v \neq 0$！由于 $v$ 是特征向量，状态轨迹永远停留在 $v$ 这条直线上缩放：$x(t) = e^{At}v = e^{\lambda t} v$。于是输出为：

$$
y(t) = C x(t) = e^{\lambda t} \underbrace{C v}_{=0} \equiv 0, \qquad \forall t \ge 0
$$

这意味着：**传感器对这个特征模态 $\lambda$ 彻底失明**！
- 如果所有模态都看得见（所有 $\lambda$ 都满秩）$\implies$ **能观**；
- 如果允许“自己会衰减的稳定模态（$\mathrm{Re}(\lambda) < 0$）”失明，只要求所有**会发散或永不衰减的不稳定模态**看得见 $\implies$ **可检测**！

> [!example] 例题 3：用 PBH 判据秒辨“不可观但可检测” vs “不可检测”
> 设 $A = \begin{bmatrix} -2 & 0 \\ 0 & 1 \end{bmatrix}$（特征值 $\lambda_1 = -2$ 稳定，$\lambda_2 = +1$ 不稳定）。
>
> - **方案 A**：传感器 $C = \begin{bmatrix} 1 & 0 \end{bmatrix}$（只测 $x_1$）
>   - 检 $\lambda_1 = -2$：$\begin{bmatrix} A + 2I \\ C \end{bmatrix} = \begin{bmatrix} 0 & 0 \\ 0 & 3 \\ 1 & 0 \end{bmatrix}$，秩为 $2$ ✓（稳定模态看得见）
>   - 检 $\lambda_2 = +1$：$\begin{bmatrix} A - I \\ C \end{bmatrix} = \begin{bmatrix} -3 & 0 \\ 0 & 0 \\ 1 & 0 \end{bmatrix}$，第 2 列全零，秩为 $1 < 2$ ✗（**不稳定模态看不见！**）
>   - **结论**：既不可观，也**不可检测** $\implies$ 造不出收敛观测器（$x_2$ 按 $e^{+t}$ 爆炸时传感器毫无察觉）。
>
> - **方案 B**：传感器 $C = \begin{bmatrix} 0 & 1 \end{bmatrix}$（只测 $x_2$）
>   - 检 $\lambda_1 = -2$：$\begin{bmatrix} 0 & 0 \\ 0 & 3 \\ 0 & 1 \end{bmatrix}$，第 1 列全零，秩为 $1 < 2$ ✗（稳定模态看不见）
>   - 检 $\lambda_2 = +1$：$\begin{bmatrix} -3 & 0 \\ 0 & 0 \\ 0 & 1 \end{bmatrix}$，秩为 $2$ ✓（**不稳定模态看得见！**）
>   - **结论**：虽然不可观，但**可检测** $\implies$ 可以造出收敛观测器！

### 8.4 期末必背：能观性四大核心结论与课件 Slide 20 辨析

课件 Slide 20（PDF 第 22 页）列出了“Observability wrap up”定理：
1. $(A, C)$ 是 **能观的（Observable）**；
2. 通过适当选择矩阵 $L$，矩阵 $A + LC$ 的特征值可以**任意配置（Freely Assigned）**；
3. $(A^*, C^*)$ 是 **能控的（Controllable）**；
4. 矩阵 $\widetilde{A}_{22}$ 赫尔维茨稳定 $\iff \mathrm{rank}\begin{bmatrix} A - \lambda I \\ C \end{bmatrix} = n$ 对所有 $\lambda \in \mathbb{C}^+$ 成立。

> [!warning] 考试审题避坑：第 1–3 条 vs 第 4 条
> 仔细看课件 Slide 20 的措辞：**第 1、2、3 条彼此严格等价（都是“完全能观”）**；而 **第 4 条写的是“可检测性（Detectability）”的充要条件**（只检查右半平面 $\lambda \in \mathbb{C}^+$，且更严谨地说包含虚轴 $\mathrm{Re}(\lambda) \ge 0$）。如果要让第 4 条与前 3 条严格等价（完全能观），需要把条件改成“对所有 $\lambda \in \mathbb{C}$ 均满秩”！
> - **能观** $\implies$ 能把观测器极点配置到复平面**任意**你想要的位置（决定收敛有多快）；
> - **仅可检测** $\implies$ 只能保证观测器极点全部在左半平面（收敛），但不可观模态的极点卡死在 $\widetilde{A}_{22}$ 的特征值上挪不动。

---

## 9. 状态观测器（Observers）：从一般结构到龙伯格观测器

搞清楚了“什么时候能猜出来”，现在正式进入造机器的环节：**怎么写出一个动力学方程，让它的输出 $\hat{x}(t)$ 自动追上真实状态 $x(t)$？**（对应课件 Slide 21–27）

### 9.1 问题定义与误差动力学（课件 Slide 22）

给定真实被控对象（初始状态 $x_0$ **未知**）：

$$
\dot{x}(t) = A x(t) + B u(t), \qquad x(0) = x_0, \qquad y(t) = C x(t) + D u(t)
$$

我们要设计一个**观测器**——它自己也是一个动力学系统：
- **输入**：我们已知的两个实时信号 $u(t)$ 和 $y(t)$；
- **输出**：状态估计值 $\hat{x}(t)$；
- **核心目标**：定义 **估计误差（Estimation Error）** 为
  $$
  e(t) := x(t) - \hat{x}(t)
  $$
  要求无论真实初值 $x(0)$ 是多少、观测器随便胡乱猜的初值 $w(0)$ 是多少、控制输入 $u(t)$ 怎么折腾，误差必须渐近归零：
  $$
  \lim_{t \to \infty} e(t) = \lim_{t \to \infty} \big(x(t) - \hat{x}(t)\big) = 0
  $$

**怎么做到“对任意 $x(0), w(0), u(t)$ 都收敛”？**
算误差的变化率 $\dot{e}(t) = \dot{x}(t) - \dot{\hat{x}}(t)$。如果我们能巧妙选择观测器的参数，让 $\dot{e}(t)$ 的右边**把所有 $x(t), \hat{x}(t), u(t)$ 全部抵消干净**，只剩下纯粹的自治方程：

$$
\dot{e}(t) = \mathcal{A} e(t), \qquad \text{且 } \mathcal{A} \text{ 是赫尔维茨稳定的！}
$$

那么误差解就是 $e(t) = e^{\mathcal{A} t} e(0) \xrightarrow{t\to\infty} 0$——**不管系统往哪跑、不管最初猜偏了多远，误差都会按指数速率自动归零！**

### 9.2 从一般六矩阵结构到标准全维观测器（课件 Slide 24–26）

最一般地，假设观测器是一个与原系统同维（$\dim w = n$）的内部稳定线性系统，有六个待定矩阵 $(M, N, P, Q, R, S)$：

$$
\begin{aligned}
\dot{w}(t) &= M w(t) + N y(t) + P u(t), \qquad w(0) = w_0 \\
\hat{x}(t) &= Q w(t) + R y(t) + S u(t)
\end{aligned}
$$

在实际工程与全维观测器设计中，直接取最自然的标准情形：**$Q = I,\; R = 0,\; S = 0$**（即直接让观测器的内部状态 $w$ 就是我们的估计值 $\hat{x}$）。此时观测器简化为：

$$
\dot{\hat{x}}(t) = M \hat{x}(t) + N y(t) + P u(t)
$$

**一步不跳地推导误差动力学 $\dot{e} = \dot{x} - \dot{\hat{x}}$**：
1. 代入 $\dot{x}$ 和 $\dot{\hat{x}}$：
   $$
   \dot{e} = \dot{x} - \dot{\hat{x}} = \big(Ax + Bu\big) - \big(M\hat{x} + Ny + Pu\big)
   $$
2. 代入传感器方程 $y = Cx + Du$：
   $$
   \begin{aligned}
   \dot{e} &= Ax + Bu - M\hat{x} - N(Cx + Du) - Pu \\
           &= (A - NC) x - M\hat{x} + (B - ND - P) u
   \end{aligned}
   $$
3. 利用 $e = x - \hat{x} \implies x = e + \hat{x}$，把 $x$ 替换掉：
   $$
   \begin{aligned}
   \dot{e} &= (A - NC)(e + \hat{x}) - M\hat{x} + (B - ND - P) u \\
           &= (A - NC) e + \underbrace{\big(A - NC - M\big)}_{\text{必须}=0} \hat{x} + \underbrace{\big(B - ND - P\big)}_{\text{必须}=0} u
   \end{aligned}
   $$
4. 为了让 $\dot{e}$ **彻底独立于 $\hat{x}$ 和 $u$**，必须强行令两个括号恒等于零矩阵！立刻解出 $M$ 和 $P$：

$$
M = A - NC, \qquad P = B - ND
$$

此时误差动力学干净利落地退化为：

$$
\dot{e}(t) = (A - NC) e(t)
$$

> [!info]- 📎 补充：一般六矩阵 $(M,N,P,Q,R,S)$ 的完整推导与课件 Slide 25 勘误
> 若保留全部六个矩阵，直接计算 $\dot{x} - \dot{\hat{x}} = Ax + Bu - Q(Mw + Ny + Pu) - R(C\dot{x} + D\dot{u}) - S\dot{u}$：
> 1. 代入 $\dot{x} = Ax + Bu$ 得 $-R\dot{y} = -RCAx - RCBu - RD\dot{u}$；
> 2. 为消去输入导数 $\dot{u}$，必须令 $S = -RD$，此时误差为 $e = x - \hat{x} = (I - RC)x - Qw$；
> 3. 再代入 $y = Cx + Du$ 得：
>    $$
>    \dot{e} = (A - RCA - QNC)x - QM w + (B - RCB - QND - QP)u
>    $$
>    要使其化为 $\dot{e} = \mathcal{A}e = \mathcal{A}(I-RC)x - \mathcal{A}Qw$，需要满足 $\mathcal{A}(I-RC) = A - RCA - QNC$、$QM = \mathcal{A}Q$ 与 $QP = B - RCB - QND$。
>
> **⚠️ 课件 Slide 25（PDF 第 28 页）勘误**：原始幻灯片中将 $-R\dot{y}$ 产生的两项误写成了正号（`+RCA`、`+RCB`），且将 $\mathcal{C}$ 重复印成了 $\mathcal{A}$。实际考试与工程一律以 $Q=I, R=0, S=0$（Slide 26–27）为准，但了解上述推导可以彻底打消你的疑惑。

### 9.3 龙伯格观测器（Luenberger Observer）与“预测–校正”直觉（课件 Slide 27）

在上面的标准公式中，做一次简单的换元记号：令 **$N = -L$**，于是：

$$
M = A + LC, \qquad P = B + LD
$$

代入得到本讲最核心的方程——**龙伯格观测器（Luenberger Observer）**：

$$
\dot{\hat{x}}(t) = (A + LC)\hat{x}(t) - L y(t) + (B + LD) u(t)
$$

对应的误差方程为：

$$
\dot{e}(t) = (A + LC) e(t)
$$

**最灵魂的一步：重新合并同类项，看透它的物理本质！**

$$
\dot{\hat{x}}(t) = \underbrace{A\hat{x}(t) + B u(t)}_{\text{① 模型预测（Propagate Estimate）}} + \underbrace{L \Big(\underbrace{C\hat{x}(t) + D u(t)}_{\text{预测输出 } \hat{y}(t)} - y(t)\Big)}_{\text{② 测量校正（Correction）}}
$$

这简直是控制论与机器人估计（包括后续的卡尔曼滤波）里**最通用的第一性原理框架——“预测–校正（Predict–Correct）”**：

| 模块 | 数学表达式 | 大白话物理意义 |
| :--- | :--- | :--- |
| **① 模型预测** | $A\hat{x} + Bu$ | 在电脑里把机器人物理模型原样跑一遍（纯开环仿真） |
| **输出预测** | $\hat{y} = C\hat{x} + Du$ | 如果我当前的猜测 $\hat{x}$ 是对的，那传感器**理应**读到多少？ |
| **新息 / 残差（Innovation）** | $\hat{y} - y$ | “我猜的读数”减去“真实传感器读数”之间的**意外偏差** |
| **② 测量校正** | $L(\hat{y} - y)$ | 用增益矩阵 $L$ 把这个偏差按比例“拉回”到状态估计 $\hat{x}$ 上 |

**直觉验证**：如果只跑纯开环仿真（$L=0$），一旦初始猜测 $\hat{x}(0) \neq x(0)$，且原系统 $A$ 不稳定或很慢，误差 $\dot{e}=Ae$ 永远消不掉甚至发散！而加上反馈校正项 $L(\hat{y}-y)$ 后，**观测器自己就变成了一个闭环反馈系统**：只要 $\hat{y} \neq y$，校正项就持续用力把 $\hat{x}$ 往真实 $x$ 的方向拽；一旦追平（$\hat{x}=x \implies \hat{y}=y$），校正项自动归零，观测器顺滑地跟着真实系统一起演进！

```mermaid
flowchart LR
    u(("已知输入 u")) --> Plant["真实被控对象 Plant<br/>x_dot = Ax + Bu<br/>y = Cx + Du"]
    u --> B_obs["输入矩阵 B"]
    u --> D_obs["直通矩阵 D"]
    Plant -->|"真实测量 y"| Diff(("残差计算<br/>y_hat - y"))
    subgraph Observer["龙伯格观测器 Luenberger Observer"]
        direction LR
        B_obs --> SumX(("状态导数求和"))
        A_obs["系统矩阵 A"] --> SumX
        L_gain["观测器增益 L"] --> SumX
        SumX -->|"x_hat_dot"| Int["积分器 1/s"]
        Int -->|"状态估计 x_hat"| OutX(("输出 x_hat"))
        Int --> A_obs
        Int --> C_obs["输出矩阵 C"]
        C_obs --> SumY(("预测输出 y_hat"))
        D_obs --> SumY
        SumY -->|"y_hat"| Diff
        Diff -->|"新息 y_hat - y"| L_gain
    end
```

> [!danger] 🚨 超级高能预警：第 9 讲（$+L$）与第 10 讲（$-K$）的正负号约定差异！
> 在现代控制教材和本课程的前后两讲之间，龙伯格观测器存在**两种完全合法、但符号刚好相反**的写法！**写错一个负号，观测器就会瞬间发散爆炸！**
>
> | 记号体系 | 观测器方程 | 误差动力学矩阵 | 本课程出现位置 |
> | :--- | :--- | :--- | :--- |
> | **$+L$ 约定**（D&P 教材 / MATLAB `place`） | $\dot{\hat{x}} = A\hat{x} + Bu + L(\hat{y} - y)$ | $\dot{e} = (A + LC) e$ | **本讲（Lecture 9）** |
> | **$-K$ 约定**（大多数中文教材 / Chen） | $\dot{\hat{x}} = A\hat{x} + Bu + K(y - \hat{y})$ | $\dot{e} = (A - KC) e$ | **下一讲 [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/)** |
>
> **万能换算公式**：两套体系描述的是**完全同一个观测器**，只是参数互为相反数：
> $$
> K = -L \qquad \Longleftrightarrow \qquad L = -K
> $$
> **考场自检口诀**：算完数值后，永远把 $\dot{e} = \dot{x} - \dot{\hat{x}}$ 顺手验算一遍！记住：如果写的是 $+L(\hat{y}-y)$，因为 $\hat{y}-y = C(\hat{x}-x) = -Ce$，相减后 $\dot{e} = \dot{x}-\dot{\hat{x}} = Ae - L(-Ce) = (A+LC)e$！只要记住 **“减号配减号变成加号”**，永远不会错！

---

## 10. 如何设计观测器增益 $L$：极点配置与 LMI 方法

有了龙伯格观测器 $\dot{e} = (A + LC) e$，剩下的唯一任务就是：**挑一个增益矩阵 $L \in \mathbb{R}^{n \times p}$，让 $A + LC$ 赫尔维茨稳定（而且收敛得够快）！**
本讲介绍两种主流方法：**极点配置（Pole Placement）**（手算/考试首选）和 **LMI 凸优化设计**（课件 Slide 28，现代鲁棒控制首选）。

### 10.1 方法一：极点配置（Pole Placement）手算五步法

由第 5 节的 **对偶原理**，$A + LC$ 与 $(A+LC)^\top = A^\top + C^\top L^\top$ 拥有完全相同的特征值。因此只要 $(A, C)$ 能观，对于任意给定的 $n$ 个期望极点 $p_1, \dots, p_n$（复极点需共轭成对，实部均 $<0$），总能找到唯一的（单输出时）或一族（多输出时）增益矩阵 $L$ 精确实现它们！

**手算五步法（$n \le 3$ 考试通杀）**：
1. 设 $L$ 的未知元素（例如 $n=2, p=1$ 时设 $L = \begin{bmatrix} l_1 \\ l_2 \end{bmatrix}$）。
2. 写出闭环误差矩阵 $A + LC$（**务必先确认题目用的是 $A+LC$ 还是 $A-KC$！**）。
3. 算出特征多项式 $\det\big(\lambda I - (A + LC)\big)$ 并按 $\lambda$ 的降幂展开。
4. 根据期望极点写出目标特征多项式 $p_{\text{des}}(\lambda) = (\lambda - p_1)(\lambda - p_2)\cdots(\lambda - p_n)$。
5. 令两个多项式的同次幂系数一一相等，解线性方程组得到 $L$。

> [!example] 例题 4：一步不跳手算机器人小车的龙伯格观测器增益 $L$
> 考虑一辆在无摩擦直线轨道上的机器人小车（连续时间双积分器模型）：状态 $x_1 = p$（位置），$x_2 = v$（速度），推力输入 $u$（质量 $m=1$），传感器只测位置 $y = x_1$：
> $$
> A = \begin{bmatrix} 0 & 1 \\ 0 & 0 \end{bmatrix}, \qquad B = \begin{bmatrix} 0 \\ 1 \end{bmatrix}, \qquad C = \begin{bmatrix} 1 & 0 \end{bmatrix}, \qquad D = 0
> $$
> **设计任务**：用本讲 $+L$ 约定设计龙伯格观测器，将误差极点配置在 $\lambda_1 = -4,\; \lambda_2 = -5$。
>
> **Step 1：先验能观性**
> $$
> \mathcal{O} = \begin{bmatrix} C \\ CA \end{bmatrix} = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix}, \qquad \mathrm{rank}(\mathcal{O}) = 2 = n \quad (\text{能观，可任意配置极点！})
> $$
>
> **Step 2：设 $L = \begin{bmatrix} l_1 \\ l_2 \end{bmatrix}$，计算 $A + LC$**
> $$
> A + LC = \begin{bmatrix} 0 & 1 \\ 0 & 0 \end{bmatrix} + \begin{bmatrix} l_1 \\ l_2 \end{bmatrix} \begin{bmatrix} 1 & 0 \end{bmatrix} = \begin{bmatrix} l_1 & 1 \\ l_2 & 0 \end{bmatrix}
> $$
>
> **Step 3：计算特征多项式**
> $$
> \det\big(\lambda I - (A + LC)\big) = \det\begin{bmatrix} \lambda - l_1 & -1 \\ -l_2 & \lambda \end{bmatrix} = \lambda(\lambda - l_1) - (-1)(-l_2) = \lambda^2 - l_1 \lambda - l_2
> $$
>
> **Step 4：写出目标特征多项式**
> $$
> p_{\text{des}}(\lambda) = (\lambda + 4)(\lambda + 5) = \lambda^2 + 9\lambda + 20
> $$
>
> **Step 5：系数对比求解**
> $$
> \begin{cases} -l_1 = 9 \\ -l_2 = 20 \end{cases} \implies L = \begin{bmatrix} -9 \\ -20 \end{bmatrix}
> $$
>
> **Step 6：代回检验 & 物理直觉验算**
> - 代回 $A+LC = \begin{bmatrix} -9 & 1 \\ -20 & 0 \end{bmatrix}$：迹 $= -9 = (-4)+(-5)$ ✓，行列式 $= 20 = (-4)(-5)$ ✓！
> - 展开观测器实际方程：
>   $$
>   \dot{\hat{x}}_1 = \hat{x}_2 - 9(\hat{x}_1 - y) = \hat{x}_2 + 9(y - \hat{x}_1), \qquad \dot{\hat{x}}_2 = u - 20(\hat{x}_1 - y) = u + 20(y - \hat{x}_1)
>   $$
>   你看！当真实位置 $y$ 比估计位置 $\hat{x}_1$ 靠前时（$y - \hat{x}_1 > 0$），位置估计和速度估计都会受到一个**正向拉力**往前追！这也直观解释了为什么在 $+L(\hat{y}-y)$ 约定下 $L$ 是负的，而换到下一讲 [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/) 的 $+K(y-\hat{y})$ 约定时，$K = -L = \begin{bmatrix} 9 \\ 20 \end{bmatrix}$ 刚好是正的！

> [!tip] 衔接下一讲（Lecture 10 例 1 预热）
> 在 [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/) 中，还会遇到经典例题 $A = \begin{bmatrix} 1 & 3 \\ 2 & -2 \end{bmatrix},\; C = \begin{bmatrix} 1 & -1 \end{bmatrix}$，期望极点 $-10, -12$。你可以现在试着用上面的五步法练手：
> - 本讲 $A+LC$ 约定算出：$L = \begin{bmatrix} -53 \\ -32 \end{bmatrix}$；
> - 下一讲 $A-KC$ 约定算出：$K = -L = \begin{bmatrix} 53 \\ 32 \end{bmatrix}$。

### 10.2 方法二：LMI 凸优化设计（课件 Slide 28）

当状态维度很高（如 12 自由度四足机器人），或者我们还想同时兼顾抗噪声、限幅、衰减速率、模型不确定性时，传统极点配置会变得数值极其敏感。现代控制理论的标准解法是把稳定条件写成 **线性矩阵不等式（Linear Matrix Inequality, LMI）**，交给凸优化求解器（如 CVX / MOSEK）一键求全局最优解。

> [!info]- 🔧 前置知识速补：正定/负定矩阵与李雅普诺夫稳定判据
> - **正定矩阵（Positive Definite）** $P \succ 0$：对称矩阵 $P = P^\top$ 满足对任意非零向量 $x \neq 0$ 都有 $x^\top P x > 0$（等价于 $P$ 的所有特征值 $>0$）。可以把它想象成高维空间里的“开口向上的碗”——能量函数 $V(x) = x^\top P x > 0$。
> - **负定矩阵（Negative Definite）** $M \prec 0$：等价于 $-M \succ 0$（所有特征值 $<0$）。
> - **李雅普诺夫定理**：系统 $\dot{x} = \mathcal{A}x$ 赫尔维茨稳定，**当且仅当**存在对称正定矩阵 $P \succ 0$，使得能量一直在减少：
>   $$
>   \dot{V}(x) = \dot{x}^\top P x + x^\top P \dot{x} = x^\top (\mathcal{A}^\top P + P \mathcal{A}) x < 0 \iff \mathcal{A}^\top P + P \mathcal{A} \prec 0
>   $$
>   （等价地，对转置系统 $\mathcal{A}P + P\mathcal{A}^\top \prec 0$ 也完全成立，因为 $\mathcal{A}$ 与 $\mathcal{A}^\top$ 特征值相同。）

**1. 先回顾状态反馈 LMI（找 $K$ 使 $A + BK$ 稳定）**：
由李雅普诺夫定理，存在 $P \succ 0$ 使得：

$$
(A + BK) P + P (A + BK)^\top \prec 0 \iff AP + PA^\top + B(KP) + (KP)^\top B^\top \prec 0
$$

这里未知数 $K$ 和 $P$ 乘在了一起（双线性，非凸！）。神来一笔的 **变量替换**：定义辅助矩阵 $Z := KP$！瞬间变成关于 $(P, Z)$ 的标准线性矩阵不等式：

$$
P \succ 0, \qquad AP + PA^\top + BZ + Z^\top B^\top \prec 0, \qquad \text{解完后恢复 } K = Z P^{-1}
$$

**2. 观测器 LMI（找 $L$ 使 $A + LC$ 稳定）**：
由李雅普诺夫定理，直接写下 $\dot{e} = (A+LC)e$ 的能量衰减条件（能量函数 $V(e) = e^\top W e,\; W \succ 0$）：

$$
(A + LC)^\top W + W (A + LC) \prec 0 \iff A^\top W + W A + C^\top (L^\top W) + (WL) C \prec 0
$$

同样做变量替换！定义辅助矩阵 **$V := L^\top W \in \mathbb{R}^{p \times n}$**（因为 $W = W^\top$，所以 $V^\top = W L \in \mathbb{R}^{n \times p}$）。代入立得标准 LMI：

$$
W \succ 0, \qquad A^\top W + W A + C^\top V + V^\top C \prec 0, \qquad \text{解完后恢复 } L = W^{-1} V^\top
$$

**维度核验**（养成好习惯，绝不出错）：
- $A^\top W, WA \in \mathbb{R}^{n \times n}$ ✓
- $C^\top \in \mathbb{R}^{n \times p},\; V \in \mathbb{R}^{p \times n} \implies C^\top V \in \mathbb{R}^{n \times n}$ ✓
- $W^{-1} \in \mathbb{R}^{n \times n},\; V^\top \in \mathbb{R}^{n \times p} \implies W^{-1} V^\top = W^{-1}(WL) = L \in \mathbb{R}^{n \times p}$ ✓

> [!warning] 🚨 原始课件 Slide 28（PDF 第 34 页）三处印刷错误勘误！
> 翻看 PDF 第 34 页会发现教授的幻灯片上有三处小 typo，复习时务必以本笔记修正后的公式为准：
> 1. 状态反馈 LMI 末尾漏了一个转置：课件印成 `Z^T B < 0`，正确应为 **$Z^\top B^\top \prec 0$**；
> 2. 观测器 LMI 不等号方向印反了：课件印成 `> 0`，正确应为 **$\prec 0$**（要求能量导数为负定）；
> 3. 观测器增益恢复字母写串了：课件印成 `L = W^{-1} Z^T`，正确应为 **$L = W^{-1} V^\top$**（用的是辅助变量 $V$ 而非 $Z$）。

---

## 11. 分离原理（Separation Principle）：控制器与观测器为何互不打架？

前面我们把**状态反馈控制器**（增益 $F$，使 $A+BF$ 稳定）和**龙伯格观测器**（增益 $L$，使 $A+LC$ 稳定）分别造好了。
现在最令人提心吊胆的问题来了（课件 Slide 28 结尾）：
> 当我们把观测器猜出来的“带误差的” $\hat{x}(t)$ 真正接进控制器 $u(t) = F \hat{x}(t)$ 形成闭环时，**估计误差会不会被控制器放大，反过来又把观测器带偏，导致整个系统剧烈振荡甚至爆炸？**

答案是一个在控制史上堪称奇迹的定理——**分离原理（Separation Principle）**（课件 Slide 29–32）：**完全不会！它们俩的极点互不干扰，各自算各自的，合体后直接取并集！**

### 11.1 闭环系统架构图（对照课件 Slide 8 & Slide 30）

```mermaid
flowchart LR
    r(("参考输入 r")) --> Sum(("求和节点"))
    Sum -->|"控制输入 u"| Plant["被控对象 Plant<br/>x_dot = Ax + Bu<br/>y = Cx + Du"]
    Plant -->|"量测输出 y"| OutY(("输出 y"))
    subgraph DynamicController["基于观测器的动态输出反馈控制器"]
        direction TB
        Obs["龙伯格观测器 Observer<br/>x_hat_dot = (A+LC)x_hat + (B+LD)u - Ly"]
        Ctrl["状态反馈增益 F<br/>u_fb = F x_hat"]
        Obs -->|"状态估计 x_hat"| Ctrl
    end
    Sum -->|"已知 u"| Obs
    Plant -->|"传感器读数 y"| Obs
    Ctrl -->|"反馈控制 F x_hat"| Sum
```

### 11.2 分离原理定理陈述（课件 Slide 29）

> [!note] 定理：分离原理（Separation Principle）
> 给定开环系统 $\dot{x} = Ax + Bu,\; y = Cx + Du$，采用如下基于龙伯格观测器的输出反馈控制器（取参考输入 $r=0$ 考察闭环稳定性）：
> $$
> \begin{aligned}
> \dot{\hat{x}}(t) &= (A + LC + BF + LDF)\hat{x}(t) - L y(t) \\
> u(t) &= F \hat{x}(t)
> \end{aligned}
> $$
> 则组合后的 $2n$ 维闭环系统的全部特征值，**恰好等于** $A + BF$ 的特征值与 $A + LC$ 的特征值的**精确并集**：
> $$
> \sigma(\text{闭环系统}) = \sigma(A + BF) \;\cup\; \sigma(A + LC)
> $$

> [!info]- 🔧 前置知识速补：相似变换与分块三角矩阵的特征值
> 1. **相似变换不改变特征值**：对任意方阵 $\mathcal{M}$ 和任意可逆矩阵 $T$，新矩阵 $\widetilde{\mathcal{M}} = T \mathcal{M} T^{-1}$ 与原矩阵 $\mathcal{M}$ 具有**完全相同的特征值**！
>    - 证明：$\det(\lambda I - T\mathcal{M}T^{-1}) = \det\big(T(\lambda I - \mathcal{M})T^{-1}\big) = \det(T)\det(\lambda I - \mathcal{M})\det(T)^{-1} = \det(\lambda I - \mathcal{M})$。
>    - 物理意义：只是换了一组坐标系去描述同一个物理系统，系统本身的固有衰减速率（特征值）不可能因为你换尺子而改变！
> 2. **分块三角矩阵的行列式公式**：若方阵呈分块下三角（或分块上三角）形式 $\begin{bmatrix} M_{11} & \mathbf{0} \\ M_{21} & M_{22} \end{bmatrix}$，则其行列式等于主对角块行列式的乘积：
>    $$
>    \det\begin{bmatrix} \lambda I - M_{11} & \mathbf{0} \\ -M_{21} & \lambda I - M_{22} \end{bmatrix} = \det(\lambda I - M_{11}) \cdot \det(\lambda I - M_{22})
>    $$
>    因此它的全部特征值就是 $M_{11}$ 和 $M_{22}$ 各自特征值的并集！

### 11.3 一步不跳的完整数学证明（课件 Slide 31–32）

**第一步：写出被控对象在 $u = F\hat{x}$ 下的方程**

$$
\dot{x} = A x + B u = A x + BF \hat{x}
$$

**第二步：把 $y = Cx + Du$ 和 $u = F\hat{x}$ 代入龙伯格观测器**

$$
\begin{aligned}
\dot{\hat{x}} &= (A + LC)\hat{x} - L y + (B + LD) u \\
              &= (A + LC)\hat{x} - L(Cx + D F\hat{x}) + (B + LD) F\hat{x} \\
              &= (A + LC)\hat{x} - LC x \cancel{- LDF\hat{x}} + BF\hat{x} \cancel{+ LDF\hat{x}} \\
              &= -LC x + (A + LC + BF)\hat{x}
\end{aligned}
$$

> [!tip] 顺手解开一个课件疑惑（Slide 29 vs Slide 31）
> Slide 29 定理陈述里写成 $(A+LC+BF+LDF)\hat{x} - Ly$，这是因为**还没把 $y = Cx + DF\hat{x}$ 展开代入**；一旦代入后，$-LDF\hat{x}$ 与 $+LDF\hat{x}$ 刚好完美抵消，化简成 Slide 31 里的 $-LCx + (A+LC+BF)\hat{x}$！

**第三步：将两个 $n$ 维方程堆叠成一个 $2n$ 维增广闭环系统**

$$
\begin{bmatrix} \dot{x} \\ \dot{\hat{x}} \end{bmatrix} = \underbrace{\begin{bmatrix} A & BF \\ -LC & A + LC + BF \end{bmatrix}}_{=: \mathcal{M}} \begin{bmatrix} x \\ \hat{x} \end{bmatrix}
$$

现在这个矩阵 $\mathcal{M}$ 四个块全非零，看起来 $x$ 和 $\hat{x}$ 严重耦合在一起。怎么把它解耦？——**换坐标系！**

**第四步：构造坐标变换 $T$（从 $(x, \hat{x})$ 换到 $(e, \hat{x})$）**
取课件 Slide 32 的变换矩阵：

$$
T = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix}, \qquad T^{-1} = \begin{bmatrix} I & I \\ 0 & I \end{bmatrix}
$$

- **验算逆矩阵**：$T T^{-1} = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix}\begin{bmatrix} I & I \\ 0 & I \end{bmatrix} = \begin{bmatrix} I & I - I \\ 0 & I \end{bmatrix} = \begin{bmatrix} I & 0 \\ 0 & I \end{bmatrix}$ ✓。
- **物理意义**：看看 $T$ 作用在状态向量上变成了什么：
  $$
  T \begin{bmatrix} x \\ \hat{x} \end{bmatrix} = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix} \begin{bmatrix} x \\ \hat{x} \end{bmatrix} = \begin{bmatrix} x - \hat{x} \\ \hat{x} \end{bmatrix} = \begin{bmatrix} e \\ \hat{x} \end{bmatrix}
  $$
  也就是说，我们只是把第一组变量从“真实状态 $x$”换成了“**估计误差 $e = x - \hat{x}$**”！

**第五步：一步不跳计算相似变换 $T \mathcal{M} T^{-1}$**
先算左边乘法 $T \mathcal{M}$：

$$
T \mathcal{M} = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix} \begin{bmatrix} A & BF \\ -LC & A + LC + BF \end{bmatrix} = \begin{bmatrix} A + LC & BF - (A + LC + BF) \\ -LC & A + LC + BF \end{bmatrix} = \begin{bmatrix} A + LC & -(A + LC) \\ -LC & A + LC + BF \end{bmatrix}
$$

再乘右边的 $T^{-1}$：

$$
T \mathcal{M} T^{-1} = \begin{bmatrix} A + LC & -(A + LC) \\ -LC & A + LC + BF \end{bmatrix} \begin{bmatrix} I & I \\ 0 & I \end{bmatrix} = \begin{bmatrix} A + LC & (A + LC) - (A + LC) \\ -LC & -LC + (A + LC + BF) \end{bmatrix}
$$

化简后，右上角奇迹般地变成了 $\mathbf{0}$ 矩阵！

$$
T \mathcal{M} T^{-1} = \begin{bmatrix} A + LC & \mathbf{0} \\ -LC & A + BF \end{bmatrix}
$$

这是一个标准的**分块下三角矩阵**！由相似变换特征值不变性与分块三角矩阵性质，立刻证毕：

$$
\sigma(\mathcal{M}) = \sigma(T \mathcal{M} T^{-1}) = \sigma(A + LC) \;\cup\; \sigma(A + BF) \qquad \square
$$

> [!tip] 另一种等价坐标视角：$(x, e)$ 坐标下的分块上三角形式
> 很多教材（及直觉推导）喜欢保留真实状态 $x$，把 $(x, \hat{x})$ 换成 $(x, e)$（因为 $\hat{x} = x - e$）：
> - Plant：$\dot{x} = Ax + BF(x - e) = (A + BF)x - BF e$
> - Error：$\dot{e} = (A + LC) e$
> 写成矩阵就是**分块上三角矩阵**：
> $$
> \begin{bmatrix} \dot{x} \\ \dot{e} \end{bmatrix} = \begin{bmatrix} A + BF & -BF \\ \mathbf{0} & A + LC \end{bmatrix} \begin{bmatrix} x \\ e \end{bmatrix}
> $$
> 同样立刻看出特征值集合是 $\sigma(A + BF) \cup \sigma(A + LC)$！物理图景也更清晰：**误差 $e$ 按自己的规律 $(A+LC)$ 独立归零；真实状态 $x$ 只受逐渐消失的扰动项 $-BFe$ 轻轻推了一下，最终完全服从控制器 $(A+BF)$ 的规律稳稳回到原点！**

### 11.4 工程黄金法则：理论允许任意配，实战必须让观测器更快！

分离原理只保证了：**只要 $A+BF$ 和 $A+LC$ 各自稳定，闭环就一定稳定**。但这绝不代表你可以把观测器极点随便乱放！
- **实战准则**：通常把观测器极点配置在**比控制器极点往左 3～10 倍**的位置（即观测器收敛速度快 $3\sim 10$ 倍）。
  - *为什么不能太慢？* 如果观测器慢吞吞的，控制器一直在拿“过期的假状态”做决策，虽然最终会稳定，但瞬态过程会出现巨大的超调和晃动（就像延时的远程开车）。
  - *为什么也不能无限快（比如把极点推到 $-10000$）？* 极点越靠左，增益 $L$ 的数值越大，真实传感器里的**高频测量噪声**会被 $L(\hat{y}-y)$ 疯狂放大！所以工程上要在“收敛快”与“抗噪声”之间折中——而这正是下一讲 [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/) 引入**概率估计与卡尔曼滤波器（Kalman Filter）**的直接动机！

> [!example] 延续例题 4：小车的分离原理实战配置
> 在例题 4 的小车（$A=\begin{bmatrix}0&1\\0&0\end{bmatrix}, B=\begin{bmatrix}0\\1\end{bmatrix}, C=\begin{bmatrix}1&0\end{bmatrix}$）中：
> - 我们把**控制器** $u = F\hat{x}$ 的极点配在 $-1, -2$（求解 $\det(\lambda I - (A+BF)) = \lambda^2 - f_2 \lambda - f_1 = \lambda^2 + 3\lambda + 2 \implies F = \begin{bmatrix} -2 & -3 \end{bmatrix}$）；
> - 把**观测器**的极点配在 $-4, -5$（比控制器快 $2.5\sim 4$ 倍，已求得 $L = \begin{bmatrix} -9 \\ -20 \end{bmatrix}$）。
> - 由分离原理，这台 4 维闭环系统的全部极点精确落在 $\{-1, -2, -4, -5\}$，既稳定又顺滑！

---

## 12. 期末速查宝典与零基础自测

### 12.1 能观性 / 可检测性判据全家桶速查表

| 判据名称 | 核心公式 / 条件 | 适用范围 | 优缺点与考试定位 |
| :--- | :--- | :--- | :--- |
| **能观性矩阵秩判据** | $\mathrm{rank}\begin{bmatrix} C \\ CA \\ \vdots \\ CA^{n-1} \end{bmatrix} = n$ | 任意 LTI 系统 | **手算最常用！** 简单直接，但不区分“可检测”与“不可检测” |
| **对偶判据** | $(A^\top, C^\top)$ 能控 | 任意 LTI 系统 | 理论复用神器，直接调用能控性算法和极点配置工具 |
| **PBH 判据** | $\mathrm{rank}\begin{bmatrix} A-\lambda I \\ C \end{bmatrix} = n$ | 全 $\lambda\in\mathbb{C}$ 判能观；仅 $\mathrm{Re}(\lambda)\ge 0$ 判可检测 | **查可检测性首选！** 还能精准定位哪一个特征模态看不见 |
| **格拉姆矩阵判据** | $Y = \int_0^\infty e^{A^\top t}C^\top C e^{At}dt \succ 0$，满足 $A^\top Y + YA + C^\top C = 0$ | 要求 $A$ 赫尔维茨稳定 | **定量评估神器！** 特征值 $\lambda_i$ 越大、椭球半轴 $1/\sqrt{\lambda_i}$ 越短，越容易观测 |
| **卡尔曼分解** | $TAT^{-1}=\begin{bmatrix}\widetilde{A}_{11}&0\\\widetilde{A}_{21}&\widetilde{A}_{22}\end{bmatrix},\; CT^{-1}=\begin{bmatrix}\widetilde{C}_1 & 0\end{bmatrix}$ | 任意 LTI 系统 | **结构洞察最深刻！** $\widetilde{A}_{22}$ 为空 $\iff$ 能观；$\widetilde{A}_{22}$ Hurwitz $\iff$ 可检测 |

### 12.2 核心公式速查表

| 模块 | 必背公式 |
| :--- | :--- |
| **无输入输出解** | $y(t) = C e^{At} x_0,\quad t \ge 0$ |
| **能观性矩阵** | $\mathcal{O} = \begin{bmatrix} C^\top & (CA)^\top & \cdots & (CA^{n-1})^\top \end{bmatrix}^\top \in \mathbb{R}^{np \times n}$ |
| **能观性格拉姆 & 李雅普诺夫方程** | $Y = \Psi_o^* \Psi_o = \int_0^\infty e^{A^\top t} C^\top C e^{At} dt,\qquad A^\top Y + YA + C^\top C = 0$ |
| **能观椭球** | $\mathcal{E}_o = \{ x : x^* Y x \le 1 \}$，半轴长度 $1/\sqrt{\lambda_i(Y)}$ |
| **龙伯格观测器（本讲 $+L$ 约定）** | $\dot{\hat{x}} = A\hat{x} + Bu + L(\hat{y} - y),\quad \hat{y}=C\hat{x}+Du,\quad \dot{e} = (A + LC)e$ |
| **龙伯格观测器（第 10 讲 $-K$ 约定）** | $\dot{\hat{x}} = A\hat{x} + Bu + K(y - \hat{y}),\quad \dot{e} = (A - KC)e \quad (K = -L)$ |
| **观测器 LMI 设计** | $W \succ 0,\quad A^\top W + WA + C^\top V + V^\top C \prec 0,\quad L = W^{-1} V^\top$ |
| **分离原理相似变换** | $T = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix} \implies T \begin{bmatrix} A & BF \\ -LC & A+LC+BF \end{bmatrix} T^{-1} = \begin{bmatrix} A+LC & 0 \\ -LC & A+BF \end{bmatrix}$ |

### 12.3 高频易错点与原始课件勘误汇总

> [!warning] 考前必看 6 大防踩坑清单
> 1. **正负号杀手**：做题前先盯紧观测器写的是 $+L(\hat{y}-y)$（误差阵 $A+LC$）还是 $+K(y-\hat{y})$（误差阵 $A-KC$），二者差一个负号 $K=-L$！
> 2. **能观 vs 可检测**：观测器存在的充要条件是**可检测（Detectable）**，而不是能观！能观保证“极点可任意配置”，可检测只保证“存在稳定观测器”。
> 3. **椭球半轴大小反转**：$\lambda_i(Y)$ 越**大** $\implies$ 半轴 $1/\sqrt{\lambda_i}$ 越**短** $\implies$ 越**容易**观测（千万别把短轴当成难观测！）。
> 4. **变换后的坐标别写错**：课件 Slide 32 用 $T = \begin{bmatrix} I & -I \\ 0 & I \end{bmatrix}$ 变换得到的是 **$(e, \hat{x})$** 坐标下的**分块下三角**矩阵，而不是 $(x, e)$！
> 5. **课件 4 处印刷勘误**：
>    - Slide 15（PDF p.17）：`range(C_CA) = R^n` 应为 $\mathrm{range}(\mathcal{C}_{CA}^\top) = \mathbb{R}^n$ 或 $\mathrm{null}(\mathcal{C}_{CA}) = \{0\}$；
>    - Slide 20（PDF p.22）：定理第 4 条（$\lambda \in \mathbb{C}^+$）实际是**可检测性**条件，而非完全能观性；
>    - Slide 25（PDF p.28）：一般观测器展开中 `+RCA, +RCB` 应为 `-RCA, -RCB`；
>    - Slide 28（PDF p.34）：状态反馈 LMI 漏了 $B^\top$，观测器 LMI 应为 $\prec 0$ 且 $L = W^{-1}V^\top$。
> 6. **观测器极点速度原则**：分离原理虽允许任意配置，但工程上必须让观测器极点比控制器极点快 $3\sim 10$ 倍，同时不能快到把测量噪声放大失控。

---

### 12.4 零基础自测思考题

> [!faq]- Q1：如果一个系统已经算出 $\mathrm{rank}(\mathcal{O}) < n$（不可观），我能不能通过设计一个特别厉害的非线性控制律 $u(t)$ 让它变得能观？
> **不能！**
> 线性系统的能观性只取决于系统内部动力学 $A$ 和传感器测量矩阵 $C$，与输入矩阵 $B$ 及控制律 $u(t)$ 完全无关（因为 $u(t)$ 已知，可以线性叠加抵消）。想要让不可观的线性系统变得能观，唯一办法是**改变传感器配置（增加或调整 $C$ 的行）**，或者检查它是否至少满足“可检测性”。

> [!faq]- Q2：判断系统 $A = \begin{bmatrix} -3 & 0 \\ 1 & 2 \end{bmatrix},\; C = \begin{bmatrix} 1 & 0 \end{bmatrix}$ 是否能观？是否可检测？能否设计渐近收敛的观测器？
> 1. **算能观性矩阵**：$CA = \begin{bmatrix} -3 & 0 \end{bmatrix}$，所以 $\mathcal{O} = \begin{bmatrix} 1 & 0 \\ -3 & 0 \end{bmatrix}$，$\mathrm{rank}(\mathcal{O}) = 1 < 2 \implies$ **不可观**。
> 2. **用 PBH 判据查可检测性**：$A$ 是下三角矩阵，特征值一目了然为 $\lambda_1 = -3$（稳定）和 $\lambda_2 = 2$（不稳定）。
>    检验不稳定特征值 $\lambda_2 = 2$：
>    $$
>    \begin{bmatrix} A - 2I \\ C \end{bmatrix} = \begin{bmatrix} -5 & 0 \\ 1 & 0 \\ 1 & 0 \end{bmatrix}
>    $$
>    第 2 列全为零，秩为 $1 < 2$！说明**不稳定模态 $\lambda_2 = 2$ 不可观**（或者直接看出 $A, C$ 已经是卡尔曼分解形式，隐藏块 $\widetilde{A}_{22} = [2]$ 不是 Hurwitz 的！）。
> 3. **结论**：**不可检测**，因此**无法设计**出渐近收敛的观测器。

> [!faq]- Q3：在能观性格拉姆矩阵 $Y$ 的定义中，为什么要假设 $A$ 是赫尔维茨稳定的？如果 $A$ 不稳定，系统就一定不可观吗？
> - 假设 $A$ Hurwitz 只是为了保证无穷积分 $Y = \int_0^\infty e^{A^\top t} C^\top C e^{At} dt$ **收敛（有限）**，从而使 $\Psi_o: \mathbb{C}^n \to L_2[0,\infty)$ 是有界算子且能用李雅普诺夫方程 $A^\top Y + YA + C^\top C = 0$ 求解。
> - **绝对不是！** 不稳定的系统（例如倒立摆，特征值有正实部）照样可以完全能观！只需用**能观性矩阵秩判据** $\mathrm{rank}(\mathcal{O}) = n$、**PBH 判据**，或使用**有限时间格拉姆矩阵** $Y(T) = \int_0^T e^{A^\top t} C^\top C e^{At} dt$（$T<\infty$ 时不需要 $A$ 稳定）来检验即可。

> [!faq]- Q4：已知单维标量系统 $\dot{x} = 2x + u,\; y = 3x$（系统本身不稳定！），请分别用本讲 $+L$ 约定和下一讲 $-K$ 约定设计观测器，使估计误差极点位于 $\lambda = -5$。
> - **本讲 $+L$ 约定**：误差方程 $\dot{e} = (A + LC)e = (2 + 3L)e$。
>   令 $2 + 3L = -5 \implies 3L = -7 \implies L = -\dfrac{7}{3}$。
>   观测器方程：$\dot{\hat{x}} = 2\hat{x} + u - \dfrac{7}{3}(3\hat{x} - y) = -5\hat{x} + u + \dfrac{7}{3}y$。
> - **第 10 讲 $-K$ 约定**：误差方程 $\dot{e} = (A - KC)e = (2 - 3K)e$。
>   令 $2 - 3K = -5 \implies K = \dfrac{7}{3} = -L$。
>   观测器方程：$\dot{\hat{x}} = 2\hat{x} + u + \dfrac{7}{3}(y - 3\hat{x}) = -5\hat{x} + u + \dfrac{7}{3}y$。
>   两者展开后**一模一样**！

> [!faq]- Q5：既然分离原理说控制器和观测器可以分开设计，那为什么工程师不把观测器极点直接配在 $-10000$，让估计误差在 0.001 秒内归零呢？
> 原因有两点：
> 1. **噪声放大**：极点配得越靠左，观测器增益 $L$ 的绝对值就越大。真实传感器读数总是混有高频噪声 $v(t)$（$y = Cx + v$），校正项 $L(\hat{y}-y)$ 会把噪声放大 $|L|$ 倍灌进状态估计 $\hat{x}$，再通过 $u = F\hat{x}$ 传给电机，导致执行器剧烈抖动甚至烧毁！
> 2. **数值与离散化限制**：过快的时间常数会导致数字控制器的采样步长跟不上，引发数值不稳定。因此实战中常选观测器极点比控制器快 $3\sim 10$ 倍，或用下一讲的卡尔曼滤波器在“跟踪速度”与“抑制噪声”之间求数学最优解。

---

### 12.5 中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
| :--- | :--- | :--- |
| State-Space Model | 状态空间模型 | 用 $(A,B,C,D)$ 四个矩阵把系统内部演化与外部观测写成一阶微分方程的标准形式 |
| Autonomous System | 自治系统 | 没有外部控制输入 $u=0$、全靠初始状态惯性自己演化的系统 |
| State Feedback | 状态反馈 | 假设所有内部状态 $x$ 都能直接测出来，直接用 $u=Fx$（或 $Kx$）去控制 |
| Output Feedback | 输出反馈 | 只能测到局部输出 $y$，先靠观测器猜出 $\hat{x}$ 再用 $u=F\hat{x}$ 去控制 |
| Observability | 能观性 | 凭着传感器输出 $y(t)$ 能不能唯一反推出系统内部初始状态 $x_0$ 的天生属性 |
| Unobservable Point | 不可观状态点 | 从它出发却让传感器输出永远恒等于零的“隐形”初始状态 |
| Controllability | 能控性 | 靠控制输入 $u(t)$ 能不能把系统推到状态空间任意目标位置的属性 |
| Duality Principle | 对偶原理 | 把 $(A,C)$ 统统转置成 $(A^\top, C^\top)$，能观性就瞬间变成能控性的“镜像定律” |
| Observability Matrix | 能观性矩阵 | 把 $C, CA, \dots, CA^{n-1}$ 竖着叠起来的矩阵 $\mathcal{O}$，列满秩即能观 |
| Cayley–Hamilton Theorem | 凯莱-哈密顿定理 | 方阵满足自身特征多项式的定理，它解释了为什么 $\mathcal{O}$ 叠到 $n-1$ 次幂就够了 |
| Observability Operator | 能观性算子 | 把初始状态向量 $x_0$ 映射到整条输出波形 $y(t)=Ce^{At}x_0$ 的线性算子 $\Psi_o$ |
| Observability Gramian | 能观性格拉姆矩阵 | 衡量各方向初始状态能产生多少输出总能量的正定矩阵 $Y = \Psi_o^*\Psi_o$ |
| Observability Ellipsoid | 能观椭球 | 输出能量不超过 $1$ 的初始状态集合 $x^*Yx\le 1$，轴越短代表该方向越容易看清 |
| Lyapunov Equation | 李雅普诺夫方程 | 不用算无穷积分就能直接解出格拉姆矩阵 $Y$ 的线性矩阵方程 $A^\top Y + YA + C^\top C = 0$ |
| Kalman Decomposition | 卡尔曼分解 | 换一组坐标把系统一刀切成“看得见”和“完全隐形”两个独立子块的方法 |
| Detectability | 可检测性 | 允许存在看不见的隐藏状态，只要它们自己会稳定衰减就行（观测器存在的充要条件） |
| Popov–Belevitch–Hautus (PBH) Test | PBH 判据 | 逐个检查特征值处 $\begin{bmatrix}A-\lambda I \\ C\end{bmatrix}$ 是否满秩，精准定位不可观模态的判据 |
| Hurwitz Stability | 赫尔维茨稳定 | 矩阵所有特征值实部严格小于零，保证状态随时间指数衰减归零 |
| Luenberger Observer | 龙伯格观测器 | 采用“模型预测 + 增益乘残差校正”结构的经典线性状态估计器 |
| Innovation | 新息（残差） | 观测器预测输出 $\hat{y}$ 与传感器真实读数 $y$ 之间的意外偏差 |
| Pole Placement | 极点配置 | 通过解特征多项式方程挑选增益 $L$，把误差衰减极点放到指定位置的设计法 |
| Linear Matrix Inequality (LMI) | 线性矩阵不等式 | 把稳定性条件变成凸优化问题，由计算机求解观测器/控制器增益的现代方法 |
| Separation Principle | 分离原理 | 控制器 $A+BF$ 与观测器 $A+LC$ 可以独立设计，合体后闭环特征值直接取两者并集 |
