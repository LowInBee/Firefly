---
title: "Lecture 3 — 内积空间、正交性与最小二乘法"
published: 2026-09-04
description: "范数与内积空间、柯西-施瓦茨不等式、正交投影、Gram–Schmidt 正交化与最小二乘正规方程。"
tags: ["AIR5023","AIR6023","Robotics","LinearAlgebra","InnerProductSpace","LeastSquares","CUHKSZ"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 3
hideInHome: true
draft: false
---
> [!abstract] 课程导航
> [📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 2 线性代数 I](/posts/air5023/02-linear-algebra-i/) | 下一讲：[Lecture 4 矩阵分解、谱分解与 SVD](/posts/air5023/04-matrix-decomposition-svd/)

# Lecture 3 — 内积空间、正交性与最小二乘法（Inner Product Spaces, Orthogonality and Least Squares）

> [!note] 本讲核心地图：为什么机器人学离不开这一讲？
> 在上一讲 [Lecture 2 线性代数 I](/posts/air5023/02-linear-algebra-i/) 中，我们建立了**向量空间（Vector Space）**的概念，知道了向量可以做加法和数乘、可以讨论线性无关与基。但单纯的向量空间是"没有尺子、也没有量角器"的——你既说不清一个误差向量有多大，也说不清机械臂两个运动方向是否互相垂直。
>
> 这一讲按"逐层加装备"的逻辑，为向量空间补齐全部几何工具，并直达工程和机器人学中最核心的求解算法——**最小二乘法（Least Squares）**：
>
> 1. 装上**尺子** $\longrightarrow$ **范数（Norm）**与**距离（Distance）**
> 2. 装上**量角器** $\longrightarrow$ **内积（Inner Product）**、**夹角（Angle）**与**正交性（Orthogonality）**
> 3. 搭建**黄金坐标系** $\longrightarrow$ **标准正交基（Orthonormal Basis）**与**格拉姆-施密特正交化（Gram–Schmidt Orthogonalization）**
> 4. 解决**无解的方程组** $\longrightarrow$ **正交投影（Orthogonal Projection）**、**最佳逼近定理（Best Approximation Theorem）**与**最小二乘法（Least Squares）**

```mermaid
flowchart LR
    VS["向量空间 (Vector Space)<br/>只有加法与数乘"] -->|"装上尺子：定义长度"| NS["赋范空间 (Normed Space)<br/>范数 ||x|| 与距离 d(x,y)"]
    NS -->|"装上量角器：定义夹角"| IPS["内积空间 (Inner Product Space)<br/>内积 &lt;x,y&gt;、柯西-施瓦茨、勾股定理"]
    IPS -->|"构造互相垂直的单位坐标轴"| ONB["标准正交基 (Orthonormal Basis)<br/>Gram-Schmidt 正交化"]
    ONB -->|"垂直投影 = 最短距离"| PROJ["正交投影与最佳逼近<br/>V = S ⊕ S⊥"]
    PROJ -->|"投影到列空间 CS(A)"| LS["最小二乘法 (Least Squares)<br/>正规方程 A^T A x_hat = A^T b"]
    IPS -->|"加权内积与完备函数空间"| EXT["进阶延伸<br/>加权最小二乘 / 希尔伯特空间 / 信号逼近"]
```

---

## 1. 范数、赋范空间与距离度量（Norm, Normed Spaces and Distance）

### 1.1 痛点与直觉：为什么向量空间还需要"范数"？

假设你正在控制一台移动机器人，目标点是 $p_{\text{goal}} = (3, 4)$，当前位置是 $p_{\text{now}} = (1, 1)$，位置误差向量是 $e = (2, 3)$。在纯向量空间里，你只知道 $e$ 是一个向量，却无法回答工程中最基本的问题：**"这个误差到底有多大？机器人在第 10 秒的误差是不是比第 5 秒更小？"**

我们需要一把"抽象尺子"，能把任何向量（哪怕它是 100 维的传感器数据，甚至是一条连续的速度曲线函数 $f(t)$）映射成一个非负实数，用来衡量它的"大小"或"长度"。这把尺子就叫做**范数（Norm）**。

> [!info]- 🔧 前置知识速补：数域 $\mathbb{F}$、绝对值与复数的模
> 课件中常写数域 $\mathbb{F} = \mathbb{R}$ 或 $\mathbb{C}$：
> - 当 $\alpha \in \mathbb{R}$（实数）时，$\lvert \alpha \rvert$ 就是中学学的**绝对值（Absolute Value）**，例如 $\lvert -3 \rvert = 3$。
> - 当 $\alpha = a + bi \in \mathbb{C}$（复数，其中 $i^2 = -1$，$a,b\in\mathbb{R}$）时，$\lvert \alpha \rvert$ 表示复数的**模（Modulus / Magnitude）**，几何上就是复平面上点 $(a, b)$ 到原点的距离：
>
> $$
> \lvert a + bi \rvert = \sqrt{a^2 + b^2}
> $$
>
> 例如 $\lvert 3 - 4i \rvert = \sqrt{3^2 + (-4)^2} = 5$。实数可以看作 $b=0$ 的特殊复数，此时复数的模自然退化为绝对值。

### 1.2 范数的严格定义（Norm Axioms）

设 $(X, \mathbb{F})$ 是数域 $\mathbb{F}$（$\mathbb{R}$ 或 $\mathbb{C}$）上的向量空间。如果一个映射 $\|\cdot\|: X \to \mathbb{R}$ 满足以下三条公理，就称它是一个**范数（Norm）**，称三元组 $(X, \mathbb{F}, \|\cdot\|)$ 为**赋范空间（Normed Space）**：

1. **正定性（Positivity / Positive Definiteness）**：
   - $\|x\| \ge 0,\quad \forall x \in X$（长度不能是负数）；
   - $\|x\| = 0 \iff x = \mathbf{0}$（只有零向量的长度为 0，任何非零向量长度严格大于 0）。
2. **三角不等式（Triangle Inequality）**：
   - $\|x + y\| \le \|x\| + \|y\|,\quad \forall x, y \in X$（三角形两边之和大于等于第三边：从原点先走 $x$ 再走 $y$，直线距离不会超过两段路程之和）。
3. **绝对齐次性（Absolute Homogeneity）**：
   - $\|\alpha x\| = \lvert \alpha \rvert \cdot \|x\|,\quad \forall x \in X,\ \alpha \in \mathbb{F}$（把向量拉伸或反向 $\alpha$ 倍，长度就缩放 $\lvert \alpha \rvert$ 倍）。

> [!tip] 怎么一眼理解三条公理？
> 任何配得上叫"长度"的函数，都必须守住三条底线：**非负且零向量专属零长度**、**绕路不会比直走短**、**等比缩放长度也等比缩放**。只要有一条不满足，它就不是范数。

### 1.3 两类最核心的赋范空间与 $L_p$ 范数

#### 类型 A：有限维向量空间 $X = \mathbb{F}^n$（离散数组）

对任意向量 $x = [x_1, x_2, \dots, x_n]^\top \in \mathbb{F}^n$：

- **欧几里得范数 / 2-范数（Euclidean Norm / 2-Norm）**：

$$
\|x\|_2 := \left( \sum_{i=1}^{n} \lvert x_i \rvert^2 \right)^{1/2} = \sqrt{\lvert x_1 \rvert^2 + \lvert x_2 \rvert^2 + \cdots + \lvert x_n \rvert^2}
$$

- **$p$-范数（$p$-Norm，$1 \le p < \infty$）**：

$$
\|x\|_p := \left( \sum_{i=1}^{n} \lvert x_i \rvert^p \right)^{1/p}
$$

  特别地，当 $p=1$ 时得到 **1-范数（1-Norm）**：$\|x\|_1 = \sum_{i=1}^n \lvert x_i \rvert$。
- **无穷范数 / 极大值范数（$\infty$-Norm / Max-Norm / Sup-Norm）**：

$$
\|x\|_\infty := \max_{1 \le i \le n} \lvert x_i \rvert
$$

  *(直觉：当 $p \to \infty$ 时，最大的那个分量 $\lvert x_{\max} \rvert^p$ 会完全主导总和，开 $p$ 次方后就只剩下它自己！)*

> [!example] 手算小例子：比较同一个向量的不同 $p$-范数
> 设 $x = (3, -4)^\top \in \mathbb{R}^2$：
> - $\|x\|_1 = \lvert 3 \rvert + \lvert -4 \rvert = 7$（沿着坐标轴折线走的总步长）
> - $\|x\|_2 = \sqrt{3^2 + (-4)^2} = \sqrt{25} = 5$（直线欧氏长度）
> - $\|x\|_\infty = \max\{\lvert 3 \rvert, \lvert -4 \rvert\} = 4$（单个分量里最大的绝对值）
>
> 注意到 $\|x\|_\infty \le \|x\|_2 \le \|x\|_1$，这对所有有限维向量都成立！

#### 类型 B：连续函数空间 $X = C[a, b]$（连续信号/轨迹）

> [!info]- 🔧 前置知识速补：定积分的直观含义
> 如果你对定积分 $\int_a^b g(t)\,dt$ 感到发怵，先把它想象成**"无限细密切片的求和"**即可：
> - 离散向量 $x$ 有 $n$ 个坐标 $x_1, \dots, x_n$，总和是 $\sum_{i=1}^n \lvert x_i \rvert^2$；
> - 连续函数 $f(t)$ 在区间 $[a, b]$ 上有无穷多个时刻的取值，把区间切成极细的小段 $dt$，每段面积是 $\lvert f(t) \rvert^2 \, dt$，把它们全加起来就是积分 $\int_a^b \lvert f(t) \rvert^2 \, dt$。
> - 所以**把求和号 $\sum$ 换成积分号 $\int_a^b (\cdot)\,dt$**，有限维向量空间就平滑升级成了函数空间！

设 $D = [a, b]$（$a < b < \infty$），$X = C[a, b] = \{f: [a, b] \to \mathbb{R} \mid f \text{ 连续}\}$：

- **$L_2$ 范数（$L_2$-Norm）**：

$$
\|f\|_2 := \left( \int_a^b \lvert f(t) \rvert^2 \, dt \right)^{1/2}
$$

  *(物理意义：如果 $f(t)$ 是电压或速度信号，那么 $\|f\|_2^2$ 就对应信号的**总能量**！)*
- **$L_p$ 范数（$L_p$-Norm，$1 \le p < \infty$）**：

$$
\|f\|_p := \left( \int_a^b \lvert f(t) \rvert^p \, dt \right)^{1/p}
$$

- **$L_\infty$ 范数（$L_\infty$-Norm / 上确界范数 Sup-Norm）**：

$$
\|f\|_\infty := \max_{a \le t \le b} \lvert f(t) \rvert = \sup_{a \le t \le b} \lvert f(t) \rvert
$$

  *(物理意义：轨迹追踪误差曲线 $e(t)$ 在整个时间段里的**最大峰值误差**。)*

### 1.4 距离度量：由范数诱导的距离（Induced Distance）

有了"长度"，任意两个向量（或点）$u, v$ 之间的**距离（Distance）**自然就是它们之差 $u - v$ 的长度：

$$
d(u, v) = \|u - v\|
$$

它自动满足距离的三条基本性质：
1. **非负性**：$d(u, v) \ge 0$；
2. **正定性**：$d(u, v) = 0 \iff u = v$；
3. **对称性**：$d(u, v) = d(v, u)$（因为 $\|u-v\| = \|(-1)(v-u)\| = \lvert -1 \rvert \|v-u\| = \|v-u\|$）。
*(注：同时还自动满足三角不等式 $d(u, w) \le d(u, v) + d(v, w)$。)*

在二维平面中，对两点 $p_1 = (x_1, y_1)$ 和 $p_2 = (x_2, y_2)$，选用不同的范数就会得到不同的几何距离（对应 Part 1 Slide 6）：

- **欧几里得距离（Euclidean Distance）**——由 2-范数诱导（无人机直线飞行距离）：

$$
d_1(p_1, p_2) = \|p_2 - p_1\|_2 = \sqrt{(x_2 - x_1)^2 + (y_2 - y_1)^2}
$$

- **曼哈顿距离（Manhattan Distance / Taxicab Distance）**——由 1-范数诱导（仓库 AGV 沿网格通道行驶的距离）：

$$
d_2(p_1, p_2) = \|p_2 - p_1\|_1 = \lvert x_2 - x_1 \rvert + \lvert y_2 - y_1 \rvert
$$

> [!warning] 易错点：每一个范数都能诱导一个距离，但不是每个距离都来自范数！
> 例如离散距离（两点相同为 0，不同为 1）满足距离的所有公理，但不满足绝对齐次性 $d(\alpha x, 0) = \lvert \alpha \rvert d(x, 0)$，所以它无法由任何范数诱导。
>
> **机器人关联**：路径规划（如 A* 算法）中，网格地图常用 $L_1$ 曼哈顿距离作启发函数，自由空间常用 $L_2$ 欧氏距离；而在机械臂控制中，$L_\infty$ 范数常用于检查所有关节是否都不超过最大力矩/速度上限（$\|\tau\|_\infty \le \tau_{\max}$）。

---

## 2. 回到欧氏空间：长度、点积、夹角与勾股定理（Euclidean Space and Dot Product）

### 2.1 欧氏空间与单位向量归一化（Normalization）

在抽象到一般内积空间之前，我们先从最熟悉的实空间 $\mathbb{R}^n$ 出发。

- **欧氏空间（Euclidean Space）**：实数域 $\mathbb{R}$ 上的有限维内积空间。特别地，$\mathbb{R}^n$ 配上标准的向量加法、数乘、长度和点积，称为**欧氏 $n$ 维空间（Euclidean $n$-space）**。
- 向量 $v = (v_1, v_2, \dots, v_n) \in \mathbb{R}^n$ 的**长度（Length / Norm）**为：

$$
\|v\| = \sqrt{v_1^2 + v_2^2 + \cdots + v_n^2}
$$

- **单位向量（Unit Vector）**：长度为 1 的向量，即 $\|v\| = 1$。
- **标准单位向量（Standard Unit Vectors）**：只有一个分量为 1、其余全为 0 的向量，构成 $\mathbb{R}^n$ 的标准基：
  - $\mathbb{R}^2$: $\{e_1, e_2\} = \{(1,0), (0,1)\}$
  - $\mathbb{R}^3$: $\{e_1, e_2, e_3\} = \{(1,0,0), (0,1,0), (0,0,1)\}$
  - $\mathbb{R}^n$: $e_i = (0, \dots, 0, \underbrace{1}_{\text{第 } i \text{ 位}}, 0, \dots, 0)$

#### 归一化定理（Normalization Theorem）

若 $v \in \mathbb{R}^n$ 且 $v \neq \mathbf{0}$，则向量

$$
u = \frac{v}{\|v\|}
$$

具有长度 1 且与 $v$ 方向相同，称为 $v$ 方向上的单位向量。把 $v$ 变成 $u$ 的过程叫做**归一化（Normalization）**。

**一步不跳的证明**：
因为 $\|v\| > 0$，由范数的绝对齐次性：

$$
\|u\| = \left\| \frac{1}{\|v\|} v \right\| = \left\lvert \frac{1}{\|v\|} \right\rvert \cdot \|v\| = \frac{1}{\|v\|} \cdot \|v\| = 1
$$

又因为乘子 $\frac{1}{\|v\|} > 0$，所以 $u$ 与 $v$ 同向。$\square$

> [!example] 课件原题精解：长度计算与归一化（Part 1 Slides 10 & 12）
> **例 1（求长度）**：在 $\mathbb{R}^5$ 中，求 $v = (0, -2, 1, 4, -2)$ 的长度。
>
> $$
> \|v\| = \sqrt{0^2 + (-2)^2 + 1^2 + 4^2 + (-2)^2} = \sqrt{0 + 4 + 1 + 16 + 4} = \sqrt{25} = 5
> $$
>
> **例 2（验证单位向量）**：在 $\mathbb{R}^3$ 中，验证 $v = \left(\frac{2}{\sqrt{17}}, \frac{-2}{\sqrt{17}}, \frac{3}{\sqrt{17}}\right)$ 是单位向量。
>
> $$
> \|v\| = \sqrt{\left(\frac{2}{\sqrt{17}}\right)^2 + \left(\frac{-2}{\sqrt{17}}\right)^2 + \left(\frac{3}{\sqrt{17}}\right)^2} = \sqrt{\frac{4 + 4 + 9}{17}} = \sqrt{\frac{17}{17}} = 1 \quad \checkmark
> $$
>
> **例 3（构造单位向量，Slide 12）**：求与 $v = (3, -1, 2)$ 同方向的单位向量，并验证其长度为 1。
> 1. 先算长度：$\|v\| = \sqrt{3^2 + (-1)^2 + 2^2} = \sqrt{9 + 1 + 4} = \sqrt{14}$。
> 2. 归一化：$u = \frac{v}{\|v\|} = \frac{1}{\sqrt{14}}(3, -1, 2) = \left(\frac{3}{\sqrt{14}}, \frac{-1}{\sqrt{14}}, \frac{2}{\sqrt{14}}\right)$。
> 3. 验算：$\|u\| = \sqrt{\frac{9}{14} + \frac{1}{14} + \frac{4}{14}} = \sqrt{\frac{14}{14}} = 1 \quad \checkmark$。

### 2.2 点积及其代数性质（Dot Product）

对于 $\mathbb{R}^n$ 中的两个向量 $u = (u_1, \dots, u_n)$ 和 $v = (v_1, \dots, v_n)$，它们的**点积（Dot Product / 欧氏内积）**返回一个**实数标量**：

$$
u \cdot v = u_1 v_1 + u_2 v_2 + \cdots + u_n v_n = u^\top v \in \mathbb{R}
$$

点积满足 5 条基本代数性质：
1. **交换律**：$u \cdot v = v \cdot u$
2. **分配律**：$u \cdot (v + w) = u \cdot v + u \cdot w$
3. **数乘结合律**：$c(u \cdot v) = (cu) \cdot v = u \cdot (cv)$
4. **长度桥梁**：$v \cdot v = \|v\|^2$
5. **正定性**：$v \cdot v \ge 0$，且 $v \cdot v = 0 \iff v = \mathbf{0}$

> [!tip] 为什么第 4 条性质是整讲的枢纽？
> $\|v\| = \sqrt{v \cdot v}$ 说明**点积里面天然包含着长度信息**。反过来，仅靠长度却不一定能还原出点积。所以内积比范数更强：它一把抓住了"长度"和"夹角"两件事！

> [!example] 课件原题精解：利用点积代数律化简（Part 1 Slide 15）
> 已知 $u \cdot u = 10$，$u \cdot v = -5$，$v \cdot v = 23$，求 $(u + 2v) \cdot (3u + v)$。
>
> **解**（完全像多项式展开一样，一步步用分配律与交换律）：
>
> $$
> \begin{aligned}
> (u + 2v) \cdot (3u + v)
> &= u \cdot (3u + v) + 2v \cdot (3u + v) \\
> &= 3(u \cdot u) + (u \cdot v) + 6(v \cdot u) + 2(v \cdot v) \\
> &= 3(u \cdot u) + 7(u \cdot v) + 2(v \cdot v) \qquad (\text{因 } v \cdot u = u \cdot v) \\
> &= 3(10) + 7(-5) + 2(23) \\
> &= 30 - 35 + 46 = 41
> \end{aligned}
> $$

### 2.3 柯西-施瓦茨不等式、夹角与三角不等式证明

#### 1. 柯西-施瓦茨不等式（Cauchy–Schwarz Inequality）

对任意 $u, v \in \mathbb{R}^n$，恒有：

$$
\lvert u \cdot v \rvert \le \|u\|\,\|v\|
$$

当且仅当 $u, v$ **线性相关**（即其中一个为另一个的标量倍数，或其中之一为零向量）时取等号。

> [!info]- 🔧 前置知识速补：二次函数恒非负与判别式 $\Delta \le 0$
> 设实系数二次函数 $f(t) = a t^2 + b t + c$（$a > 0$）。如果对所有实数 $t$ 都有 $f(t) \ge 0$，这意味着抛物线开口向上且整个图像都在横轴上方（最多与横轴相切于一点），因此方程 $f(t) = 0$ 至多有一个实根，判别式必须满足：
>
> $$
> \Delta = b^2 - 4ac \le 0
> $$

**一步不跳的证明（构造二次函数法）**：
- 若 $v = \mathbf{0}$，两边均为 $0$，显然成立。
- 若 $v \neq \mathbf{0}$，对任意实数 $t \in \mathbb{R}$，考虑向量 $u + tv$ 的长度平方（必非负）：

$$
0 \le \|u + tv\|^2 = (u + tv) \cdot (u + tv) = \|v\|^2 t^2 + 2(u \cdot v) t + \|u\|^2
$$

这是关于 $t$ 的一元二次函数 $at^2 + bt + c \ge 0$，其中 $a = \|v\|^2 > 0$，$b = 2(u \cdot v)$，$c = \|u\|^2$。
由于它对一切实数 $t$ 恒非负，判别式 $\Delta \le 0$：

$$
\Delta = \big(2(u \cdot v)\big)^2 - 4\|v\|^2 \|u\|^2 \le 0 \implies (u \cdot v)^2 \le \|u\|^2 \|v\|^2
$$

两边开平方即得 $\lvert u \cdot v \rvert \le \|u\|\,\|v\|$。等号成立当且仅当 $\Delta = 0$，即存在实数 $t_0$ 使 $\|u + t_0 v\|^2 = 0 \iff u + t_0 v = \mathbf{0}$，也就是 $u, v$ 线性相关。$\square$

#### 2. 向量夹角（Angle Between Two Vectors，Part 1 Slides 17–18）

在二维/三维平面中，由中学**余弦定理（Law of Cosines）**，以 $u, v$ 为两邻边、$v - u$ 为对边的三角形满足：

$$
\|v - u\|^2 = \|v\|^2 + \|u\|^2 - 2\|v\|\|u\|\cos\theta
$$

另一方面，把左边按坐标展开：

$$
\|v - u\|^2 = (v - u) \cdot (v - u) = \|v\|^2 - 2(u \cdot v) + \|u\|^2
$$

两式一对照，立刻解出：

$$
\cos\theta = \frac{u \cdot v}{\|u\|\,\|v\|}, \qquad 0 \le \theta \le \pi
$$

**为什么高维空间 $\mathbb{R}^n$ 也能合法定义夹角？** 因为**柯西-施瓦茨不等式**严格保证了 $-1 \le \frac{u \cdot v}{\|u\|\,\|v\|} \le 1$，所以反余弦 $\theta = \arccos\!\left(\frac{u \cdot v}{\|u\|\,\|v\|}\right) \in [0, \pi]$ 永远存在且唯一！*(注意：零向量没有方向，因此零向量与任何向量的夹角**未定义**。)*

点积符号直接揭示两个非零向量的几何朝向（Slide 18）：

| 点积 / 余弦值 | 夹角 $\theta$ 范围 | 几何关系 | 机器人直觉示例 |
| :--- | :--- | :--- | :--- |
| $u \cdot v = \|u\|\|v\|$ ($\cos\theta = 1$) | $\theta = 0$ | **同向（Same direction）** | 推力完全沿着运动方向 |
| $u \cdot v > 0$ ($\cos\theta > 0$) | $0 < \theta < \frac{\pi}{2}$ | **锐角（Acute angle）** | 力对物体做正功 |
| $u \cdot v = 0$ ($\cos\theta = 0$) | $\theta = \frac{\pi}{2}$ | **正交/垂直（Orthogonal）** | 力不做功，两方向解耦 |
| $u \cdot v < 0$ ($\cos\theta < 0$) | $\frac{\pi}{2} < \theta < \pi$ | **钝角（Obtuse angle）** | 阻力，力做负功 |
| $u \cdot v = -\|u\|\|v\|$ ($\cos\theta = -1$) | $\theta = \pi$ | **反向（Opposite direction）** | 刹车力与速度完全相反 |

#### 3. 三角不等式与勾股定理的严格证明（Part 1 Slides 20–21）

**定理（三角不等式 Triangle Inequality）**：对任意 $u, v \in \mathbb{R}^n$，有 $\|u + v\| \le \|u\| + \|v\|$。

**证明**（注意第 4 步到第 5 步如何关键性地用到柯西-施瓦茨不等式）：

$$
\begin{aligned}
\|u + v\|^2
&= (u + v) \cdot (u + v) \\
&= u \cdot u + 2(u \cdot v) + v \cdot v \\
&= \|u\|^2 + 2(u \cdot v) + \|v\|^2 \\
&\le \|u\|^2 + 2\lvert u \cdot v \rvert + \|v\|^2 \qquad (\text{实数 } a \le \lvert a \rvert) \\
&\le \|u\|^2 + 2\|u\|\,\|v\| + \|v\|^2 \qquad (\text{柯西-施瓦茨不等式}) \\
&= (\|u\| + \|v\|)^2
\end{aligned}
$$

因为两边均非负，开平方即得 $\|u + v\| \le \|u\| + \|v\|$。$\blacksquare$

**定义（正交 Orthogonal）**：若 $u \cdot v = 0$，则称 $u$ 与 $v$ **正交（Orthogonal）**，记作 $u \perp v$。约定**零向量 $\mathbf{0}$ 与空间中的一切向量都正交**（因为 $\mathbf{0} \cdot v = 0$）。

**定理（勾股定理 Pythagorean Theorem）**：$u, v \in \mathbb{R}^n$ 正交，**当且仅当**

$$
\|u + v\|^2 = \|u\|^2 + \|v\|^2
$$

**证明**：展开左边得 $\|u + v\|^2 = \|u\|^2 + 2(u \cdot v) + \|v\|^2$。它等于 $\|u\|^2 + \|v\|^2$ 当且仅当交叉项 $2(u \cdot v) = 0 \iff u \cdot v = 0 \iff u \perp v$。$\blacksquare$

> [!tip] 整讲的"种子思想"
> 正交意味着**两个分量之间没有交叉干扰（交叉项为 0）**，能量/平方和可以直接干净地相加！后面所有的正交投影、Gram–Schmidt 和最小二乘法，本质上都是在用勾股定理分解误差。

---

## 3. 一般内积空间与希尔伯特空间（General Inner Product Spaces & Hilbert Spaces）

### 3.1 痛点与直觉：为什么不能只用标准点积？

在真实工程和机器人学里，我们会遇到三类"标准点积搞不定"的场景：
1. **带权重/不同单位的向量**：状态向量 $x = [\text{位置(m)}, \text{角度(rad)}]^\top$，如果直接做 $u_1 v_1 + u_2 v_2$，米和弧度混在一起毫无意义！我们需要**加权内积** $c_1 u_1 v_1 + c_2 u_2 v_2$。
2. **复数域向量 $\mathbb{C}^n$**：在控制系统频域分析、傅里叶变换和矩阵特征值（[Lecture 4](/posts/air5023/04-matrix-decomposition-svd/)）中，向量常常包含复数。如果我们硬算 $v^\top v$，取 $v = (1, i)^\top$ 居然得到 $1^2 + i^2 = 1 - 1 = 0$——非零向量的"长度"变成了 0，整个几何大厦当场崩塌！
3. **函数/信号/多项式空间**：比如两个多项式 $p(x), q(x)$ 或两条连续轨迹 $f(t), g(t)$，怎么说它们"互相垂直"？

因此，我们把点积最本质的三条规则抽离出来，定义**一般内积（General Inner Product）**。

> [!info]- 🔧 前置知识速补：复数共轭 $\bar{z}$ 与共轭转置 $A^H$
> 1. **复共轭（Complex Conjugate）**：对复数 $z = a + bi$（$a, b \in \mathbb{R}$），把虚部取反得到其共轭 $\bar{z} = a - bi$。
>    - 关键奇迹：$z \cdot \bar{z} = (a + bi)(a - bi) = a^2 + b^2 = \lvert z \rvert^2 \ge 0$！而且 $z\bar{z} = 0 \iff z = 0$。
>    - 运算法则：$\overline{z_1 + z_2} = \bar{z}_1 + \bar{z}_2$，$\overline{z_1 z_2} = \bar{z}_1 \bar{z}_2$，$\overline{\bar{z}} = z$；如果 $z$ 是实数，则 $\bar{z} = z$。
> 2. **共轭转置（Conjugate Transpose / Hermitian Transpose）**：对复矩阵 $A$（或复列向量 $y$），先做转置再把每个元素取共轭，记作 $A^H$（或 $A^*$），即 $(A^H)_{ij} = \overline{A_{ji}}$。
>    - 于是 $\mathbb{C}^n$ 上的标准内积定义为 $\langle x, y \rangle = y^H x = \sum_{i=1}^n x_i \overline{y_i}$（确保第一个参数线性，第二个参数共轭线性！）。
>    - 验算 $v = (1, i)^\top$：$\langle v, v \rangle = 1 \cdot \overline{1} + i \cdot \overline{i} = 1 + i(-i) = 1 + 1 = 2 > 0$，长度 $\sqrt{2}$ 终于恢复正常！

### 3.2 内积空间的严格定义（Part 1 Slides 24–25）

设 $(X, \mathbb{F})$ 是数域 $\mathbb{F}$（$\mathbb{R}$ 或 $\mathbb{C}$）上的向量空间。如果一个二元映射 $\langle \cdot, \cdot \rangle : X \times X \to \mathbb{F}$ 满足以下三条公理，则称它为一个**内积（Inner Product）**，称 $(X, +, \cdot, \langle \cdot, \cdot \rangle)$ 为**内积空间（Inner Product Space）**：

1. **共轭对称性（Conjugate Symmetry / Hermitian Symmetry）**：

$$
\langle x, y \rangle = \overline{\langle y, x \rangle}
$$

   *(在实数域 $\mathbb{R}$ 上，复共轭不起作用，退化为普通**对称性（Symmetry）**：$\langle x, y \rangle = \langle y, x \rangle$。)*
2. **对第一变元的线性性（Linearity in the First Argument）**：

$$
\langle \alpha_1 x_1 + \alpha_2 x_2, y \rangle = \alpha_1 \langle x_1, y \rangle + \alpha_2 \langle x_2, y \rangle
$$

3. **正定性（Positive Definiteness）**：

$$
\langle x, x \rangle \ge 0,\quad \forall x \in X; \qquad \langle x, x \rangle = 0 \iff x = \mathbf{0}
$$

   *(注意：由公理 1 可得 $\langle x, x \rangle = \overline{\langle x, x \rangle}$，所以 $\langle x, x \rangle$ 自动是一个**实数**，谈论"$\ge 0$"才有意义！)*

> [!warning] 避坑指南：第二变元的"共轭线性"与数学/物理约定差异
> 由公理 1 和公理 2 可以推导出，把标量从**第二个变元**提出来时，必须加上复共轭：
>
> $$
> \langle x, \alpha y \rangle = \overline{\langle \alpha y, x \rangle} = \overline{\alpha \langle y, x \rangle} = \bar{\alpha}\,\overline{\langle y, x \rangle} = \bar{\alpha}\langle x, y \rangle
> $$
>
> 许多物理/量子力学教材（Dirac 括号）约定**第二变元线性**，而本课程及多数数学教材约定**第一变元线性**。在复数空间做题时务必先看清定义！

### 3.3 正例与反例：如何判断一个函数是不是内积？（Part 1 Slides 26–28）

#### 例 1（正例）：$\mathbb{R}^2$ 上的加权内积

证明 $\langle u, v \rangle = u_1 v_1 + 2 u_2 v_2$ 定义了 $\mathbb{R}^2$ 上的一个合法内积。

**逐步验证四条（实空间标准写法，Slide 27）**：
1. **对称性**：$\langle u, v \rangle = u_1 v_1 + 2 u_2 v_2 = v_1 u_1 + 2 v_2 u_2 = \langle v, u \rangle$ $\checkmark$
2. **可加性**：设 $w = (w_1, w_2)$，
   $\langle u, v + w \rangle = u_1(v_1+w_1) + 2u_2(v_2+w_2) = (u_1 v_1 + 2u_2 v_2) + (u_1 w_1 + 2u_2 w_2) = \langle u, v \rangle + \langle u, w \rangle$ $\checkmark$
3. **齐次性**：$c\langle u, v \rangle = c(u_1 v_1 + 2u_2 v_2) = (cu_1)v_1 + 2(cu_2)v_2 = \langle cu, v \rangle$ $\checkmark$
4. **正定性**：$\langle v, v \rangle = v_1^2 + 2v_2^2 \ge 0$；且 $\langle v, v \rangle = 0 \implies v_1^2 + 2v_2^2 = 0 \implies v_1 = v_2 = 0$（即 $v = \mathbf{0}$） $\checkmark$

**推广**：在 $\mathbb{R}^n$ 中，只要权重全部严格为正（$c_1, c_2, \dots, c_n > 0$），**加权内积（Weighted Inner Product）**
$$
\langle u, v \rangle = c_1 u_1 v_1 + c_2 u_2 v_2 + \cdots + c_n u_n v_n = u^\top W v \qquad (W = \operatorname{diag}(c_1, \dots, c_n) \succ 0)
$$
都是合法的内积。（更一般地，任意对称正定矩阵 $W \succ 0$ 都能定义合法内积 $\langle u, v \rangle_W = u^\top W v$！）

#### 例 2（反例）：含负权重的双线性型不是内积（Slide 28）

证明 $\mathbb{R}^3$ 上的函数 $\langle u, v \rangle = u_1 v_1 - 2 u_2 v_2 + u_3 v_3$ **不是**内积。

**证伪（找反例只需一个向量）**：
取 $v = (1, 2, 1)$，计算自己和自己的内积：

$$
\langle v, v \rangle = (1)(1) - 2(2)(2) + (1)(1) = 1 - 8 + 1 = -6 < 0
$$

这违背了**正定性**（$\langle v, v \rangle \ge 0$），因此它不是内积！

> [!tip] 考场秒杀技巧
> 题目问"这是否是内积"时，对称性和线性性往往一眼成立，**90% 的坑都在正定性**！优先试着构造一个向量让 $\langle v, v \rangle < 0$，或者让非零向量算出 $\langle v, v \rangle = 0$。

### 3.4 广义柯西-施瓦茨不等式、诱导范数与欧氏空间的全面对应（Part 1 Slides 29–34）

#### 广义柯西-施瓦茨不等式（Generalized Cauchy–Schwarz Inequality）

在任意内积空间 $(X, \mathbb{F}, \langle \cdot, \cdot \rangle)$ 中，对所有 $x, y \in X$：

$$
\lvert \langle x, y \rangle \rvert \le \langle x, x \rangle^{1/2} \langle y, y \rangle^{1/2} = \|x\|\,\|y\|
$$

#### 推论：诱导范数（Induced Norm）

在任意内积空间中，定义

$$
\|x\| := \langle x, x \rangle^{1/2} = \sqrt{\langle x, x \rangle}
$$

它自动满足范数的全部三条公理（正定性、绝对齐次性、三角不等式）！

> [!note] 为什么"内积 $\implies$ 范数"是真的，但"范数 $\implies$ 内积"不成立？
> 任何由内积诱导出来的范数，都必须满足**平行四边形法则（Parallelogram Law）**：
>
> $$
> \|x + y\|^2 + \|x - y\|^2 = 2\|x\|^2 + 2\|y\|^2
> $$
>
> **验证**：在 $\mathbb{R}^2$ 中取 $x = (1,0), y = (0,1)$，用 $L_\infty$ 范数计算：$\|x+y\|_\infty^2 + \|x-y\|_\infty^2 = 1^2 + 1^2 = 2$，而 $2\|x\|_\infty^2 + 2\|y\|_\infty^2 = 2(1) + 2(1) = 4 \neq 2$！因此 $L_\infty$ 范数（以及 $L_1$ 范数）**不可能**由任何内积诱导出来。这也说明：**内积空间是赋范空间的真子集**。

#### 欧氏空间 $\mathbb{R}^n$ 与一般内积空间的一一对应（Part 1 Slides 31–34 完整补全）

课件 Part 1 最后 4 页专门系统对比了两个世界，所有公式只需把点积 $u \cdot v$ 换成 $\langle u, v \rangle$ 即可无缝迁移：

| 概念 | 欧氏空间 $\mathbb{R}^n$ | 一般内积空间 $(V, \mathbb{F}, \langle \cdot, \cdot \rangle)$ |
| :--- | :--- | :--- |
| **范数（长度）** | $\|u\| = \sqrt{u \cdot u}$ | $\|u\| = \sqrt{\langle u, u \rangle}$ |
| **距离** | $d(u, v) = \|u - v\| = \sqrt{(u-v)\cdot(u-v)}$ | $d(u, v) = \|u - v\| = \sqrt{\langle u-v, u-v \rangle}$ |
| **夹角（实内积空间）** | $\cos\theta = \dfrac{u \cdot v}{\|u\|\,\|v\|},\ 0 \le \theta \le \pi$ | $\cos\theta = \dfrac{\langle u, v \rangle}{\|u\|\,\|v\|},\ 0 \le \theta \le \pi$ |
| **正交性** | $u \perp v \iff u \cdot v = 0$ | $u \perp v \iff \langle u, v \rangle = 0$ |
| **归一化** | $v \neq \mathbf{0} \implies \dfrac{v}{\|v\|}$ 为单位向量 | $v \neq \mathbf{0} \implies \dfrac{v}{\sqrt{\langle v, v \rangle}}$ 为单位向量 |
| **柯西-施瓦茨不等式** | $\lvert u \cdot v \rvert \le \|u\|\,\|v\|$ | $\lvert \langle u, v \rangle \rvert \le \|u\|\,\|v\|$ |
| **三角不等式** | $\|u + v\| \le \|u\| + \|v\|$ | $\|u + v\| \le \|u\| + \|v\|$ |
| **勾股定理** | $u \perp v \iff \|u+v\|^2 = \|u\|^2 + \|v\|^2$ | $u \perp v \iff \|u+v\|^2 = \|u\|^2 + \|v\|^2$ *(实空间)* |

> [!info]- 🌟 概念延伸：什么是希尔伯特空间（Hilbert Space）？
> 很多同学读论文时常被"**希尔伯特空间（Hilbert Space）**"这个词吓到。其实用零基础大白话来说，它只比内积空间多了一个要求——**完备性（Completeness，没有"针孔般的漏洞"）**：
> - 如果你在空间里有一串越来越彼此靠近的向量（柯西序列），它的极限一定还落在这个空间内部，不会"掉出空间外面"。
> - **重要结论**：**所有有限维内积空间（如 $\mathbb{R}^n, \mathbb{C}^n$）天生都是希尔伯特空间**！
> - 在无穷维里，所有平方可积函数构成的空间 $L_2[a, b]$（配内积 $\langle f, g \rangle = \int_a^b f(t)\overline{g(t)}\,dt$）就是最著名的无穷维**希尔伯特空间**。它是傅里叶分析、信号处理、最优控制与核方法（Kernel Methods）的舞台。

---

## 4. 正交集、标准正交基、正交补与正交投影（Orthonormal Bases, Orthogonal Complements and Projections）

### 4.1 痛点与直觉：为什么工程师疯狂迷恋"标准正交基"？

假设你手里有一个三维向量 $w = (5, -5, 2)$，想把它转换到机器人的某个局部坐标系 $B = \{v_1, v_2, v_3\}$ 下表示（即求坐标 $k_1, k_2, k_3$ 使得 $w = k_1 v_1 + k_2 v_2 + k_3 v_3$）：
- 如果 $B$ 是一组**歪斜的普通基**，你必须把基向量拼成矩阵 $P = [v_1, v_2, v_3]$，然后痛苦地解线性方程组 $P k = w$（求逆矩阵 $P^{-1}$，计算量 $O(n^3)$ 且可能数值不稳定）。
- 如果 $B$ 是一组**互相垂直且长度为 1 的标准正交基**，求坐标居然**完全不需要解方程、不需要求逆**——只需要拿 $w$ 和每个基向量做一次内积，答案瞬间出炉！

### 4.2 正交集与标准正交基（Part 2 Slides 7–12）

设 $S = \{v_1, v_2, \dots, v_n\} \subseteq V$ 是内积空间 $V$ 的向量子集：

1. **正交集（Orthogonal Set）**：集合中任意两个不同的向量都互相垂直：

$$
\langle v_i, v_j \rangle = 0, \qquad \forall i \neq j
$$

2. **标准正交集（Orthonormal Set / 单位正交集合）**：既是正交集，且每个向量都是单位向量（$\|v_i\| = 1$）：

$$
\langle v_i, v_j \rangle = \delta_{ij} = \begin{cases} 1, & i = j \\ 0, & i \neq j \end{cases}
$$

3. **标准正交基（Orthonormal Basis）**：本身是空间 $V$ 的一组基，且为标准正交集。

#### 关键性质：非零正交集必线性无关

**证明**：设 $S = \{v_1, \dots, v_k\}$ 是非零正交集，假设存在标量使 $\alpha_1 v_1 + \alpha_2 v_2 + \cdots + \alpha_k v_k = \mathbf{0}$。
对等式两边与第 $j$ 个向量 $v_j$ 取内积：

$$
0 = \langle \mathbf{0}, v_j \rangle = \left\langle \sum_{i=1}^k \alpha_i v_i, v_j \right\rangle = \sum_{i=1}^k \alpha_i \langle v_i, v_j \rangle = \alpha_j \langle v_j, v_j \rangle = \alpha_j \|v_j\|^2
$$

因为 $v_j \neq \mathbf{0}$，所以 $\|v_j\|^2 > 0$，必有 $\alpha_j = 0$。对所有 $j=1,\dots,k$ 均成立，故 $S$ 线性无关！$\blacksquare$

> [!example] 课件原题精解：多项式空间 $P_2(x)$ 的标准正交基（Part 2 Slide 9）
> 考虑次数不超过 2 的多项式空间 $P_2(x) = \{a_0 + a_1 x + a_2 x^2\}$，定义两个多项式 $p(x) = a_0 + a_1 x + a_2 x^2$ 与 $q(x) = b_0 + b_1 x + b_2 x^2$ 的内积为：
>
> $$
> \langle p, q \rangle = a_0 b_0 + a_1 b_1 + a_2 b_2
> $$
>
> 验证标准基 $B = \{1, x, x^2\}$ 在此内积下是**标准正交基**。
>
> **解**：写出三个基向量的系数形式：
> $v_1 = 1 + 0x + 0x^2$，$v_2 = 0 + 1x + 0x^2$，$v_3 = 0 + 0x + 1x^2$。
> 1. **两两正交性**：
>    - $\langle v_1, v_2 \rangle = (1)(0) + (0)(1) + (0)(0) = 0$
>    - $\langle v_1, v_3 \rangle = (1)(0) + (0)(0) + (0)(1) = 0$
>    - $\langle v_2, v_3 \rangle = (0)(0) + (1)(0) + (0)(1) = 0$
> 2. **单位长度**：
>    - $\|v_1\| = \sqrt{\langle v_1, v_1 \rangle} = \sqrt{1^2 + 0^2 + 0^2} = 1$
>    - $\|v_2\| = \sqrt{\langle v_2, v_2 \rangle} = \sqrt{0^2 + 1^2 + 0^2} = 1$
>    - $\|v_3\| = \sqrt{\langle v_3, v_3 \rangle} = \sqrt{0^2 + 0^2 + 1^2} = 1$
>
> 因此 $B = \{1, x, x^2\}$ 是该内积空间的一组标准正交基！*(思考：如果换成积分内积 $\int_{-1}^1 p(x)q(x)\,dx$，$\{1, x, x^2\}$ 还是正交的吗？见文末思考题与第 7 节！)*

#### 定理：标准正交基下的坐标展开（免求逆魔法！Part 2 Slides 10–11）

若 $B = \{v_1, v_2, \dots, v_n\}$ 是内积空间 $V$ 的一组**标准正交基**，则对任意向量 $w \in V$，其唯一展开式为：

$$
w = \langle w, v_1 \rangle v_1 + \langle w, v_2 \rangle v_2 + \cdots + \langle w, v_n \rangle v_n
$$

对应的坐标向量为：

$$
[w]_B = \begin{bmatrix} \langle w, v_1 \rangle \\ \langle w, v_2 \rangle \\ \vdots \\ \langle w, v_n \rangle \end{bmatrix}
$$

**一步不跳的证明**：
因为 $B$ 是基，存在唯一标量 $k_1, \dots, k_n$ 使 $w = k_1 v_1 + \cdots + k_n v_n$。将两边与 $v_i$ 做内积：

$$
\langle w, v_i \rangle = \langle k_1 v_1 + \cdots + k_i v_i + \cdots + k_n v_n, v_i \rangle = \sum_{j=1}^n k_j \langle v_j, v_i \rangle = k_i \underbrace{\langle v_i, v_i \rangle}_{=1} = k_i
$$

其余 $j \neq i$ 的项因为 $\langle v_j, v_i \rangle = 0$ 全部"阵亡"！代回展开式即得证。$\blacksquare$

> [!example] 课件原题精解：在标准正交基下求坐标（Part 2 Slide 12）
> 已知 $\mathbb{R}^3$ 的一组标准正交基：
> $$B = \left\{ v_1 = \left(\frac{3}{5}, \frac{4}{5}, 0\right),\ v_2 = \left(-\frac{4}{5}, \frac{3}{5}, 0\right),\ v_3 = (0, 0, 1) \right\}$$
> 求向量 $w = (5, -5, 2)$ 相对于 $B$ 的坐标 $[w]_B$。
>
> **解**（直接做 3 次点积，完全不用解方程！）：
> - $\langle w, v_1 \rangle = (5)\left(\frac{3}{5}\right) + (-5)\left(\frac{4}{5}\right) + (2)(0) = 3 - 4 + 0 = -1$
> - $\langle w, v_2 \rangle = (5)\left(-\frac{4}{5}\right) + (-5)\left(\frac{3}{5}\right) + (2)(0) = -4 - 3 + 0 = -7$
> - $\langle w, v_3 \rangle = (5)(0) + (-5)(0) + (2)(1) = 2$
>
> 故 $[w]_B = \begin{bmatrix} -1 \\ -7 \\ 2 \end{bmatrix}$。
> **机器人视角**：这里 $v_1, v_2, v_3$ 其实就是把原坐标系绕 $z$ 轴旋转了一个角度得到的机械臂/相机局部坐标系，把它们排成矩阵 $R = [v_1, v_2, v_3]$ 就是**旋转矩阵（Rotation Matrix）**，求新坐标就是 $R^\top w$（因为 $R^{-1} = R^\top$！见 [Lecture 5 机器人正向运动学与刚体变换](/posts/air5023/05-robot-kinematics/)）。

---

### 4.3 正交补与直和分解（Orthogonal Complement and Direct Sum，Part 2 Slides 13–16）

设 $S$ 是内积空间 $V$ 的一个子空间。

- **正交补（Orthogonal Complement）**：空间 $V$ 中所有与 $S$ 中**每一个向量**都垂直的向量组成的集合，记作 $S^\perp$（读作 "$S$ perp"）：

$$
S^\perp = \{v \in V \mid \langle v, w \rangle = 0,\ \forall w \in S\}
$$

- **直和（Direct Sum）**：若 $V$ 中的每一个向量 $x$ 都可以**唯一**地写成 $x = v_1 + v_2$（其中 $v_1 \in S_1$，$v_2 \in S_2$），则称 $V$ 是 $S_1$ 与 $S_2$ 的直和，记作：

$$
V = S_1 \oplus S_2
$$

  *(直觉：直和 = "既不重复，也不遗漏"。两个子空间交集只有零向量 $S_1 \cap S_2 = \{\mathbf{0}\}$ 且合起来能张成整个 $V$。)*

#### 正交补的核心定理（设 $\dim(V) = n$）

1. $(\{\mathbf{0}\})^\perp = V$，且 $V^\perp = \{\mathbf{0}\}$；
2. $S^\perp$ 本身一定是 $V$ 的一个子空间；
3. **无重叠**：$S \cap S^\perp = \{\mathbf{0}\}$ *(证明：若 $x \in S \cap S^\perp$，则 $x$ 与自己垂直，$\langle x, x \rangle = 0 \implies x = \mathbf{0}$)*；
4. **维数互补**：$\dim(S) + \dim(S^\perp) = n$；
5. **正交直和分解**：$V = S \oplus S^\perp$（任何向量 $v \in V$ 都能唯一拆成"落在 $S$ 里的部分"+"垂直于 $S$ 的部分"）；
6. **双重正交补还原**：$(S^\perp)^\perp = S$（有限维空间成立）。

> [!example] 几何直觉小例子（Part 2 Slides 14, 16, 17）
> - **$\mathbb{R}^2$ 中**：若 $S = x\text{-轴}$，则 $S^\perp = y\text{-轴}$，有 $S \cap S^\perp = \{(0,0)\}$，$\mathbb{R}^2 = (x\text{-轴}) \oplus (y\text{-轴})$。
> - **$\mathbb{R}^3$ 中**：若 $S = xy\text{-平面}$（维数 2），则 $S^\perp = z\text{-轴}$（维数 1），$2 + 1 = 3$。
>   任取向量 $v = (1, 2, 3)$，它唯一地分解为：
>   $$v = \underbrace{(1, 2, 0)}_{v_1 \in S} + \underbrace{(0, 0, 3)}_{v_2 \in S^\perp}$$
>   验算垂直：$(1, 2, 0) \cdot (0, 0, 3) = 0$ $\checkmark$。

---

### 4.4 正交投影：从"一维影子"到"高维子空间投影"（Part 2 Slides 4–6, 17–20）

#### 情形 1：一个向量 $u$ 到另一个非零向量 $v$ 上的正交投影

想象正午太阳垂直照射下来，向量 $u$ 在向量 $v$ 所在直线上投下的"影子"，就是**正交投影（Orthogonal Projection）** $\operatorname{proj}_v u$。

**一步不跳的推导（Slide 4）**：
1. 影子一定沿着 $v$ 的方向，所以设 $\operatorname{proj}_v u = a v$（$a$ 是待求标量）。
2. **方法一（几何余弦法，Slide 4）**：当 $a \ge 0$ 时，影子的长度等于斜边长度乘以 $\cos\theta$：

$$
\|av\| = a\|v\| = \|u\|\cos\theta = \|u\| \cdot \frac{u \cdot v}{\|u\|\,\|v\|} = \frac{u \cdot v}{\|v\|} \implies a = \frac{u \cdot v}{\|v\|^2} = \frac{u \cdot v}{v \cdot v}
$$

3. **方法二（垂直残差法，对任意正负夹角及一般内积空间通杀！）**：
   投影的本质是"误差向量 $u - av$ 垂直于 $v$"，即：

$$
\langle u - av, v \rangle = 0 \implies \langle u, v \rangle - a\langle v, v \rangle = 0 \implies a = \frac{\langle u, v \rangle}{\langle v, v \rangle}
$$

由此得到一般内积空间中**向量到向量的正交投影公式**：

$$
\operatorname{proj}_v u = \frac{\langle u, v \rangle}{\langle v, v \rangle} v
$$

> [!example] 课件原题精解：单向量正交投影（Part 2 Slide 5）
> 在 $\mathbb{R}^3$ 中，求 $u = (6, 2, 4)$ 到 $v = (1, 2, 0)$ 上的正交投影。
> - $\langle u, v \rangle = (6)(1) + (2)(2) + (4)(0) = 10$
> - $\langle v, v \rangle = 1^2 + 2^2 + 0^2 = 5$
> - $\operatorname{proj}_v u = \frac{10}{5}(1, 2, 0) = 2(1, 2, 0) = (2, 4, 0)$
> - *(自检：残差 $u - \operatorname{proj}_v u = (4, -2, 4)$，与 $v = (1, 2, 0)$ 点积为 $4 - 4 + 0 = 0$ $\checkmark$！)*

#### 情形 2：向量 $v$ 到子空间 $S$ 上的正交投影

由直和分解 $V = S \oplus S^\perp$，任意向量 $v \in V$ 唯一分解为 $v = v_1 + v_2$（$v_1 \in S,\ v_2 \in S^\perp$）。这里 $v_1$ 就定义为 $v$ 在子空间 $S$ 上的**正交投影** $\operatorname{proj}_S v$，而残差 $v_2 = v - \operatorname{proj}_S v \in S^\perp$。

**投影计算公式（Part 2 Slides 18–19）**：

1. **若已知 $S$ 的一组标准正交基 $\{u_1, u_2, \dots, u_t\}$**：

$$
\operatorname{proj}_S v = \langle v, u_1 \rangle u_1 + \langle v, u_2 \rangle u_2 + \cdots + \langle v, u_t \rangle u_t = \sum_{i=1}^{t} \langle v, u_i \rangle u_i
$$

2. **若已知 $S$ 的一组普通正交基（未归一化）$\{w_1, w_2, \dots, w_t\}$**：

$$
\operatorname{proj}_S v = \frac{\langle v, w_1 \rangle}{\langle w_1, w_1 \rangle} w_1 + \frac{\langle v, w_2 \rangle}{\langle w_2, w_2 \rangle} w_2 + \cdots + \frac{\langle v, w_t \rangle}{\langle w_t, w_t \rangle} w_t = \sum_{i=1}^{t} \operatorname{proj}_{w_i} v
$$

*(记忆口诀：**向子空间的投影，等于分别向它的一组正交基投影再相加！** 注意：前提是基必须**互相正交**；如果基不垂直，不能直接相加！)*

**一步不跳的证明（Slide 18）**：
设 $v = v_1 + v_2$，其中 $v_1 = c_1 u_1 + \cdots + c_t u_t \in S$，$v_2 \in S^\perp$。将 $v$ 与每个 $u_i$ 取内积：

$$
\langle v, u_i \rangle = \langle c_1 u_1 + \cdots + c_t u_t + v_2, u_i \rangle = c_i \underbrace{\langle u_i, u_i \rangle}_{=1} + \underbrace{\langle v_2, u_i \rangle}_{=0} = c_i
$$

故 $v_1 = \sum_{i=1}^t \langle v, u_i \rangle u_i$。若只给正交基 $w_i$，令 $u_i = w_i / \|w_i\|$ 代入，得 $\langle v, u_i \rangle u_i = \frac{\langle v, w_i \rangle}{\|w_i\|^2} w_i = \frac{\langle v, w_i \rangle}{\langle w_i, w_i \rangle} w_i$。$\blacksquare$

> [!example] 课件原题精解 & 课件笔误勘误（Part 2 Slide 20）
> 已知 $w_1 = (0, 3, 1)$，$w_2 = (2, 0, 0)$，$v = (1, 1, 3)$，求 $v$ 到子空间 $W = \operatorname{span}\{w_1, w_2\}$ 上的正交投影。
>
> **解**：
> 1. 先检查正交性：$w_1 \cdot w_2 = (0)(2) + (3)(0) + (1)(0) = 0$，所以 $\{w_1, w_2\}$ 是 $W$ 的一组正交基！
> 2. 归一化得到标准正交基：
>    - $\|w_1\| = \sqrt{0^2 + 3^2 + 1^2} = \sqrt{10} \implies u_1 = \left(0, \frac{3}{\sqrt{10}}, \frac{1}{\sqrt{10}}\right)$
>    - $\|w_2\| = 2 \implies u_2 = (1, 0, 0)$
> 3. 计算投影：
>    - $\langle v, u_1 \rangle = (1)(0) + (1)\frac{3}{\sqrt{10}} + (3)\frac{1}{\sqrt{10}} = \frac{6}{\sqrt{10}}$
>    - $\langle v, u_2 \rangle = (1)(1) + (1)(0) + (3)(0) = 1$
>
> $$
> \operatorname{proj}_W v = \frac{6}{\sqrt{10}}\left(0, \frac{3}{\sqrt{10}}, \frac{1}{\sqrt{10}}\right) + 1 \cdot (1, 0, 0) = \left(0, \frac{18}{10}, \frac{6}{10}\right) + (1, 0, 0) = \left(1, \frac{9}{5}, \frac{3}{5}\right)
> $$
>
> > [!warning] 课件笔误提醒（Part 2 PDF 第 24 页 / Slide 20）
> > 原课件最后一行把 $\frac{6}{10} = \frac{3}{5}$ 误印成了 $\frac{3}{3}$！我们可以立刻用残差垂直性验算：
> > 残差 $v - \operatorname{proj}_W v = \left(0, -\frac{4}{5}, \frac{12}{5}\right)$，与 $w_1 = (0, 3, 1)$ 点积为 $0 - \frac{12}{5} + \frac{12}{5} = 0$ $\checkmark$！确认为 $\left(1, \frac{9}{5}, \frac{3}{5}\right)$。

---

### 4.5 最佳逼近定理（Best Approximation Theorem，Part 2 Slides 6, 21–22）

**核心问题**：给你一个空间外的点 $v$ 和一个子空间 $S$（比如一张平面），在 $S$ 里面找一个点 $u$，怎样才能离 $v$ **最近**？

**定理（最佳逼近定理）**：设 $S$ 是内积空间 $V$ 的子空间，$v \in V$。那么对 $S$ 中**任何**不同于 $\operatorname{proj}_S v$ 的向量 $u$，严格有：

$$
\|v - \operatorname{proj}_S v\| < \|v - u\|
$$

也就是说，正交投影就是子空间 $S$ 中距离 $v$ **唯一最近**的向量：

$$
\|v - \operatorname{proj}_S v\| = \min_{u \in S} \|v - u\|
$$

*(当 $S = \operatorname{span}\{w\}$ 是一维直线时，退化为 Slide 6 的特例：$d(u, \operatorname{proj}_w u) < d(u, cw)$，对任意 $c \neq \frac{\langle u, w \rangle}{\langle w, w \rangle}$。)*

**一步不跳的证明（勾股定理一击必杀）**：
记 $p = \operatorname{proj}_S v \in S$，任取 $u \in S$。将误差向量 $v - u$ 巧妙地"拆桥"为两段：

$$
v - u = \underbrace{(v - p)}_{\in S^\perp} + \underbrace{(p - u)}_{\in S}
$$

因为 $v - p$ 垂直于整个子空间 $S$，而 $p - u$ 落在 $S$ 内部，所以这两段互相垂直：$(v - p) \perp (p - u)$！
直接套用**勾股定理**：

$$
\|v - u\|^2 = \|v - p\|^2 + \|p - u\|^2 \ge \|v - p\|^2
$$

等号成立当且仅当 $\|p - u\|^2 = 0 \iff u = p = \operatorname{proj}_S v$。两边开方即证！$\blacksquare$

> [!important] 为什么这个定理是最小二乘法的灵魂？
> 把 $v$ 换成实验测得的含噪数据向量 $b$，把子空间 $S$ 换成模型所有可能预测值组成的列空间 $CS(A)$：
> **"让预测值 $Ax$ 离真实数据 $b$ 最近"** $\iff$ **"把 $b$ 垂直投影到 $CS(A)$ 上"**！第 6 节的最小二乘法不过是把这个定理翻译成矩阵语言！

---

## 5. 格拉姆-施密特正交化（The Gram–Schmidt Process）

### 5.1 痛点与直觉：手头只有一组"歪七扭八"的基怎么办？

上一节我们看到标准正交基有多爽——投影只需做加法、求坐标只需做点积。但现实中拿到的基 $B = \{v_1, v_2, \dots, v_n\}$ 几乎都是歪斜的。**格拉姆-施密特正交化（Gram–Schmidt Orthogonalization Process）**就是一台"坐标系自动矫正机"：输入任意一组线性无关的基，逐个输出一组等价的**标准正交基**！

**几何直觉（"留垂直、砍影子"，Part 2 Slide 24）**：
- 第 1 根向量 $v_1$：直接拿来当第一根基准轴，$w_1 = v_1$。
- 第 2 根向量 $v_2$：它和 $w_1$ 歪着夹角，我们算出 $v_2$ 在 $w_1$ 方向上的影子 $\operatorname{proj}_{w_1} v_2$，把它**减掉**！剩下的部分 $w_2 = v_2 - \operatorname{proj}_{w_1} v_2$ 必然严格垂直于 $w_1$！
- 第 3 根向量 $v_3$：减去它在已建平面 $S_2 = \operatorname{span}\{w_1, w_2\}$ 上的影子（即分别减去在 $w_1$ 和 $w_2$ 上的影子），剩下的 $w_3$ 同时垂直于 $w_1$ 和 $w_2$！
- 以此类推，最后把每根轴除以自身长度归一化即可。

### 5.2 两种等价算法形式（Part 2 Slides 25, 29）

#### 版本一：经典版（先全正交化，最后统一归一化，适合手算）

给定基 $B = \{v_1, v_2, \dots, v_n\}$：

$$
\begin{aligned}
w_1 &= v_1 \\
w_2 &= v_2 - \frac{\langle v_2, w_1 \rangle}{\langle w_1, w_1 \rangle} w_1 \\
w_3 &= v_3 - \frac{\langle v_3, w_1 \rangle}{\langle w_1, w_1 \rangle} w_1 - \frac{\langle v_3, w_2 \rangle}{\langle w_2, w_2 \rangle} w_2 \\
&\ \ \vdots \\
w_k &= v_k - \sum_{i=1}^{k-1} \frac{\langle v_k, w_i \rangle}{\langle w_i, w_i \rangle} w_i
\end{aligned}
$$

得到**正交基** $B' = \{w_1, w_2, \dots, w_n\}$，最后统一归一化得到**标准正交基**：

$$
u_i = \frac{w_i}{\|w_i\|}, \qquad i = 1, 2, \dots, n
$$

#### 版本二：边算边归一化版（Normalize-As-You-Go，Slide 29）

每算出一个 $w_k$ 立刻除以长度变成单位向量 $u_k$，这样后续投影公式中分母 $\langle u_i, u_i \rangle = 1$ 直接消失：

$$
\begin{aligned}
u_1 &= \frac{v_1}{\|v_1\|} \\
w_k &= v_k - \sum_{i=1}^{k-1} \langle v_k, u_i \rangle u_i, \qquad u_k = \frac{w_k}{\|w_k\|} \qquad (k = 2, \dots, n)
\end{aligned}
$$

> [!tip] 正确性归纳证明 & 工程数值稳定性
> **为什么每一步一定正交且不会变成零向量？**
> 1. 设 $w_1, \dots, w_{k-1}$ 已两两正交。对任意 $j < k$，计算 $\langle w_k, w_j \rangle = \langle v_k, w_j \rangle - \frac{\langle v_k, w_j \rangle}{\langle w_j, w_j \rangle} \langle w_j, w_j \rangle = 0$（其余 $i \neq j$ 项因 $\langle w_i, w_j \rangle = 0$ 消失），故 $w_k \perp w_j$。
> 2. 每一步减去的都是前面向量的线性组合，所以 $\operatorname{span}\{w_1, \dots, w_k\} = \operatorname{span}\{v_1, \dots, v_k\}$。因为原向量组线性无关，$v_k$ 不可能落入前面的张成空间，故 $w_k \neq \mathbf{0}$，除以 $\|w_k\|$ 永不除零！
>
> **工程彩蛋（改良版 MGS）**：在计算机浮点数运算中，经典 Gram–Schmidt 可能因舍入误差丢失正交性；数值库（如 NumPy / Eigen）通常用**修正格拉姆-施密特（Modified Gram–Schmidt, MGS）**或 Householder 反射来做 **QR 分解**（见 [Lecture 4](/posts/air5023/04-matrix-decomposition-svd/)）：把原始向量拼成矩阵 $A = [v_1, \dots, v_n]$，标准正交基拼成 $Q = [u_1, \dots, u_n]$，就能写成 $A = QR$（$R$ 为上三角矩阵）！

### 5.3 手算全流程：3 个向量的 Gram–Schmidt（Part 2 Slides 27–28）

> [!example] 课件原题精解：对 $\mathbb{R}^3$ 的基做正交化
> 给定基 $B = \{v_1, v_2, v_3\}$，其中 $v_1 = (1, 1, 0)$，$v_2 = (1, 2, 0)$，$v_3 = (0, 1, 2)$。求其对应的正交基 $B'$ 与标准正交基 $B''$。
>
> **Step 1 — 计算 $w_1$**：
> $$w_1 = v_1 = (1, 1, 0)$$
> 顺手算出它的平方长度：$w_1 \cdot w_1 = 1^2 + 1^2 + 0^2 = 2$。
>
> **Step 2 — 计算 $w_2$**：
> 先算点积：$v_2 \cdot w_1 = (1)(1) + (2)(1) + (0)(0) = 3$。
> 减去 $v_2$ 在 $w_1$ 上的投影：
> $$w_2 = v_2 - \frac{v_2 \cdot w_1}{w_1 \cdot w_1} w_1 = (1, 2, 0) - \frac{3}{2}(1, 1, 0) = \left(1 - \frac{3}{2},\ 2 - \frac{3}{2},\ 0\right) = \left(-\frac{1}{2}, \frac{1}{2}, 0\right)$$
> 顺手验算 $w_2 \cdot w_1 = -\frac{1}{2} + \frac{1}{2} + 0 = 0$ $\checkmark$！
> 再算平方长度：$w_2 \cdot w_2 = \left(-\frac{1}{2}\right)^2 + \left(\frac{1}{2}\right)^2 + 0^2 = \frac{1}{4} + \frac{1}{4} = \frac{1}{2}$。
>
> **Step 3 — 计算 $w_3$**：
> 分别算两个点积：
> - $v_3 \cdot w_1 = (0)(1) + (1)(1) + (2)(0) = 1$
> - $v_3 \cdot w_2 = (0)\left(-\frac{1}{2}\right) + (1)\left(\frac{1}{2}\right) + (2)(0) = \frac{1}{2}$
>
> 减去两个影子：
> $$
> \begin{aligned}
> w_3 &= v_3 - \frac{v_3 \cdot w_1}{w_1 \cdot w_1} w_1 - \frac{v_3 \cdot w_2}{w_2 \cdot w_2} w_2 \\
> &= (0, 1, 2) - \frac{1}{2}(1, 1, 0) - \frac{1/2}{1/2}\left(-\frac{1}{2}, \frac{1}{2}, 0\right) \\
> &= (0, 1, 2) - \left(\frac{1}{2}, \frac{1}{2}, 0\right) - \left(-\frac{1}{2}, \frac{1}{2}, 0\right) \\
> &= \left(0 - \frac{1}{2} + \frac{1}{2},\ 1 - \frac{1}{2} - \frac{1}{2},\ 2 - 0 - 0\right) = (0, 0, 2)
> \end{aligned}
> $$
>
> **得到正交基**：
> $$B' = \left\{ (1, 1, 0),\ \left(-\frac{1}{2}, \frac{1}{2}, 0\right),\ (0, 0, 2) \right\}$$
>
> **Step 4 — 统一归一化**：
> - $\|w_1\| = \sqrt{2} \implies u_1 = \left(\frac{1}{\sqrt{2}}, \frac{1}{\sqrt{2}}, 0\right)$
> - $\|w_2\| = \sqrt{1/2} = \frac{1}{\sqrt{2}} \implies u_2 = \sqrt{2}\left(-\frac{1}{2}, \frac{1}{2}, 0\right) = \left(-\frac{1}{\sqrt{2}}, \frac{1}{\sqrt{2}}, 0\right)$
> - $\|w_3\| = 2 \implies u_3 = (0, 0, 1)$
>
> **最终标准正交基**：
> $$B'' = \left\{ \left(\frac{1}{\sqrt{2}}, \frac{1}{\sqrt{2}}, 0\right),\ \left(-\frac{1}{\sqrt{2}}, \frac{1}{\sqrt{2}}, 0\right),\ (0, 0, 1) \right\}$$
> *(终极复查：两两内积全为 0，每个模长全为 1 $\checkmark$！)*

> [!warning] 手算 Gram–Schmidt 的两大高频翻车点
> 1. **漏用已算好的 $w_i$**：算 $w_3$ 时，减去的是 $v_3$ 在 **$w_1, w_2$** 上的投影，绝对不能错写成 $v_1, v_2$！
> 2. **忘记最后归一化**：题目要的是**标准正交基（Orthonormal Basis）**还是**正交基（Orthogonal Basis）**？如果忘了除以 $\|w_i\|$，只能得到正交基！

---

## 6. 最小二乘问题与正规方程（Least Squares Problems and Normal Equations）

### 6.1 痛点与直觉：为什么现实世界里的方程组几乎都"无解"？

假设你给机器人的激光雷达做直线标定，需要确定直线 $y = c_0 + c_1 x$ 的 2 个未知参数 $(c_0, c_1)$。为了抗噪声，你采集了 100 个点，列出了 100 个方程：

$$
A_{m \times n} x_{n \times 1} = b_{m \times 1} \qquad (m \gg n,\ \text{超定方程组 Over-determined System})
$$

因为传感器永远存在测量噪声，这 100 个点不可能严格共线！用线性代数的语言说：
- $Ax = b$ 有精确解（**相容 Consistent**）$\iff b \in CS(A)$（$b$ 恰好落在 $A$ 的列空间内）；
- 含噪超定方程组几乎总是 $b \notin CS(A)$（**不相容 / 矛盾方程组 Inconsistent**），**不存在**精确解！

既然无法让残差 $Ax - b = \mathbf{0}$，最自然的退而求其次就是：**找一个"最优近似解" $\hat{x}$，让模型预测值 $Ax$ 与观测值 $b$ 之间的欧氏距离（即误差平方和）达到最小！**

$$
\min_{x \in \mathbb{R}^n} \|Ax - b\|_2 \iff \min_{x \in \mathbb{R}^n} \|Ax - b\|_2^2 = \min_{x \in \mathbb{R}^n} (Ax - b)^\top (Ax - b)
$$

这就是**最小二乘问题（Least Squares Problem）**，名字里的"最小二乘"直译就是**最小化误差的平方和（Sum of Squared Errors, SSE）**。

*(为什么把范数平方？因为 $t \mapsto t^2$ 在 $t \ge 0$ 上严格递增，最小值点完全相同；同时去掉了恼人的根号，变成光滑的二次函数，既好求导又和内积直接挂钩！)*

### 6.2 四个基本子空间的正交关系（The Four Fundamental Subspaces，Part 2 Slide 32）

对任意矩阵 $A \in \mathbb{R}^{m \times n}$，它关联着四个核心子空间（详见 [Lecture 2](/posts/air5023/02-linear-algebra-i/)），它们在**输入空间 $\mathbb{R}^n$** 和**输出空间 $\mathbb{R}^m$** 中两两形成完美的正交直和！

```mermaid
flowchart LR
    subgraph Input["输入空间 R^n (Row & Null)"]
        RS["行空间 CS(A^T)<br/>维数 r"]
        NS["零空间 NS(A)<br/>维数 n - r"]
        RS ---|"互相正交 ⊥<br/>CS(A^T) ⊕ NS(A) = R^n"| NS
    end
    subgraph Output["输出空间 R^m (Column & Left Null)"]
        CS["列空间 CS(A)<br/>维数 r"]
        LNS["左零空间 NS(A^T)<br/>维数 m - r"]
        CS ---|"互相正交 ⊥<br/>CS(A) ⊕ NS(A^T) = R^m"| LNS
    end
    RS -->|"矩阵 A 映射 (一一对应)"| CS
    NS -->|"矩阵 A 映射"| Z["零向量 0"]
```

1. **输出空间 $\mathbb{R}^m$ 中**：列空间与左零空间互为正交补：

$$
CS(A) \perp NS(A^\top) \implies CS(A)^\perp = NS(A^\top), \qquad CS(A) \oplus NS(A^\top) = \mathbb{R}^m
$$

2. **输入空间 $\mathbb{R}^n$ 中**：行空间与零空间互为正交补：

$$
CS(A^\top) \perp NS(A) \implies CS(A^\top)^\perp = NS(A), \qquad CS(A^\top) \oplus NS(A) = \mathbb{R}^n
$$

**一步不跳的证明（以第 1 条为例）**：
任取 $y \in CS(A)$（必可写成 $y = Az$）和 $w \in NS(A^\top)$（满足 $A^\top w = \mathbf{0}$）。计算内积：

$$
w^\top y = w^\top (Az) = (A^\top w)^\top z = \mathbf{0}^\top z = 0
$$

因此 $CS(A)$ 中每个向量都与 $NS(A^\top)$ 中每个向量垂直！再由秩-零化度定理 $\dim(CS(A)) + \dim(NS(A^\top)) = r + (m - r) = m$，即证 $CS(A)^\perp = NS(A^\top)$。$\blacksquare$

> [!tip] 教授强推必读资源（Part 2 Slide 32）
> Prof. JI 在 Slide 32 专门标注了 *"Check this! Must read! Very helpful!"*：
> [The Art of Linear Algebra (GitHub)](https://github.com/kenjihiranabe/The-Art-of-Linear-Algebra) —— 用极佳的图解把矩阵乘法、四个基本子空间和后续的矩阵分解串成一张全景图。

### 6.3 正规方程的两种推导：几何投影法 + 微积分求导法（Part 2 Slides 34–36）

#### 推导方式一：几何投影法（最直观，永远忘不掉！）

记 $W = CS(A)$ 为 $A$ 的列空间。无论 $x$ 怎么取，$Ax$ 永远落在平面 $W$ 里。
1. 由**最佳逼近定理（§4.5）**，要让 $\|Ax - b\|_2$ 最小，$A\hat{x}$ 必须是 $b$ 在 $W = CS(A)$ 上的**正交投影**：

$$
A\hat{x} = \operatorname{proj}_{CS(A)} b
$$

2. 这等价于**残差向量（Residual Vector）** $e = b - A\hat{x}$ 必须垂直于整个列空间 $CS(A)$：

$$
b - A\hat{x} \in CS(A)^\perp = NS(A^\top)
$$

3. 落在 $A^\top$ 的零空间里，意味着用 $A^\top$ 左乘它等于零向量：

$$
A^\top (b - A\hat{x}) = \mathbf{0} \implies \boxed{\; A^\top A \hat{x} = A^\top b \;}
$$

这个 $n \times n$ 的线性方程组就叫做**正规方程（Normal Equations）**！

> [!tip] 为什么叫 "Normal" Equation？
> 英文里 **Normal** 不是"普通/正常"的意思，而是几何里的**"法线/垂直"**！因为它是从"残差向量垂直（Normal）于列空间"一步推出来的。记住这一点，公式再也不用死记硬背！

#### 推导方式二：微积分梯度归零法（代数视角互验）

> [!info]- 🔧 前置知识速补：多元函数求极值与矩阵求导公式
> - 一元函数 $f(x)$ 在极小值点处一阶导数 $f'(x) = 0$；
> - 多元函数 $J(x) = J(x_1, \dots, x_n)$ 在无约束极小值点处，对所有变量的偏导数（即**梯度 Gradient** $\nabla_x J(x)$）必须全为 0：$\nabla_x J(x) = \mathbf{0}$。
> - 两条最常用的矩阵求导法则（$x \in \mathbb{R}^n$，$c \in \mathbb{R}^n$，$M$ 为对称矩阵）：
>   1. 线性项：$\nabla_x (c^\top x) = c$
>   2. 二次型：$\nabla_x (x^\top M x) = 2Mx$（类比标量 $(mx^2)' = 2mx$！）

定义目标函数（误差平方和）：

$$
J(x) = \|Ax - b\|_2^2 = (Ax - b)^\top (Ax - b) = x^\top A^\top A x - 2 b^\top A x + b^\top b
$$

*(注：标量的转置等于自身，故 $x^\top A^\top b = (x^\top A^\top b)^\top = b^\top A x$，两项合并为 $-2(A^\top b)^\top x$。)*

对 $x$ 求梯度并令其等于零向量（注意到 $M = A^\top A$ 是对称矩阵）：

$$
\nabla_x J(x) = 2 A^\top A x - 2 A^\top b = \mathbf{0} \implies A^\top A \hat{x} = A^\top b
$$

几何直觉与微积分推导殊途同归，完全吻合！

### 6.4 解的存在唯一性与投影矩阵（Part 2 Slides 35–36）

#### 正规方程解定理

1. **永远有解（Always Consistent）**：对**任意**矩阵 $A$ 和向量 $b$，正规方程 $A^\top A \hat{x} = A^\top b$ **永远至少有一个解** *(因为 $\operatorname{proj}_{CS(A)} b$ 一定落在 $CS(A)$ 内，故必存在 $\hat{x}$ 使 $A\hat{x} = \operatorname{proj}_{CS(A)} b$)*。
2. **唯一解条件（Full Column Rank）**：如果 $A$ 的列向量**线性无关**（即**列满秩 Full Column Rank**，$\operatorname{rank}(A) = n$），则 $n \times n$ 矩阵 $A^\top A$ 是**对称正定（Symmetric Positive Definite）**且**可逆**的，此时最小二乘解唯一：

$$
\hat{x} = (A^\top A)^{-1} A^\top b
$$

**一步不跳的证明（为什么 $A$ 列满秩 $\implies A^\top A$ 正定可逆？）**：
对任意非零向量 $z \in \mathbb{R}^n$（$z \neq \mathbf{0}$）：

$$
z^\top (A^\top A) z = (Az)^\top (Az) = \|Az\|_2^2 \ge 0
$$

因为 $A$ 列满秩（列向量线性无关），$Az = \mathbf{0}$ 只有零解 $z = \mathbf{0}$。既然 $z \neq \mathbf{0}$，必有 $Az \neq \mathbf{0}$，于是 $\|Az\|_2^2 > 0$！
这就证明了 $A^\top A$ 正定（从而没有零特征值，必然可逆；也说明 $J(x)$ 是严格凸碗，驻点必是全局唯一最小值！）。$\blacksquare$

#### 投影矩阵（Projection Matrix）

把 $\hat{x} = (A^\top A)^{-1} A^\top b$ 代回 $A\hat{x}$，立刻得到 $b$ 投影到 $CS(A)$ 上的线性算子：

$$
\operatorname{proj}_{CS(A)} b = A\hat{x} = \underbrace{A(A^\top A)^{-1} A^\top}_{P} b
$$

称 $P = A(A^\top A)^{-1} A^\top \in \mathbb{R}^{m \times m}$ 为到 $CS(A)$ 的**正交投影矩阵（Orthogonal Projection Matrix）**。它有两个标志性代数性质：

1. **幂等性（Idempotent）**：$P^2 = P$ *(几何含义：把影子再投影一次，还是它自己！)*
   - 验算：$P^2 = A(A^\top A)^{-1} \underbrace{A^\top A (A^\top A)^{-1}}_{=I} A^\top = A(A^\top A)^{-1} A^\top = P$ $\checkmark$
2. **对称性（Symmetric）**：$P^\top = P$ *(几何含义：这是垂直正交投影，不是斜投影！)*
   - 验算：$P^\top = (A(A^\top A)^{-1} A^\top)^\top = A \big((A^\top A)^\top\big)^{-1} A^\top = A(A^\top A)^{-1} A^\top = P$ $\checkmark$

> [!warning] 危险陷阱：千万不要把 $(A^\top A)^{-1}$ 错拆成 $A^{-1} (A^\top)^{-1}$！
> 当 $A$ 是瘦长矩阵（$m > n$）时，$A$ 根本不是方阵，**$A^{-1}$ 压根不存在**！如果胡乱拆开，会算出 $P = A A^{-1} (A^\top)^{-1} A^\top = I$，闹出"投影等于恒等变换"的大笑话！只有当 $A$ 本身是可逆方阵时（$m=n$，此时 $CS(A)=\mathbb{R}^n$），$P$ 才等于 $I$。

### 6.5 完整手算例题：三点拟合直线与最小二乘回归（Part 2 Slides 37–41 完整补全）

> [!example] 课件核心例题 + 线性回归诠释（Slides 37–41）
> **问题背景（Slide 40）**：在平面上测得三个带噪声的数据点 $(1, 0),\ (2, 1),\ (3, 3)$，希望找一条直线 $y = c_0 + c_1 x$ 来"最佳拟合"这三个点（即**最小二乘线性回归分析 Least Squares Regression Analysis**）。
>
> **Step 1 — 建立超定线性方程组**：
> 把三个点分别代入直线方程 $y = c_0 + c_1 x$：
> $$
> \begin{cases}
> c_0 + 1 \cdot c_1 = 0 \\
> c_0 + 2 \cdot c_1 = 1 \\
> c_0 + 3 \cdot c_1 = 3
> \end{cases}
> \implies
> \underbrace{\begin{bmatrix} 1 & 1 \\ 1 & 2 \\ 1 & 3 \end{bmatrix}}_{A\ (\text{回归中记作 } X)}
> \underbrace{\begin{bmatrix} c_0 \\ c_1 \end{bmatrix}}_{x\ (\text{记作 } C)}
> =
> \underbrace{\begin{bmatrix} 0 \\ 1 \\ 3 \end{bmatrix}}_{b\ (\text{记作 } Y)}
> $$
> *(显然三个点不共线：前两点斜率为 1，后两点斜率为 2，故方程组无精确解！)*
>
> **Step 2 — 构造正规方程 $A^\top A \hat{x} = A^\top b$**：
> $$
> A^\top A = \begin{bmatrix} 1 & 1 & 1 \\ 1 & 2 & 3 \end{bmatrix} \begin{bmatrix} 1 & 1 \\ 1 & 2 \\ 1 & 3 \end{bmatrix} = \begin{bmatrix} 1+1+1 & 1+2+3 \\ 1+2+3 & 1+4+9 \end{bmatrix} = \begin{bmatrix} 3 & 6 \\ 6 & 14 \end{bmatrix}
> $$
> $$
> A^\top b = \begin{bmatrix} 1 & 1 & 1 \\ 1 & 2 & 3 \end{bmatrix} \begin{bmatrix} 0 \\ 1 \\ 3 \end{bmatrix} = \begin{bmatrix} 0+1+3 \\ 0+2+9 \end{bmatrix} = \begin{bmatrix} 4 \\ 11 \end{bmatrix}
> $$
> 正规方程为：
> $$
> \begin{bmatrix} 3 & 6 \\ 6 & 14 \end{bmatrix} \begin{bmatrix} \hat{c}_0 \\ \hat{c}_1 \end{bmatrix} = \begin{bmatrix} 4 \\ 11 \end{bmatrix}
> $$
>
> **Step 3 — 求解唯一最小二乘解**：
> 行列式 $\det(A^\top A) = 3 \times 14 - 6 \times 6 = 42 - 36 = 6 \neq 0$（确认列满秩可逆！），二阶逆矩阵为：
> $$
> (A^\top A)^{-1} = \frac{1}{6} \begin{bmatrix} 14 & -6 \\ -6 & 3 \end{bmatrix}
> $$
> 解得参数：
> $$
> \hat{x} = \begin{bmatrix} \hat{c}_0 \\ \hat{c}_1 \end{bmatrix} = \frac{1}{6} \begin{bmatrix} 14 & -6 \\ -6 & 3 \end{bmatrix} \begin{bmatrix} 4 \\ 11 \end{bmatrix} = \frac{1}{6} \begin{bmatrix} 56 - 66 \\ -24 + 33 \end{bmatrix} = \frac{1}{6} \begin{bmatrix} -10 \\ 9 \end{bmatrix} = \begin{bmatrix} -\frac{5}{3} \\[4pt] \frac{3}{2} \end{bmatrix}
> $$
> 所以最佳拟合直线为：
> $$y = -\frac{5}{3} + \frac{3}{2} x$$
>
> **Step 4 — 计算正交投影（模型预测值）与残差向量（Slides 39 & 41）**：
> $$
> \operatorname{proj}_{CS(A)} b = A\hat{x} = \begin{bmatrix} 1 & 1 \\ 1 & 2 \\ 1 & 3 \end{bmatrix} \begin{bmatrix} -\frac{5}{3} \\[4pt] \frac{3}{2} \end{bmatrix} = \begin{bmatrix} -\frac{1}{6} \\[4pt] \frac{8}{6} \\[4pt] \frac{17}{6} \end{bmatrix} = \begin{bmatrix} -\frac{1}{6} \\[4pt] \frac{4}{3} \\[4pt] \frac{17}{6} \end{bmatrix}
> $$
> 引入误差项 $E = b - A\hat{x}$，则精确回归模型写成 $Y = X\hat{C} + E$：
> $$
> \begin{bmatrix} 0 \\ 1 \\ 3 \end{bmatrix} = \begin{bmatrix} 1 & 1 \\ 1 & 2 \\ 1 & 3 \end{bmatrix} \begin{bmatrix} -5/3 \\ 3/2 \end{bmatrix} + \underbrace{\begin{bmatrix} 1/6 \\ -1/3 \\ 1/6 \end{bmatrix}}_{E}
> $$
>
> **Step 5 — 最小化后的误差平方和（SSE）与正交性验算（Slide 41）**：
> - **最小误差平方和**：
>   $$E^\top E = \begin{bmatrix} \frac{1}{6} & -\frac{1}{3} & \frac{1}{6} \end{bmatrix} \begin{bmatrix} \frac{1}{6} \\ -\frac{1}{3} \\ \frac{1}{6} \end{bmatrix} = \frac{1}{36} + \frac{4}{36} + \frac{1}{36} = \frac{6}{36} = \frac{1}{6}$$
> - **最短欧氏距离**：$\|Y - X\hat{C}\|_2 = \sqrt{E^\top E} = \sqrt{\frac{1}{6}}$。
> - **黄金正交验算**（检验 $E \perp CS(A)$）：
>   $$A^\top E = \begin{bmatrix} 1 & 1 & 1 \\ 1 & 2 & 3 \end{bmatrix} \begin{bmatrix} 1/6 \\ -1/3 \\ 1/6 \end{bmatrix} = \begin{bmatrix} \frac{1}{6} - \frac{2}{6} + \frac{1}{6} \\[4pt] \frac{1}{6} - \frac{4}{6} + \frac{3}{6} \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix} \quad \checkmark$$
>   *(提示：你也可以先用 Gram–Schmidt 把 $A$ 的两列正交化，再直接投影，结果分毫不差！)*

---

## 7. 进阶延伸：加权最小二乘、函数空间逼近与机器人实战

### 7.1 加权最小二乘法（Weighted Least Squares, WLS）

**痛点与直觉**：在普通最小二乘法中，我们默认所有观测方程 $b_1, b_2, \dots, b_m$ 的可信度完全一样。但在机器人多传感器融合中，一台高精度激光雷达的误差只有 1 mm，而一个廉价超声波传感器的误差高达 5 cm——如果给它们同等话语权，高精度数据就会被低精度噪声带偏！

**数学工具**：还记得第 3 节讲过的**加权内积（Weighted Inner Product）**吗？引入对称正定权重矩阵 $W = \operatorname{diag}(w_1, w_2, \dots, w_m) \succ 0$（统计最优选择是误差方差的倒数 $w_i = 1 / \sigma_i^2$，即**信息矩阵** $\Sigma^{-1}$），最小化**加权误差平方和**：

$$
\min_{x} \|Ax - b\|_W^2 = \min_x (Ax - b)^\top W (Ax - b) = \min_x \sum_{i=1}^m w_i (a_i^\top x - b_i)^2
$$

**一步不跳的推导**：
对目标函数 $J_W(x) = x^\top (A^\top W A) x - 2 b^\top W A x + b^\top W b$ 求梯度并令其为 $\mathbf{0}$：

$$
2 A^\top W A \hat{x} - 2 A^\top W b = \mathbf{0} \implies \boxed{\; A^\top W A \hat{x} = A^\top W b \;}
$$

当 $A$ 列满秩且 $W \succ 0$ 时，$A^\top W A$ 正定可逆，唯一解为：

$$
\hat{x}_{\text{WLS}} = (A^\top W A)^{-1} A^\top W b
$$

*(也可以等价地写成变量替换：令 $\tilde{A} = W^{1/2} A,\ \tilde{b} = W^{1/2} b$，WLS 就立刻化归成标准最小二乘 $\min_x \|\tilde{A} x - \tilde{b}\|_2^2$！)*

### 7.2 函数空间与信号逼近（Function Spaces & Signal Approximation）

前面我们学的所有投影、Gram–Schmidt 和最佳逼近定理，不仅适用于 $\mathbb{R}^n$ 中的箭头，还**一字不差地适用于连续函数空间 $C[a, b]$ 和希尔伯特空间 $L_2[a, b]$**！

在函数空间 $C[a, b]$ 中定义**积分内积**：

$$
\langle f, g \rangle = \int_a^b f(t) g(t) \, dt, \qquad \|f\|_2 = \sqrt{\int_a^b f(t)^2 \, dt}
$$

那么"用一组简单基函数（如多项式或正弦/余弦波）去最佳逼近一条复杂的机器人轨迹信号 $f(t)$"，数学上就是把 $f(t)$ **正交投影**到基函数张成的子空间上！

- **正交多项式逼近（勒让德多项式 Legendre Polynomials）**：在 $[-1, 1]$ 上对 $\{1, t, t^2, \dots\}$ 使用 **Gram–Schmidt 正交化**（用积分内积 $\int_{-1}^1 f(t)g(t)\,dt$），就能自动算出大名鼎鼎的勒让德正交多项式 $\{1,\ t,\ t^2 - \frac{1}{3},\ \dots\}$！
- **傅里叶级数（Fourier Series）**：在 $[-\pi, \pi]$ 上，三角函数族 $\{1, \cos t, \sin t, \cos 2t, \sin 2t, \dots\}$ 在积分内积下**两两正交**！一个周期信号的傅里叶系数，本质上就是它在各个正交正弦/余弦基上的**正交投影坐标** $\frac{\langle f, \phi_k \rangle}{\langle \phi_k, \phi_k \rangle}$！

> [!example] 手算小例子：用一次直线 $g(t) = c_0 + c_1 t$ 在 $[-1, 1]$ 上最佳逼近 $f(t) = t^2$
> 1. 先检查基 $\{1, t\}$ 在积分内积下是否正交：
>    $$\langle 1, t \rangle = \int_{-1}^1 1 \cdot t \, dt = \left[\frac{t^2}{2}\right]_{-1}^1 = 0 \quad (\text{天然正交！})$$
> 2. 直接套用正交基投影公式：
>    - $\langle 1, 1 \rangle = \int_{-1}^1 1 \, dt = 2$，$\langle t^2, 1 \rangle = \int_{-1}^1 t^2 \, dt = \left[\frac{t^3}{3}\right]_{-1}^1 = \frac{2}{3}$
>    - $\langle t, t \rangle = \int_{-1}^1 t^2 \, dt = \frac{2}{3}$，$\langle t^2, t \rangle = \int_{-1}^1 t^3 \, dt = 0$
> 3. 投影结果：
>    $$g^*(t) = \frac{\langle t^2, 1 \rangle}{\langle 1, 1 \rangle} \cdot 1 + \frac{\langle t^2, t \rangle}{\langle t, t \rangle} \cdot t = \frac{2/3}{2} \cdot 1 + 0 \cdot t = \frac{1}{3}$$
>
> 结论：在 $[-1, 1]$ 上，距离抛物线 $f(t) = t^2$ 均方误差最小的一次函数就是水平线 $g^*(t) = \frac{1}{3}$！而残差 $t^2 - \frac{1}{3}$ 恰好就是二次勒让德多项式，与 $\{1, t\}$ 严格正交！

### 7.3 机器人学全景关联（Bridge to Robotics & Upcoming Lectures）

| 机器人/后续课程主题 | 对应本讲的核心概念 | 一句话揭秘本质 |
| :--- | :--- | :--- |
| **传感器标定与直线/平面拟合** | 最小二乘法 $A^\top A \hat{x} = A^\top b$ | 用大量含噪观测超定求解相机内参、IMU 零偏、激光点云平面 |
| **多传感器融合 / SLAM 后端** | 加权最小二乘法 $(A^\top W A)\hat{x} = A^\top W b$ | 按传感器协方差逆矩阵 $W = \Sigma^{-1}$ 给不同观测分配信任权重 |
| **点云配准（ICP）与刚体姿态** | 欧氏距离、正交矩阵、[Lecture 5](/posts/air5023/05-robot-kinematics/) | 旋转矩阵 $R$ 的列构成标准正交基，保持内积和长度不变（等距变换） |
| **QR 分解与奇异值分解（SVD）** | Gram–Schmidt 正交化、四个基本子空间、[Lecture 4](/posts/air5023/04-matrix-decomposition-svd/) | Gram–Schmidt 直接导出 $A=QR$；SVD 为四个基本子空间一次性提供最完美的标准正交基 |
| **逆运动学与伪逆（Pseudoinverse）** | 最小二乘解、列满秩条件、[Lecture 6](/posts/air5023/06-inverse-kinematics/) | 求解机械臂速度方程 $J \Delta q = \Delta r$ 时，左伪逆 $J^+ = (J^\top J)^{-1}J^\top$ 就是最小二乘解；秩亏时改用 SVD 伪逆与阻尼最小二乘（DLS） |

---

## 8. 期末速查：核心公式表与易错点对照

### 8.1 核心公式速查表

| 编号 | 模块 | 核心公式 | 使用前提 / 备注 |
| :---: | :--- | :--- | :--- |
| 1 | **$p$-范数（离散）** | $\|x\|_p = \left(\sum_{i=1}^n \lvert x_i \rvert^p\right)^{1/p}$，$\|x\|_\infty = \max_i \lvert x_i \rvert$ | $1 \le p < \infty$ |
| 2 | **$L_p$ 范数（连续）** | $\|f\|_p = \left(\int_a^b \lvert f(t) \rvert^p \, dt\right)^{1/p}$ | $f \in C[a, b]$ |
| 3 | **诱导范数与距离** | $\|x\| = \sqrt{\langle x, x \rangle}$，$d(x, y) = \|x - y\|$ | 任意内积空间 |
| 4 | **柯西-施瓦茨不等式** | $\lvert \langle x, y \rangle \rvert \le \|x\|\,\|y\|$ | 等号成立 $\iff x, y$ 线性相关 |
| 5 | **向量夹角（实空间）** | $\cos\theta = \dfrac{\langle u, v \rangle}{\|u\|\,\|v\|},\ \theta \in [0, \pi]$ | $u \neq \mathbf{0},\ v \neq \mathbf{0}$ |
| 6 | **勾股定理** | $\|u + v\|^2 = \|u\|^2 + \|v\|^2 \iff u \perp v$ | 实内积空间 |
| 7 | **标准正交基坐标** | $w = \sum_{i=1}^n \langle w, v_i \rangle v_i$ | $\{v_i\}$ 为标准正交基 |
| 8 | **正交直和分解** | $V = S \oplus S^\perp$，$\dim(S) + \dim(S^\perp) = \dim(V)$ | 有限维内积空间 |
| 9 | **子空间正交投影** | $\operatorname{proj}_S v = \sum_{i=1}^t \langle v, u_i \rangle u_i = \sum_{i=1}^t \dfrac{\langle v, w_i \rangle}{\langle w_i, w_i \rangle} w_i$ | $\{u_i\}$ 标准正交；$\{w_i\}$ 正交 |
| 10 | **Gram–Schmidt 正交化** | $w_k = v_k - \sum_{i=1}^{k-1} \dfrac{\langle v_k, w_i \rangle}{\langle w_i, w_i \rangle} w_i$，$u_k = \dfrac{w_k}{\|w_k\|}$ | $\{v_k\}$ 线性无关 |
| 11 | **四个基本子空间** | $CS(A) \oplus NS(A^\top) = \mathbb{R}^m$，$CS(A^\top) \oplus NS(A) = \mathbb{R}^n$ | 任意 $A \in \mathbb{R}^{m \times n}$ |
| 12 | **正规方程与投影矩阵** | $A^\top A \hat{x} = A^\top b$；$\hat{x} = (A^\top A)^{-1} A^\top b$；$P = A(A^\top A)^{-1} A^\top$ | 求逆需 $A$ 列满秩；$P^2=P,\ P^\top=P$ |
| 13 | **加权最小二乘** | $A^\top W A \hat{x} = A^\top W b$；$\hat{x}_{\text{WLS}} = (A^\top W A)^{-1} A^\top W b$ | $W \succ 0$，$A$ 列满秩 |

### 8.2 高频易错点对照表

| 常见错误 | 为什么错？ | 正确做法 |
| :--- | :--- | :--- |
| 在复空间 $\mathbb{C}^n$ 用 $\langle x, y \rangle = x^\top y$ | 违背正定性（如 $v=(1,i)^\top$ 算出 $v^\top v = 0$） | 必须对一侧取复共轭：$\langle x, y \rangle = y^H x = \sum x_i \overline{y_i}$ |
| 以为任何范数都来自某个内积 | $L_1, L_\infty$ 范数不满足平行四边形法则 | 记住：内积 $\implies$ 范数成立，反之不成立 |
| 用普通非正交基直接写 $\operatorname{proj}_S v = \sum \frac{\langle v, v_i\rangle}{\langle v_i, v_i\rangle} v_i$ | 非正交基之间存在重叠投影，直接相加会重复计算 | 必须先用 Gram–Schmidt 正交化，或用矩阵投影 $P = A(A^\top A)^{-1} A^\top$ |
| Gram–Schmidt 算完 $w_k$ 忘了除以 $\|w_k\|$ | 只得到了正交基，未达到单位长度要求 | 每步结束或最后统一归一化 $u_k = w_k / \|w_k\|$ |
| 不检查秩直接写 $\hat{x} = (A^\top A)^{-1} A^\top b$ | 若 $A$ 列不满秩，$A^\top A$ 奇异不可逆 | 先确认 $\operatorname{rank}(A) = n$；秩亏时改用 SVD 伪逆 $A^+ b$ |
| 把 $(A^\top A)^{-1}$ 拆成 $A^{-1} (A^\top)^{-1}$ | 长方形矩阵 $A$ 根本没有逆矩阵 | 绝不乱拆！保留整体 $(A^\top A)^{-1}$ |
| 混淆 $NS(A)$ 与 $NS(A^\top)$ | 它们分别住在输入空间 $\mathbb{R}^n$ 和输出空间 $\mathbb{R}^m$ | 牢记残差 $b - A\hat{x} \in \mathbb{R}^m$，它垂直于列空间 $CS(A)$，故落在 $NS(A^\top)$ |

---

## 9. 零基础自测思考题（Self-Check Quiz）

**Q1（范数与内积概念辨析）**：在 $\mathbb{R}^2$ 上，函数 $f(u, v) = u_1 v_1 + 3 u_2 v_2$ 和 $g(u, v) = u_1 v_1 - u_2 v_2$ 哪一个是合法的内积？能否找到一个内积诱导 $L_1$ 范数 $\|x\|_1 = \lvert x_1 \rvert + \lvert x_2 \rvert$？

> [!faq]- 点击查看解析
> 1. **$f(u, v)$ 是合法内积**：它对称、线性，且 $f(v, v) = v_1^2 + 3 v_2^2 \ge 0$，仅当 $v = (0,0)$ 时等于 0。
> 2. **$g(u, v)$ 不是内积**：取 $v = (0, 1)$，得 $g(v, v) = -1 < 0$（或取 $v = (1, 1)$ 得 $g(v, v) = 0$ 但 $v \neq \mathbf{0}$），违背正定性。
> 3. **不能用任何内积诱导 $L_1$ 范数**：用平行四边形法则检验，取 $x=(1,0),\ y=(0,1)$：
>    - $\|x+y\|_1^2 + \|x-y\|_1^2 = 2^2 + 2^2 = 8$
>    - $2\|x\|_1^2 + 2\|y\|_1^2 = 2(1^2) + 2(1^2) = 4 \neq 8$
>    不满足平行四边形法则，故 $L_1$ 范数无法由任何内积诱导。

**Q2（复内积小坑）**：在 $\mathbb{C}^2$ 上采用本讲标准内积 $\langle x, y \rangle = x_1 \overline{y_1} + x_2 \overline{y_2}$。设 $x = (1, i)^\top$，$y = (i, 1)^\top$，计算 $\langle x, y \rangle$、$\langle y, x \rangle$、$\|x\|$，并判断 $x$ 与 $y$ 是否正交。

> [!faq]- 点击查看解析
> - $\langle x, y \rangle = (1)\overline{i} + (i)\overline{1} = 1(-i) + i(1) = -i + i = 0$。
> - $\langle y, x \rangle = \overline{\langle x, y \rangle} = \overline{0} = 0$。
> - $\|x\| = \sqrt{\langle x, x \rangle} = \sqrt{1 \cdot 1 + i(-i)} = \sqrt{2}$。
> - 因为 $\langle x, y \rangle = 0$，所以 $x$ 与 $y$ **正交**！*(注意：如果忘了取复共轭，错算成 $1\cdot i + i\cdot 1 = 2i \neq 0$，就会得出完全错误的结论！)*

**Q3（手算 Gram–Schmidt）**：在 $\mathbb{R}^3$ 中，对线性无关向量组 $v_1 = (1, 0, 1)^\top$，$v_2 = (1, 1, 1)^\top$ 进行 Gram–Schmidt 正交化，求张成子空间 $S = \operatorname{span}\{v_1, v_2\}$ 的一组标准正交基，并求 $b = (0, 2, 2)^\top$ 到 $S$ 上的正交投影。

> [!faq]- 点击查看解析
> 1. **正交化**：
>    - $w_1 = v_1 = (1, 0, 1)^\top$，$w_1 \cdot w_1 = 2$。
>    - $v_2 \cdot w_1 = 1 + 0 + 1 = 2$，故
>      $$w_2 = v_2 - \frac{2}{2} w_1 = (1, 1, 1)^\top - (1, 0, 1)^\top = (0, 1, 0)^\top$$
> 2. **归一化**：
>    $$u_1 = \left(\frac{1}{\sqrt{2}}, 0, \frac{1}{\sqrt{2}}\right)^\top, \qquad u_2 = (0, 1, 0)^\top$$
> 3. **求投影**：
>    - $\langle b, u_1 \rangle = \frac{2}{\sqrt{2}} = \sqrt{2}$，$\langle b, u_2 \rangle = 2$
>    - $\operatorname{proj}_S b = \sqrt{2}\left(\frac{1}{\sqrt{2}}, 0, \frac{1}{\sqrt{2}}\right)^\top + 2(0, 1, 0)^\top = (1, 2, 1)^\top$
>    - *(验算：残差 $b - \operatorname{proj}_S b = (-1, 0, 1)^\top$，与 $u_1, u_2$ 内积均为 0 $\checkmark$！)*

**Q4（几何直觉：为什么残差必垂直于列空间？）**：小明做完最小二乘直线拟合 $A\hat{x} \approx b$ 后，把算出来的残差向量 $e = b - A\hat{x}$ 拿去和矩阵 $A$ 的第一列做点积，结果等于 $0.5$。不需要看他的计算过程，你能直接断定他算错了吗？为什么？

> [!faq]- 点击查看解析
> **能！百分百算错了！**
> 根据正规方程 $A^\top (b - A\hat{x}) = \mathbf{0}$，展开来看就是 $A$ 的**每一列**与残差向量 $e$ 的点积都必须严格等于 $0$（几何上表示残差 $e$ 垂直于列空间 $CS(A)$）。如果残差与第一列的点积为 $0.5 \neq 0$，说明沿着第一列方向再稍微移动一点点，还能把误差 $\|Ax - b\|_2$ 变得更小，因此小明的 $\hat{x}$ 绝不是最小二乘解！
> *(小推论：在带截距项 $c_0$ 的线性回归中，$A$ 的第一列全是 1，这意味着所有数据点的拟合残差之和 $\sum e_i$ 必定严格为 0！)*

**Q5（投影矩阵的几何意义）**：如果一个 $m \times m$ 的投影矩阵 $P$ 满足 $P^2 = P$ 且 $P^\top = P$，那么矩阵 $I - P$ 也满足这两个性质吗？$I - P$ 把任意向量 $b$ 投影到了哪里？

> [!faq]- 点击查看解析
> **是的！$I - P$ 同样是正交投影矩阵，它把 $b$ 投影到了正交补空间 $S^\perp$ 上（即直接算出残差向量 $e = b - Pb = (I - P)b$）！**
> 验算：
> - 幂等性：$(I - P)^2 = I - 2P + P^2 = I - 2P + P = I - P$ $\checkmark$
> - 对称性：$(I - P)^\top = I^\top - P^\top = I - P$ $\checkmark$
> - 且 $P(I - P) = P - P^2 = \mathbf{0}$，印证了投影向量 $Pb$ 与残差向量 $(I-P)b$ 永远互相垂直！

---

## 10. 中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
| :--- | :--- | :--- |
| Norm | 范数 | 衡量向量或函数"大小/长度"的抽象尺子，满足非负、三角不等式与绝对齐次性 |
| Normed Space | 赋范空间 | 配备了范数（尺子）的向量空间 |
| Euclidean Norm / $L_2$-Norm | 欧几里得范数 / 2-范数 | 坐标平方和再开根号，即我们最熟悉的直线长度 |
| Manhattan Distance / $L_1$-Norm | 曼哈顿距离 / 1-范数 | 各坐标差值绝对值之和，像沿着城市网格街道走出的距离 |
| Max-Norm / Sup-Norm / $L_\infty$-Norm | 极大值范数 / 无穷范数 | 取所有分量绝对值里的最大者，用于衡量峰值误差 |
| Unit Vector & Normalization | 单位向量与归一化 | 长度为 1 的向量；把非零向量除以自身长度变成同向单位向量的操作 |
| Dot Product | 点积 | $\mathbb{R}^n$ 中的标准内积，对应分量相乘再求和，返回一个标量 |
| Inner Product | 内积 | 推广到一般实/复空间和函数空间的"广义点积"，同时赋予空间长度与夹角 |
| Inner Product Space | 内积空间 | 配备了内积（既有尺子又有量角器）的向量空间 |
| Conjugate Symmetry | 共轭对称性 | 复内积交换两参数位置时需取复共轭：$\langle x,y\rangle = \overline{\langle y,x\rangle}$ |
| Positive Definiteness | 正定性 | 任何非零向量与自身的内积严格大于 0，保证长度不为负且非零向量长度非零 |
| Induced Norm | 诱导范数 | 直接由内积生出来的范数：$\|x\| = \sqrt{\langle x, x\rangle}$ |
| Cauchy–Schwarz Inequality | 柯西-施瓦茨不等式 | $\lvert \langle x, y \rangle \rvert \le \|x\|\,\|y\|$，它是高维夹角和三角不等式的基石 |
| Triangle Inequality | 三角不等式 | $\|x + y\| \le \|x\| + \|y\|$，任意两步合起来的直线距离不超过两段路程之和 |
| Hilbert Space | 希尔伯特空间 | "没有漏洞"（完备）的内积空间，所有有限维内积空间和 $L_2[a,b]$ 都是希尔伯特空间 |
| Orthogonality | 正交性 | 两向量内积为 0（$\langle x, y \rangle = 0$），代表几何上互相垂直、分量互不干扰 |
| Orthonormal Basis | 标准正交基 | 既两两垂直又全是单位长度的基，在此基下求坐标只需做点积无需逆矩阵 |
| Orthogonal Complement | 正交补 | 空间中所有与子空间 $S$ 全部向量都垂直的向量组成的子空间 $S^\perp$ |
| Direct Sum | 直和 | $V = S \oplus S^\perp$，表示空间中每个向量都能无重复、无遗漏地唯一拆成两部分之和 |
| Orthogonal Projection | 正交投影 | 把向量垂直"拍"到目标子空间上得到的影子，残差与该子空间垂直 |
| Best Approximation Theorem | 最佳逼近定理 | 子空间里离目标向量最近的点，唯一且必然是它的正交投影 |
| Gram–Schmidt Orthogonalization | 格拉姆-施密特正交化 | 通过"逐个减去在已建正交轴上的影子并归一化"，把歪斜基变成标准正交基的算法 |
| Fundamental Subspaces | 四个基本子空间 | 列空间、行空间、零空间与左零空间，在输入和输出空间中两两正交直和 |
| Least Squares Problem | 最小二乘问题 | 当超定方程组 $Ax=b$ 无解时，寻找使误差平方和 $\|Ax-b\|_2^2$ 最小的近似解 |
| Normal Equations | 正规方程 | $A^\top A \hat{x} = A^\top b$，由"残差垂直（Normal）于列空间"导出的最小二乘求解方程 |
| Projection Matrix | 投影矩阵 | $P = A(A^\top A)^{-1} A^\top$，满足幂等（$P^2=P$）与对称（$P^\top=P$）的线性投影算子 |
| Residual Vector | 残差向量 | 观测值与模型预测值之差 $e = b - A\hat{x}$，在最优解处必垂直于列空间 $CS(A)$ |
| Weighted Least Squares (WLS) | 加权最小二乘法 | 按传感器精度/权重矩阵 $W \succ 0$ 最小化加权平方误差，解为 $(A^\top W A)^{-1}A^\top W b$ |
