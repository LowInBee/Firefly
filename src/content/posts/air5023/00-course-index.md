---
title: "AIR5023 / AIR6023 机器人数学基础"
published: 2026-09-01
description: "CUHK(SZ) 2026-2027 Term 1 Math Fundamentals for Robotics 课程总览、学习路线、勘误汇总与双语术语总表，共 10 讲零基础中文笔记。"
tags: ["CUHKSZ","AIR5023","Robotics-Math","MOC","Course-Index"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 0
hideInHome: false
draft: false
---
# 📚 AIR5023 / AIR6023 机器人数学基础（Math Fundamentals for Robotics）课程总览

> [!abstract] 本笔记库使用说明
> - **适用课程**：CUHK(SZ) 研究生课程 *AIR5023 / AIR6023 Math Fundamentals for Robotics*（授课教师：Prof. Xiaoqiang JI 季晓强教授）
> - **内容来源**：全部 10 讲笔记均已完成公式核对与勘误纠偏（博客仅展示整理后的笔记正文，不附带原始课件文件）。
> - **编写风格**：**中文为主 + 关键术语中英双语**（格式：`中文术语（English Term）`），**所有知识点从零基础教起**——每个核心概念均配有生活/机器人直觉、折叠式前置知识速补（`> [!info]-`）、一步不跳的手算推导、考场避坑清单与折叠详解自测题（`> [!faq]-`）。

---

## 1. 全课程知识依赖全景图（Knowledge Dependency Map）

整门课并非东一榔头西一棒子的零散数学，而是一条**从底层代数地基 → 空间几何建模 → 力学与控制 → 噪声估计与概率推断**的严密逻辑链：

```mermaid
graph TD
    L1["Lecture 1: 导论与数学证明<br>(五大证明法、数学词汇、符号读法)"] --> L2["Lecture 2: 线性代数 I<br>(域、向量空间、基变换、特征值、秩)"]
    L2 --> L3["Lecture 3: 线性代数 II<br>(范数、内积、正交投影、Gram-Schmidt、最小二乘)"]
    L3 --> L4["Lecture 4: 矩阵分解与 SVD<br>(LU / QR / Cholesky / 谱分解 / SVD)"]

    L2 --> L5["Lecture 5: 正向运动学 FK<br>(SO(3) 旋转、SE(3) 齐次变换、D-H 参数)"]
    L4 --> L6["Lecture 6: 逆向运动学 IK<br>(解析解、雅可比、奇异点、SVD 伪逆、DLS)"]
    L5 --> L6

    L5 --> L7["Lecture 7: 机器人动力学<br>(虚功 τ=JᵀF、惯性张量、牛顿-欧拉、拉格朗日)"]
    L6 --> L7
    L4 --> L7

    L7 --> L8["Lecture 8: 机器人控制<br>(二阶阻尼系统、PID、计算力矩、李雅普诺夫稳定)"]
    L2 --> L8

    L8 --> L9["Lecture 9: 能观性与龙伯格观测器<br>(状态空间、能观性矩阵、对偶性、Luenberger、分离原理)"]
    L2 --> L9

    L9 --> L10["Lecture 10: 全维观测器与概率估计<br>(极点配置、工程不可观、贝叶斯、多元高斯 → 卡尔曼滤波)"]
    L4 --> L10
```

---

## 2. 零基础 10 讲导航与核心公式总览（Lecture Directory）

| 讲次 | 笔记直达链接 | 核心主题（中英双语） | 最关键的一条“镇讲公式” |
|---|---|---|---|
| **Lec 1** | [01. 导论与数学证明](/posts/air5023/01-intro/) | 课程定位、三大支柱、符号读法、五大数学证明法 | $(p\Rightarrow q) \equiv (\sim q \Rightarrow \sim p)$ |
| **Lec 2** | [02. 线性代数 I](/posts/air5023/02-linear-algebra-i/) | 域、向量空间、子空间、线性无关、基变换、特征值与对角化 | $[x]_{\bar u}=P[x]_u,\;\; Av=\lambda v,\;\; A=P\Lambda P^{-1}$ |
| **Lec 3** | [03. 线性代数 II](/posts/air5023/03-linear-algebra-ii/) | 范数、内积空间、正交投影、Gram–Schmidt、最小二乘与正规方程 | $A^\top A \hat{x} = A^\top b$ |
| **Lec 4** | [04. 矩阵分解与 SVD](/posts/air5023/04-matrix-decomposition-svd/) | LU、QR、Cholesky / $LDL^\top$、谱分解与奇异值分解（SVD） | $A = U\Sigma V^\top,\;\; A^+ = V\Sigma^+ U^\top$ |
| **Lec 5** | [05. 机器人正向运动学](/posts/air5023/05-robot-kinematics/) | 旋转矩阵 $SO(3)$、欧拉角、齐次变换 $SE(3)$、左乘/右乘、D-H 参数法 | ${}^0T_n = \prod {} ^{i-1}T_i,\;\; T^{-1}=\begin{bmatrix}R^\top & -R^\top p\\0^\top & 1\end{bmatrix}$ |
| **Lec 6** | [06. 逆向运动学与数值 IK](/posts/air5023/06-inverse-kinematics/) | 工作空间、多解、解析/几何解、Pieper 准则、雅可比、奇异点与 DLS | $\dot{x} = J(q)\dot{q},\;\; \Delta q = J^\top(JJ^\top + \lambda^2 I)^{-1}\Delta x$ |
| **Lec 7** | [07. 机器人动力学](/posts/air5023/07-dynamics/) | 虚功原理、输运定理、惯性张量、牛顿-欧拉递推与拉格朗日方程 | $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$ |
| **Lec 8** | [08. 机器人控制](/posts/air5023/08-robot-control/) | 视觉伺服、二阶系统三阻尼、PID、控制律划分、计算力矩与李雅普诺夫 | $\tau = M(q)(\ddot{q}_d + K_v \dot{e} + K_p e) + V + G$ |
| **Lec 9** | [09. 能观性与观测器](/posts/air5023/09-observers/) | 状态空间、能观性矩阵、对偶性、格拉姆椭球、PBH、龙伯格与分离原理 | $\dot{\hat{x}}=A\hat{x}+Bu+L(\hat{y}-y),\;\; \dot{e}=(A+LC)e$ |
| **Lec 10** | [10. 状态观测器与概率估计](/posts/air5023/10-state-observer/) | 全维观测器极点配置、汽轮机案例、随机噪声模型、贝叶斯与多元高斯 | $p(x\mid y)=\dfrac{p(y\mid x)p(x)}{p(y)},\;\; \mathcal{N}(\mu,\Sigma)$ |

---

## 3. 零基础分阶段复习路线（Study Roadmap）

> [!tip] 四阶段高效通关策略
> - **第一阶段：打牢数学地基（Lec 1 → Lec 4）**
>   - 先过 [Lec 1](/posts/air5023/01-intro/) 熟悉英文读法与五大证明法；
>   - 死磕 [Lec 2](/posts/air5023/02-linear-algebra-i/) 的“基变换 $=$ 换观察视角”和“特征值 $=$ 不变伸缩方向”；
>   - 彻底搞懂 [Lec 3](/posts/air5023/03-linear-algebra-ii/) 的“正交投影 $\Rightarrow$ 最小二乘正规方程”；
>   - 熟背 [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) 的**五大分解选型决策树**，尤其把 **SVD** 手算一遍（它是 Lec 6 伪逆、Lec 7 主轴、Lec 10 协方差椭球的共同母体）。
> - **第二阶段：攻克机器人几何与运动（Lec 5 → Lec 6）**
>   - [Lec 5](/posts/air5023/05-robot-kinematics/) 务必亲手画一遍 2R 臂和 RPP 圆柱臂的 D-H 坐标系，牢记**固定系左乘、运动系右乘**和**第 4 列验算原点**；
>   - [Lec 6](/posts/air5023/06-inverse-kinematics/) 掌握平面 3R 的代数/几何解析解，重点理解**雅可比矩阵 = 局部切线线性化**以及奇异点处为何必须用 **DLS 阻尼最小二乘**。
> - **第三阶段：掌握力与闭环控制（Lec 7 → Lec 8）**
>   - [Lec 7](/posts/air5023/07-dynamics/) 用弹簧小车热身后再走一遍二连杆机械臂的牛顿-欧拉与拉格朗日推导，记住标准动力学方程的四大结构性质；
>   - [Lec 8](/posts/air5023/08-robot-control/) 把二阶弹簧-阻尼系统的三种阻尼形态（$\zeta < 1, =1, >1$）刻在脑子里，理解“PD = 虚拟弹簧+阻尼器、I = 消常数稳态误差、计算力矩 = 先抵消非线性再套 PD”。
> - **第四阶段：从确定性迈向随机世界（Lec 9 → Lec 10）**
>   - [Lec 9](/posts/air5023/09-observers/) 区分**能观性（固有属性）**与**观测器（人为设计）**，理解对偶原理和分离原理；
>   - [Lec 10](/posts/air5023/10-state-observer/) 亲手做一遍两状态极点配置 + 迹/行列式 30 秒验算，再打通“贝叶斯更新 + 多元高斯条件分布 $=$ 卡尔曼滤波更新公式”的任督二脉。

---

## 4. 跨讲高频陷阱与原始课件勘误汇总（Cross-Lecture Traps & Errata）

> [!warning] 最致命的跨讲符号差异：Lecture 9 的 $+L$ vs. Lecture 10 的 $-K$
> - **[Lecture 9](/posts/air5023/09-observers/)**（采用 Dullerud & Paganini 教材体系）：
>   $$\dot{\hat{x}} = A\hat{x} + Bu + L(\hat{y} - y) \quad \Longrightarrow \quad \dot{e} = (A + LC)e$$
> - **[Lecture 10](/posts/air5023/10-state-observer/)**（经典工程教材体系）：
>   $$\dot{\hat{x}} = A\hat{x} + Bu + K(y - C\hat{x}) \quad \Longrightarrow \quad \dot{e} = (A - KC)e$$
> - **换算关系**：两者物理完全一致，仅仅是增益差一个负号：$K_{\text{Lec10}} = -L_{\text{Lec9}}$。考试动笔前务必先看清题目写的是 $y-\hat{y}$ 还是 $\hat{y}-y$！

> [!info]- 🔍 全课程勘误汇总清单（复习必看，避免被常见笔误带偏！）
> 在整理与复核各讲内容的过程中，我们识别并修正了以下容易踩坑的笔误（各讲正文中均有详细推导说明）：
>
> | 所在讲次 | 原片 / 旧笔记位置 | 原有笔误 | 正确写法与说明 |
> |---|---|---|---|
> | [Lec 2](/posts/air5023/02-linear-algebra-i/) | Part 1 p.20–21 / p.27 | 把 linearly dependent 误印为 independent；自然基还原式误印为 $e_n=v_n-(v_1+\cdots+v_{n-1})$ | 正确还原式应为 $e_k = v_k - v_{k-1}$；Part 2 p.17 算子换基中间步骤 $-8$ 误印为 $-18$ |
> | [Lec 3](/posts/air5023/03-linear-algebra-ii/) | Part 2 p.24 (Slide 20) | 投影例题第 3 分量 $\frac{6}{10}=\frac{3}{5}$ 误印为 $\frac{3}{3}$ | 正确投影为 $(1, \frac{9}{5}, \frac{3}{5})$（残差严格正交验算通过） |
> | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) | Part 2 p.26 | 将谱分解特征值与 SVD 关系笼统写为 $\text{Spectral}(\lambda_i)=\text{SVD}(\sigma_i^2)$ | 严格关系：$\sigma_i^2 = \lambda_i(A^\top A)$；对 SPD 矩阵**本身**则直接有 $\lambda_i(A)=\sigma_i(A)$ |
> | [Lec 5](/posts/air5023/05-robot-kinematics/) | 旧笔记 2.2 节 & Part 2 p.33–34 | 旧笔记将球坐标臂（Spherical）误写为 R-P-R；课件 Case 1/2 混淆 $\alpha_i$ 与 $a_i$ | Spherical（如斯坦福臂）实为 **R-R-P**；Case 2 平行轴是 $\alpha_i=0, d_i=0$ |
> | [Lec 6](/posts/air5023/06-inverse-kinematics/) | Part 1 Slide 9 | PUMA 560 矩阵 $r_{11}, r_{21}$ 存在三角缩写漏括号笔误 | 已按标准 D-H 乘积核正补全 |
> | [Lec 7](/posts/air5023/07-dynamics/) | Part 1 p.21 & Part 2 p.13 | 反对称矩阵 $(1,2),(2,1)$ 误印为 $-\Omega_x,\Omega_x$；长方体顶点惯性张量 $(1,2)$ 项漏印 $w$ | 正确应为 $-\Omega_z, \Omega_z$ 与 $-\frac{m}{4}wl$ |
> | [Lec 8](/posts/air5023/08-robot-control/) | Part 1 p.22 & Part 2 p.13, 17 | 欠阻尼初值相位误印 $120^\circ$；$G(q)$ 维度误印 $n\times n$；$k_{p1},k_{p2}$ 误印 $k_{k1},k_{k2}$ | 正确相位为 $150^\circ$；$G(q)$ 为 $n\times 1$ 列向量 |
> | [Lec 9](/posts/air5023/09-observers/) | Slide 15, 20, 25, 28 & 旧笔记 | Slide 25 符号 `+RCA,+RCB` 误植；Slide 28 LMI 漏 $B^\top$、不等号误印 `>0`、$L=W^{-1}Z^\top$；旧笔记 $T$ 坐标与 $V=WL^\top$ 维度笔误 | 正确为 `-RCA,-RCB`、LMI 负定 $\prec 0$、$V=L^\top W \Rightarrow L=W^{-1}V^\top$、$T$ 映射至 $(e,\hat{x})$ |
> | [Lec 10](/posts/air5023/10-state-observer/) | 旧笔记 7.2 节 & Part 2 p.17 | 旧笔记将汽轮机 $Q_o$ 右下角 $(3,3)$ 误抄为 $\frac{1}{\tau_2}+\frac{K_3}{\tau_3^2}$；课件拼写 "a poriori" | 原始 PDF 第 20 页正确元素为 $\dfrac{1}{\tau_3^2}$（已反推完整热力学 $(A,B,C)$ 验算）；标准拼写为 `a priori / a posteriori` |

---

## 5. 全课程中英双语核心术语总表（Master Bilingual Glossary）

按课程四大模块分类整理，覆盖全课程 **140+ 个高频核心学术词**，考前与读论文时可一键检索并跳转对应讲次。

### 模块一：数学逻辑、线性代数与矩阵分解（Lectures 1–4）

| English Term | 中文术语 | 一句话大白话解释 | 所属讲次 |
|---|---|---|---|
| **Deterministic / Stochastic System** | 确定性 / 随机系统 | 确定性系统同起点结果唯一；随机系统带噪声波动，需用概率分布描述 | [Lec 1](/posts/air5023/01-intro/), [Lec 10](/posts/air5023/10-state-observer/) |
| **Axiom / Definition / Lemma / Theorem / Corollary** | 公理 / 定义 / 引理 / 定理 / 推论 | 公理是默认地基，定义定词义，引理铺路，定理是主角，推论是顺手白捡的结论 | [Lec 1](/posts/air5023/01-intro/) |
| **Conjecture** | 猜想 | 看起来极可能为真、但至今尚未证明的陈述（唯一不确定真假） | [Lec 1](/posts/air5023/01-intro/) |
| **Converse / Contrapositive** | 逆命题 / 逆否命题 | $q\Rightarrow p$ 为逆命题（不等价）；$\sim q\Rightarrow \sim p$ 为逆否命题（与原命题完全等价） | [Lec 1](/posts/air5023/01-intro/) |
| **Proof by Induction / Contradiction** | 数学归纳法 / 反证法 | 归纳法靠多米诺骨牌推无穷；反证法假定结论不成立并推出自相矛盾 | [Lec 1](/posts/air5023/01-intro/) |
| **Field** | 域 | 支持加减乘除（除以非零数）且满足 7 条公理的标量数集（如 $\mathbb{R},\mathbb{C}$） | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Vector Space / Subspace** | 向量空间 / 子空间 | 满足 10 条公理的抽象线性舞台；子空间是含零向量且对线性组合封闭的子集 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Linear Combination / Span** | 线性组合 / 张成 | 有限个向量加权求和；Span 是所有线性组合能到达的全部空间 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Linear Independence** | 线性无关 | 向量组里没有冗余成员，凑出零向量只能让所有系数全为 0 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Basis / Dimension** | 基 / 维数 | 既线性无关又张成全空间的最小骨架；基中向量个数即维数 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Change of Basis Matrix** | 基变换矩阵 | 把同一向量从旧坐标系翻译到新坐标系的可逆矩阵 $P$ | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Linear Operator** | 线性算子 | 保持加法和数乘的向量空间映射，选定基后即可写成矩阵 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Eigenvalue / Eigenvector** | 特征值 / 特征向量 | 经矩阵变换后方向留在原直线上、仅按倍数 $\lambda$ 伸缩的非零向量 $v$ | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Algebraic / Geometric Multiplicity** | 代数重数 / 几何重数 | 特征方程重根次数 $m_i$ vs. 特征空间维数 $\eta_i$，恒有 $\eta_i\le m_i$，全相等才可对角化 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Similar Matrices / Diagonalization** | 相似矩阵 / 对角化 | $B=PAP^{-1}$ 是换基后的同一算子，换到特征向量基即可对角化解耦 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Rank** | 秩 | 矩阵中线性无关列的最大个数，衡量真正有效的独立维度 | [Lec 2](/posts/air5023/02-linear-algebra-i/) |
| **Norm / Normed Space** | 范数 / 赋范空间 | 衡量向量或函数“长度”的抽象尺子（如 $L_1$ 曼哈顿、$L_2$ 欧氏、$L_\infty$ 极大值） | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Inner Product / Hilbert Space** | 内积 / 希尔伯特空间 | 赋予空间“长度+夹角”的广义点积；完备的内积空间称希尔伯特空间 | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Cauchy–Schwarz Inequality** | 柯西-施瓦茨不等式 | $\lvert\langle x,y\rangle\rvert \le \|x\|\|y\|$，保证高维夹角余弦落在 $[-1,1]$ 内 | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Orthonormal Basis** | 标准正交基 | 两两垂直且长度为 1 的基，在此基下求坐标只需做内积、免求逆 | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Orthogonal Complement / Projection** | 正交补 / 正交投影 | 与子空间全垂直的空间 $S^\perp$；向子空间垂直“拍影子”得到距离最近的最佳逼近 | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Gram–Schmidt Orthogonalization** | 格拉姆-施密特正交化 | 逐个减去已有正交轴上的投影影子并归一化，把歪基掰直为标准正交基 | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **Least Squares / Normal Equations** | 最小二乘 / 正规方程 | 超定方程无精确解时最小化 $\|Ax-b\|^2$，由残差垂直列空间导出 $A^\top A\hat{x}=A^\top b$ | [Lec 3](/posts/air5023/03-linear-algebra-ii/) |
| **LU Decomposition** | LU 分解 | 把方阵拆成下三角 $L$ 乘上三角 $U$，即高斯消元的矩阵封装，用前后代加速求解 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **QR Decomposition** | QR 分解 | 把列满秩矩阵拆成正交列 $Q$ 与上三角 $R$，求解最小二乘 $R\hat{x}=Q^\top b$ 数值最稳 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Condition Number** | 条件数 | 衡量矩阵对噪声敏感程度的指标，正规方程会使条件数平方恶化 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Orthogonal / Skew-Symmetric Matrix** | 正交矩阵 / 反对称矩阵 | $Q^\top Q=I$ 保持长度不变；$W^\top=-W$ 二次型恒为零 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Quadratic Form / SPD Matrix** | 二次型 / 对称正定矩阵 | $x^\top Ax$ 像开口严格朝上的“汤碗”（全特征值 $>0$），质量阵与协方差阵都是 SPD | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Cholesky / $LDL^\top$ Decomposition** | Cholesky / $LDL^\top$ 分解 | SPD 矩阵专属的下三角“平方根”分解 $A=LL^\top$；$LDL^\top$ 免开根号更省算力 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Spectral Decomposition** | 谱分解 | 实对称矩阵独享的正交对角化 $S=Q\Lambda Q^\top=\sum \lambda_i q_i q_i^\top$ | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Singular Value Decomposition (SVD)** | 奇异值分解 | 任意 $m\times n$ 矩阵皆可分解为 $A=U\Sigma V^\top$，几何本质为“旋转→拉伸→旋转” | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **Low-Rank Approximation** | 低秩近似 | 仅保留 SVD 前 $k$ 个大奇异值外积项，实现图像压缩、降噪与降维 | [Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |

### 模块二：机器人正/逆运动学（Lectures 5–6）

| English Term | 中文术语 | 一句话大白话解释 | 所属讲次 |
|---|---|---|---|
| **Forward / Inverse Kinematics (FK / IK)** | 正向 / 逆向运动学 | FK 已知关节角算末端位姿（唯一解）；IK 已知目标位姿反推关节角（常多解） | [Lec 5](/posts/air5023/05-robot-kinematics/), [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Kinematic Chain / Link / Joint** | 运动链 / 连杆 / 关节 | $n$ 个关节串起 $n+1$ 根刚性连杆（Link 0 为基座）；常见 1-DOF 关节为旋转 R 与移动 P | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Degree of Freedom (DOF)** | 自由度 | 唯一确定刚体或机构状态所需的最小独立参数个数（3D 刚体位姿需 6 DOF） | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Pose / End-Effector** | 位姿 / 末端执行器 | 刚体的位置（3）+ 姿态（3）；装在臂尖干活的夹爪/吸盘/焊枪等工具 | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Rotation Matrix / $SO(3)$** | 旋转矩阵 / 特殊正交群 | 以目标系三基轴坐标为列的 $3\times 3$ 矩阵，满足 $R^\top R=I,\; \det R=+1$ | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Euler Angles / Gimbal Lock** | 欧拉角 / 万向锁 | 绕当前运动轴连续旋转 3 次表示姿态；特定角度下两转轴重合丢失 1 DOF | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Homogeneous Transformation / $SE(3)$** | 齐次变换矩阵 / 特殊欧氏群 | 升维至 $4\times 4$ 把旋转和平移统一为单一矩阵连乘的刚体变换矩阵 | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Premultiply / Postmultiply** | 左乘 / 右乘 | 绕固定参考系变换乘在左边；绕当前运动系变换乘在右边 | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Denavit–Hartenberg (D-H) Convention** | D-H 参数法 | 利用 $x_i\perp z_{i-1}$ 与相交两条约束，将每节连杆变换降至 4 参数 $(a,\alpha,d,\theta)$ | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Common Normal** | 公垂线 | 相邻两关节轴 $z_{i-1}$ 与 $z_i$ 间的最短垂线段，决定 $x_i$ 方向与连杆长度 $a_i$ | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| **Reachable / Dexterous Workspace** | 可达 / 灵巧工作空间 | 末端至少能以一种姿态触及的区域 vs. 能以任意朝向到达的区域 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Analytical / Numerical IK** | 解析法 / 数值法逆解 | 解析法一步公式求全解但挑构型；数值法通用迭代逼近但依赖初值 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Tangent Half-Angle Substitution** | 万能代换 / 半角正切代换 | 令 $u=\tan(\theta/2)$ 把三角超越方程转化为一元多项式方程求解 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Pieper's Criterion / Kinematic Decoupling** | 皮珀准则 / 运动学解耦 | 6 轴臂相邻三轴交于一点（球形腕）时，可拆为“前 3 轴定腕心 + 后 3 轴定姿态” | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Jacobian Matrix** | 雅可比矩阵 | 把关节速度线性映射到末端笛卡尔速度的偏导矩阵 $\dot{x}=J(q)\dot{q}$ | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Singularity / Manipulability** | 奇异位形 / 可操作度 | $\det J=0$ 时机械臂丧失某些方向运动能力；$w=\sqrt{\det(JJ^\top)}$ 衡量灵活度 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Moore–Penrose Pseudoinverse** | 摩尔-彭罗斯伪逆 | 任意非方阵/奇异阵的唯一广义逆 $J^+$，兼顾最小范数与最小二乘 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Null Space** | 零空间 | 不改变末端位姿的关节内部自运动空间，供冗余臂避障调姿 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| **Damped Least Squares (DLS)** | 阻尼最小二乘法 | 在伪逆分母加入阻尼 $\lambda^2 I$，彻底防止奇异位形附近关节速度爆炸 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |

### 模块三：机器人动力学与控制（Lectures 7–8）

| English Term | 中文术语 | 一句话大白话解释 | 所属讲次 |
|---|---|---|---|
| **Forward / Inverse Dynamics** | 正向 / 逆向动力学 | 正动力学由力矩算加速度（仿真）；逆动力学由期望轨迹算所需力矩（控制） | [Lec 7](/posts/air5023/07-dynamics/) |
| **Principle of Virtual Work** | 虚功原理 | 末端微功等于关节微功，直接导出静力学力矩映射 $\tau = J^\top \mathcal{F}$ | [Lec 7](/posts/air5023/07-dynamics/) |
| **Transport Theorem** | 输运定理 | 在静止系下给旋转坐标系内向量求时间导数的核心公式 $\dot{r}_A = \dot{r}_B + \Omega\times r$ | [Lec 7](/posts/air5023/07-dynamics/) |
| **Coriolis / Centripetal Acceleration** | 科里奥利 / 向心加速度 | 旋转平台上移动产生的侧向项 $2\Omega\times v$ 与指向圆心的向心项 $\Omega\times(\Omega\times r)$ | [Lec 7](/posts/air5023/07-dynamics/) |
| **Moment / Product of Inertia / Inertia Tensor** | 转动惯量 / 惯性积 / 惯性张量 | 打包进 $3\times 3$ 对称矩阵刻画三维刚体质量分布及绕任意轴旋转难易度 | [Lec 7](/posts/air5023/07-dynamics/) |
| **Parallel Axis Theorem** | 平行轴定理 | 从质心惯性张量免积分直接平移换算到任意平行参考系的公式 | [Lec 7](/posts/air5023/07-dynamics/) |
| **Newton–Euler Formulation** | 牛顿-欧拉法 | 基于每节连杆力与力矩平衡的矢量建模法，支持 $O(n)$ 外推速度/内推力矩递推 | [Lec 7](/posts/air5023/07-dynamics/) |
| **Lagrangian Formulation** | 拉格朗日法 | 基于标量能量函数 $L=K-P$ 求偏导建模，自动消去所有关节约束内力 | [Lec 7](/posts/air5023/07-dynamics/) |
| **Mass Matrix / Passivity** | 质量矩阵 / 无源性 | $M(q)$ 对称正定且 $\dot{M}-2C$ 斜对称，保证机械能守恒，是控制稳定的物理基石 | [Lec 7](/posts/air5023/07-dynamics/) |
| **Open-Loop / Closed-Loop Control** | 开环 / 闭环反馈控制 | 开环闷头执行不看结果；闭环靠传感器盯紧误差实时纠偏 | [Lec 8](/posts/air5023/08-robot-control/) |
| **Visual Servoing / Interaction Matrix** | 视觉伺服 / 交互矩阵 | 直接把摄像头图像特征误差接入控制闭环，经交互矩阵 $\mathbf{L}$ 映射为相机速度 | [Lec 8](/posts/air5023/08-robot-control/) |
| **Poles / Natural Frequency / Damping Ratio** | 极点 / 自然频率 / 阻尼比 | 特征方程根落左半平面即稳定；$\omega_n$ 定快慢，$\zeta$ 决定欠/临界/过阻尼形态 | [Lec 8](/posts/air5023/08-robot-control/) |
| **Overshoot / Settling Time / Steady-State Error** | 超调量 / 调节时间 / 稳态误差 | 冲过目标的最大幅度、彻底稳住的耗时、以及停稳后消不掉的残余偏差 | [Lec 8](/posts/air5023/08-robot-control/) |
| **PID Control** | 比例-积分-微分控制 | 融合“当前误差 P（弹簧）+ 过去累积 I（消静差）+ 未来趋势 D（阻尼刹车）” | [Lec 8](/posts/air5023/08-robot-control/) |
| **Control-Law Partitioning** | 控制律划分 | 把控制器拆为“抵消物理非线性的模型内环”和“专管误差收敛的伺服外环” | [Lec 8](/posts/air5023/08-robot-control/) |
| **Computed-Torque Control** | 计算力矩控制 | 利用精确动力学模型实时抵消惯量、科氏力与重力，使多轴机械臂解耦为纯线性系统 | [Lec 8](/posts/air5023/08-robot-control/) |
| **Lyapunov Stability** | 李雅普诺夫稳定性 | 无需解微分方程，只要构造出总能量 $V>0$ 且导数 $\dot{V}\le 0$ 即可严格证明稳定 | [Lec 8](/posts/air5023/08-robot-control/) |

### 模块四：现代控制观测器与随机状态估计（Lectures 9–10）

| English Term | 中文术语 | 一句话大白话解释 | 所属讲次 |
|---|---|---|---|
| **State-Space Model** | 状态空间模型 | 用 $(A,B,C,D)$ 四个矩阵把系统演化与观测统一写成 $\dot{x}=Ax+Bu,\; y=Cx+Du$ | [Lec 9](/posts/air5023/09-observers/) |
| **State Feedback / Output Feedback** | 状态反馈 / 输出反馈 | 全状态直测时用 $u=Fx$；仅测局部输出 $y$ 时需经观测器重构 $\hat{x}$ 再用 $u=F\hat{x}$ | [Lec 9](/posts/air5023/09-observers/) |
| **Observability / Controllability** | 能观性 / 能控性 | 能否凭输出反推内部状态 vs. 能否凭输入驱动到任意状态，二者互为转置对偶 | [Lec 9](/posts/air5023/09-observers/) |
| **Observability Matrix** | 能观性矩阵 | 竖向堆叠 $C,CA,\dots,CA^{n-1}$ 得到的矩阵 $\mathcal{O}$，满秩 $\iff$ 完全能观 | [Lec 9](/posts/air5023/09-observers/), [Lec 10](/posts/air5023/10-state-observer/) |
| **Cayley–Hamilton Theorem** | 凯莱-哈密顿定理 | 方阵满足自身特征多项式，解释了为何能观性矩阵截断到 $n-1$ 次幂即完备 | [Lec 9](/posts/air5023/09-observers/) |
| **Observability Gramian / Ellipsoid** | 能观性格拉姆矩阵 / 椭球 | 量化各方向输出能量强弱的矩阵 $Y$，椭球半轴 $1/\sqrt{\lambda_i}$ 越短越容易观测 | [Lec 9](/posts/air5023/09-observers/) |
| **Kalman Decomposition / Detectability** | 卡尔曼分解 / 可检测性 | 将系统拆为可见与隐形两子块；只要隐形模态自身衰减稳定即为可检测 | [Lec 9](/posts/air5023/09-observers/) |
| **PBH Test** | PBH 判据 | 逐特征值检查 $\begin{bmatrix}A-\lambda I\\C\end{bmatrix}$ 满秩性，精准定位哪个模态不可观 | [Lec 9](/posts/air5023/09-observers/) |
| **Hurwitz Stability** | 赫尔维茨稳定 | 矩阵全部特征值实部严格小于 $0$，保证误差按指数衰减归零 | [Lec 9](/posts/air5023/09-observers/), [Lec 10](/posts/air5023/10-state-observer/) |
| **Luenberger / Full-Order Observer** | 龙伯格 / 全维状态观测器 | “模型仿真预测 + 增益乘残差校正”的同阶影子系统，设计核心是配置误差阵极点 | [Lec 9](/posts/air5023/09-observers/), [Lec 10](/posts/air5023/10-state-observer/) |
| **Separation Principle** | 分离原理 | 控制器与观测器可各自独立配置极点，合体后闭环特征值恰好为二者的精确并集 | [Lec 9](/posts/air5023/09-observers/) |
| **Process / Measurement Noise** | 过程噪声 / 量测噪声 | 干扰运动模型的随机扰动 $w$ 与干扰传感器读数的随机误差 $v$ | [Lec 10](/posts/air5023/10-state-observer/) |
| **Probability Density Function (PDF)** | 概率密度函数 | 刻画连续随机变量分布疏密的函数 $p(x)$，曲线下面积才是概率且总积分为 $1$ | [Lec 10](/posts/air5023/10-state-observer/) |
| **Conditional / Joint / Marginal PDF** | 条件 / 联合 / 边缘概率密度 | 已知某信息后的分布、多变量同时分布、以及积分消去不关心变量后的分布 | [Lec 10](/posts/air5023/10-state-observer/) |
| **Bayes' Rule** | 贝叶斯公式 | $p(x\mid y)=\dfrac{p(y\mid x)p(x)}{p(y)}$：后验 $\propto$ 似然 $\times$ 先验，是所有概率递归滤波的发动机 | [Lec 10](/posts/air5023/10-state-observer/) |
| **Prior / Likelihood / Posterior** | 先验 / 似然 / 后验 | 看数据前的预测信念、传感器读数模型、以及吸收观测数据后的更新信念 | [Lec 10](/posts/air5023/10-state-observer/) |
| **Mean / Covariance Matrix** | 均值 / 协方差矩阵 | 分布的重心 $\mu$ 与刻画误差椭球形状及变量相关性的对称正定矩阵 $\Sigma$ | [Lec 10](/posts/air5023/10-state-observer/) |
| **Multivariate Gaussian Distribution** | 多元高斯分布 | 由 $(\mu,\Sigma)$ 唯一确定的高维钟形分布，在线性变换与条件更新下严格封闭 | [Lec 10](/posts/air5023/10-state-observer/) |
| **Kalman Filter** | 卡尔曼滤波器 | 线性高斯系统下的最优递归滤波器，每步用协方差自动算出最优折衷增益 | [Lec 10](/posts/air5023/10-state-observer/) |

---
> [!success] 准备就绪！
> 点击上方表格中的任意蓝色双链即可进入对应讲次的零基础双语精读笔记；推荐从 [Lecture 1 导论与数学证明](/posts/air5023/01-intro/) 开始按顺序通关！
