---
title: "Lecture 1 — 课程导论：为什么机器人离不开数学，以及如何做数学证明 (Introduction & Proof Techniques)"
published: 2026-09-02
description: "课程定位与三大支柱、数学符号英文读法、数学词汇层级及五大标准数学证明方法（直接、穷举、逆否、归纳、反证）。"
tags: ["CUHKSZ","AIR5023","Robotics-Math","Introduction","Proof-Techniques","Math-Vocabulary"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 1
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 下一讲：[Lecture 2 线性代数 I](/posts/air5023/02-linear-algebra-i/)

# Lecture 1 — 课程导论：为什么机器人离不开数学，以及如何做数学证明

> [!abstract] 本讲导读（Overview）
> **课程名称**：AIR5023 / AIR6023 *Math Fundamentals for Robotics*（CUHK-Shenzhen，Prof. Xiaoqiang JI 季晓强教授）
> **覆盖范围**：本讲全部核心内容（共 55 页）——课程定位与考核、机器人为何需要数学、三大核心要素与前沿论文实例、数学符号英文读法、数学陈述词汇层级、以及五大标准数学证明方法。
> **阅读约定**：全篇以**中文**为主，核心学术词汇全部采用 **中文术语（English Term）** 双语标注，所有前置概念均**从零讲起**。

---

## 目录（Contents）

1. [课程全景图：这门课到底学什么、怎么考？](#1-课程全景图这门课到底学什么怎么考)
2. [为什么做机器人必须学数学？（Why Math? What Math?!）](#2-为什么做机器人必须学数学why-math-what-math)
3. [看懂顶刊论文的“骨架”：数学词汇层级（Mathematical Vocabulary）](#3-看懂顶刊论文的骨架数学词汇层级mathematical-vocabulary)
4. [英语听课与做报告必备：数学符号英文读法大全（Pronunciation）](#4-英语听课与做报告必备数学符号英文读法大全pronunciation)
5. [零基础掌握五大数学证明方法（Proof Techniques in Math）](#5-零基础掌握五大数学证明方法proof-techniques-in-math)
6. [全讲知识图谱、速查表与避坑指南](#6-全讲知识图谱速查表与避坑指南)
7. [零基础自测思考题（Self-Check Quiz）](#7-零基础自测思考题self-check-quiz)
8. [本讲中英双语核心术语表（Bilingual Glossary）](#8-本讲中英双语核心术语表bilingual-glossary)

---

## 1. 课程全景图：这门课到底学什么、怎么考？

### 1.1 课程目标与两条“大实话”

这门课的官方定位非常清晰：**用数学工具架起理论与真实机器人应用之间的桥梁**，围绕三大数学支柱展开：

1. **矩阵与线性代数（Matrix & Linear Algebra）**
2. **数值方法与优化（Numerical Methods & Optimization）**
3. **概率与统计（Probability & Statistics）**

> [!warning] 教授开篇的两条“防踩坑忠告”
> 1. **这是一门研究生课程（Graduate-Level Course）**：课堂只讲主干，鼓励你自己顺着参考书和论文向外拓展。
> 2. **无论机器人案例包装得多炫酷，它本质上依然是一门硬核数学课（MATH Course）**：期末闭卷手写考试考的是**严谨的数学推导、计算与证明**，不是背概念。

### 1.2 三大数学支柱分别解决机器人的什么问题？

你可以把整门课理解为一个**逐步给机器人“注入灵魂”**的过程：先描述“在哪里”，再算“怎么动”，接着算“给多大力”，然后“闭环控制与猜测未知状态”，最后直面现实世界的“传感器噪声与不确定性”。

```mermaid
graph LR
    A["支柱一：线性代数与矩阵<br>(Lectures 2-4)"] --> B["几何建模：正/逆运动学<br>(Lectures 5-6)"]
    B --> C["支柱二：微分方程与优化<br>动力学与控制 (Lectures 7-9)"]
    C --> D["支柱三：概率与随机估计<br>状态观测与卡尔曼滤波 (Lectures 10-12)"]
    A -. "基变换、投影、SVD、伪逆" .-> C
    A -. "特征值、协方差分解" .-> D
```

| 数学支柱 | English | 核心数学工具 | 在机器人中的直接用途 | 对应章节 |
|---|---|---|---|---|
| **矩阵与线性代数** | Matrix & Linear Algebra | 向量空间（Vector Space）、特征值（Eigenvalue）、矩阵分解（LU / QR / Cholesky / 谱分解 / **SVD**） | 刚体坐标系变换、雅可比矩阵（Jacobian）、惯性质量矩阵、能观性矩阵 | [Lec 2](/posts/air5023/02-linear-algebra-i/)–[Lec 4](/posts/air5023/04-matrix-decomposition-svd/) |
| **数值方法与优化** | Numerical Methods & Optimization | 最小二乘（Least Squares）、常微分方程（ODE）、状态空间方程 $\dot{x}=Ax+Bu$、迭代求解 | 数值逆运动学（Numerical IK）、动力学建模、PID 与计算力矩控制、观测器极点配置 | [Lec 5](/posts/air5023/05-robot-kinematics/)–[Lec 9](/posts/air5023/09-observers/) |
| **概率与统计** | Probability & Statistics | 概率密度函数（PDF）、贝叶斯公式（Bayes' Rule）、均值与协方差、多元高斯分布（Gaussian） | 带噪声的传感器融合、定位与建图（SLAM）、**卡尔曼滤波（Kalman Filter）** | [Lec 10](/posts/air5023/10-state-observer/)→ |

> [!tip] 整门课最核心的分水岭：确定性系统 vs. 随机系统
> - **确定性系统（Deterministic System）**：没有随机波动，就像解一道物理应用题——只要初始条件完全相同，算一百遍轨迹都一模一样（Lectures 5–9 及 Lecture 10 Part 1 的世界）。
> - **随机系统（Stochastic / Random System）**：存在不可预测的抖动和噪声——想象一缕飘散的烟雾，它整体有一个漂移趋势，但每一刻都在随机晃动。现实中轮子会打滑、GPS 会漂移、相机有噪点，所以真实机器人生活在**随机世界**里，这也是课程后半段引入概率与卡尔曼滤波的根本原因。

### 1.3 14 周课程大纲（Course Outline）

| 周次 | 英文主题 | 中文主题 | 对应笔记 |
|---|---|---|---|
| Week 1 | Introduction and mathematical proof methods | 导论与数学证明方法 | **本讲** |
| Week 2 | Fundamentals of linear algebra | 线性代数基础（域、向量空间、基、特征值） | [Lecture 2 线性代数 I](/posts/air5023/02-linear-algebra-i/) |
| Week 3 | Inner product space and least squares | 内积空间、正交性与最小二乘 | [Lecture 3 线性代数 II](/posts/air5023/03-linear-algebra-ii/) |
| Week 4 | Matrix factorization | 矩阵分解、谱分解与 SVD | [Lecture 4 矩阵分解与 SVD](/posts/air5023/04-matrix-decomposition-svd/) |
| Week 5 | Robot kinematics modeling | 机器人正向运动学建模（旋转、齐次变换、D-H） | [Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/) |
| Week 6 | Solution for inverse kinematics problems | 逆向运动学求解（解析法、雅可比与数值法） | [Lecture 6 逆向运动学与数值 IK](/posts/air5023/06-inverse-kinematics/) |
| Week 7 | Differential equations and robot dynamics | 微分方程与机器人动力学（牛顿-欧拉与拉格朗日） | [Lecture 7 机器人动力学](/posts/air5023/07-dynamics/) |
| Week 8 | Robot control | 机器人控制（二阶系统、PID 与计算力矩控制） | [Lecture 8 机器人控制](/posts/air5023/08-robot-control/) |
| Week 9 | Modern control theory for robot control | 现代控制理论：能观性与龙伯格观测器 | [Lecture 9 能观性与观测器](/posts/air5023/09-observers/) |
| Week 10 | Robot state estimation | 全维状态观测器与不可观工程诊断 | [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/) |
| Week 11 | Probability and stochastic processes | 随机估计的概率论与多元高斯基础 | [Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/)（后半讲） |
| Week 12 | Kalman filter | 卡尔曼滤波器 | 后续扩展 |
| Week 13 | Final presentation | 期末个人项目展示 | — |
| Week 14 | Final review and Q&A | 期末总复习与答疑 | — |

### 1.4 考核方案（Assessment Scheme）与高分建议

| 考核模块 | 占比 | 具体要求与拿分要点 |
|---|---|---|
| **平时作业（Assignments）** | **30%** | 共 3 次，每次 10%，核心是手写数学推导与证明 |
| **课程个人项目（Term Project）** | **30%** | **必须独立完成（Individual Work, No Team-up）**：<br>① **开题报告（Proposal, 5%）**：1 页纸，二选一——介绍你自己的研究课题，或精读一篇已发表的机器人顶刊/顶会论文；<br>② **期末报告（Final Report, 10%）**：交代背景 + 数学建模/求解过程 + **重点突出课堂数学与真实机器人应用的联系（核心得分点！）**；<br>③ **口头展示（Presentation, 15%）**：期末考前个人上台展示 |
| **期末考试（Final Exam）** | **40%** | 传统**闭卷手写数学考卷（Handwritten Closed-Book Exam）**，难度大致与作业齐平 |

### 1.5 教授精选参考书与宝藏资料（Reference Books & Readings）

> [!info] 课件推荐的权威教材与姊妹课程（补全自 Lecture 1 PDF p.4, p.7–12）
> - **国际名校姊妹课**：
>   - CMU *Math Fundamentals for Robotics*: `https://www.cs.cmu.edu/~me/811/`
>   - University of Michigan *ROB501 Mathematics for Robotics*: `https://robotics.umich.edu/academics/courses/`（开源代码与教材：`https://github.com/michiganrobotics/rob501`）
> - **核心参考书**：
>   - **Jessy Grizzle**（密歇根大学）：*ROB 501 Mathematics for Robotics*（免费开源教材）
>   - **Timothy Barfoot**（多伦多大学）：*State Estimation for Robotics*（剑桥大学出版社，状态估计与概率机器人学圣经，第 10 讲后半部分核心来源）
>   - **Gilbert Strang**（MIT）：*Linear Algebra for Everyone* 及可视化神作 *The Art of Linear Algebra*（`https://github.com/kenjihiranabe/The-Art-of-Linear-Algebra`）
>   - 清华大学出版社中文教材（`ISBN 9787302559696`）
> - **季教授强烈私藏推荐（零基础极度友好！）**：
>   - **《深度学习的数学》（Math for Deep Learning, ISBN 9787115509345）**：大白话风格（Lay language），通俗易懂。
>   - **孟岩（myan）经典中文博客《理解矩阵》**（`https://blog.csdn.net/myan/article/details/647511`）：教授连用三个 **Highly highly highly recommend** 强推，把“矩阵是运动的描述”讲得入木三分！

---

## 2. 为什么做机器人必须学数学？（Why Math? What Math?!）

### 2.1 先看真实世界里的机器人家族

课件展示了四类形态迥异的真实机器人：
1. **工业机械臂（Industrial Robot Manipulators）**：流水线上高速焊接、装配的多关节机械臂；
2. **人形机器人（Humanoid Robots）**：如波士顿动力的 **Atlas**，能跑酷、后空翻的复杂多刚体系统；
3. **无人机（Drones / UAVs）**：依靠空气动力学与高频姿态控制悬停穿梭的四旋翼；
4. **微纳尺度机器人（Robots at Smaller Scales）**：在血管或微观流体中靠磁场驱动的微米级机器人。

它们外形天差地别，但拆开内核，都遵循同一套**三大核心要素（Elements for Robots）**闭环：

```mermaid
graph LR
    S["1. 感知与传感<br>(Sensing & Perception)<br>视觉 / 激光雷达 / 陀螺仪 / 力传感<br>多模态融合、SLAM"] --> P["2. 规划与控制<br>(Planning & Control)<br>任务分配、避障、轨迹规划<br>状态空间控制器、稳定性证明"]
    P --> A["3. 驱动与执行<br>(Actuation)<br>运动学/动力学建模<br>力与力矩分析、液压/电机驱动"]
    A -. "物理动作改变环境" .-> S
```

**典型综合案例：MIT Cheetah 3 四足机器人**（Bledt et al., IROS 2018，`github.com/mit-biomimetics/Cheetah-Software`）——一只能够盲走爬楼梯、抗踹不倒的机器猎豹，背后同时运行着：足端运动学与雅可比矩阵、凸优化/二次规划控制足底反作用力、卡尔曼滤波融合 IMU 与关节编码器估计机身位姿。**没有哪一个模块离得开本课的数学。**

### 2.2 每个工程问题背后的“数学对号入座”

| 机器人工程师每天都在问的问题 | 背后负责解答的数学工具 | 对应讲次 |
|---|---|---|
| “我知道 6 个电机的转角，夹爪现在在空间哪里？” | 刚体旋转矩阵与齐次变换连乘（$SO(3), SE(3)$） | [Lec 5](/posts/air5023/05-robot-kinematics/) |
| “想让夹爪往左挪 1 厘米，6 个电机各转多少度？” | 雅可比矩阵（Jacobian）、SVD 伪逆与阻尼最小二乘 | [Lec 6](/posts/air5023/06-inverse-kinematics/) |
| “为了举起 5 公斤重物并加速，每个电机要输出多大扭矩？” | 牛顿-欧拉 / 拉格朗日动力学 $M\ddot{q}+C\dot{q}+g=\tau$ | [Lec 7](/posts/air5023/07-dynamics/) |
| “机械臂晃来晃去停不稳，怎么调参让误差归零？” | 二阶微分方程极点、PID、计算力矩与李雅普诺夫稳定 | [Lec 8](/posts/air5023/08-robot-control/) |
| “没装速度传感器，光靠位置读数能把速度猜出来吗？” | 能观性（Observability）与龙伯格观测器（Observer） | [Lec 9](/posts/air5023/09-observers/) |
| “GPS 和陀螺仪都在抖，我到底有多大把握相信当前位置？” | 概率密度、贝叶斯推断、多元高斯与卡尔曼滤波 | [Lec 10](/posts/air5023/10-state-observer/) |

> [!tip] 数学带给你的两大不可替代的超能力
> 1. **调参的指南针（A Sense of Direction）**：靠“玄学盲调参数”永远不知道为什么发散；懂了数学就知道“PD 控制器等价于虚拟弹簧+阻尼器”，机械臂来回晃动立刻明白该加阻尼 $k_d$ 而不是瞎减刚度 $k_p$。
> 2. **安全性的硬核保证（Mathematical Guarantees）**：“在我录的视频里它没撞墙”不是科学证明；证明能量函数满足 $\dot{V}\le 0$ 才是对所有合法初始状态的铁证。

### 2.3 从顶刊论文看数学写作的“固定骨架”

课件第 23 页展示了 3 篇 2023 年机器人顶刊（*IJRR* 与 *IEEE Transactions on Robotics, T-RO*）论文：
- **收缩理论鲁棒运动规划**（Singh, Slotine & Pavone, *IJRR* 2023）：用凸优化与收缩度量算出围绕轨迹的安全“管道（Tube）”，保证无人机在强风扰动下绝不撞障。
- **滚动接触协同操作自适应控制**（Cortez et al., *IEEE T-RO* 2023）：无需昂贵力传感器，用事件触发与自适应控制让多台移动机械臂协作搬运光滑大箱子。
- **离线时间无关多机器人路径规划（OTIMAPP）**（Okumura et al., *IEEE T-RO* 2023）：形式化死锁分类，解决多机器人执行异步延迟时的防碰撞理论保证。

翻开任意一篇这类顶刊理论论文（以及你要写的课程报告），几乎全部遵循同一条**数学论证黄金骨架**：

$$\textbf{定义（Definition）}\;\longrightarrow\;\textbf{假设（Assumption）}\;\longrightarrow\;\textbf{引理（Lemma）}\;\longrightarrow\;\textbf{定理（Theorem）}\;\longrightarrow\;\textbf{推论（Corollary）}$$

- **定义**：把问题里的每个符号和对象锁死，消除歧义；
- **假设**：给复杂现实加上合理简化条件（假设越强，问题越容易解，但适用范围越窄）；
- **引理**：为最终大招提前搭好的技术垫脚石；
- **定理**：整篇论文最核心、经过严格证明的王牌结论；
- **推论**：顺着定理白捡的免费衍生结论。

---

## 3. 看懂顶刊论文的“骨架”：数学词汇层级（Mathematical Vocabulary）

### 3.1 直觉理解：像“盖摩天大楼”一样理解八大数学词

如果你第一次看英文数学论文，满屏的 *Axiom, Definition, Lemma, Proposition, Theorem, Corollary, Conjecture* 很容易让人发懵。其实它们就像盖大楼的不同构件：

- **公理（Axiom）**：整栋楼的地基，大家公认不需要证明（也不可能从更底层证明）的出发点；
- **定义（Definition）**：给新零件起名字、定规矩（“定义本身没有真假对错，只有好不好用”）；
- **引理（Lemma）**：预制小构件，专门为了帮主定理做铺垫；
- **命题（Proposition）**：已经证出来的真结论，有趣但地位次于主定理；
- **定理（Theorem）**：整章/整篇论文的主体核心大结论，经过严格证明必为真；
- **推论（Corollary）**：从定理直接顺手推出来的“买一送一”小结论；
- **证明（Proof）**：展示这座楼严丝合缝、绝不倒塌的逻辑施工图；
- **猜想（Conjecture）**：建筑师直觉觉得绝对能成立、但目前全世界还没人证出来的“待建蓝图”——**它是唯一还不确定真假的词！**

```mermaid
graph LR
    AX["公理 Axiom<br>(默认成立的地基)"] --> TH["定理 Theorem<br>(主核心真结论)"]
    DF["定义 Definition<br>(规定词义/无真假)"] --> LM["引理 Lemma<br>(铺垫垫脚石)"]
    LM --> TH
    TH --> CO["推论 Corollary<br>(顺手推出的衍生结论)"]
    PR["命题 Proposition<br>(次要但有趣的真结论)"] -. "逻辑上无本质界限<br>仅重要性不同" .-> TH
    CJ["猜想 Conjecture<br>(相信为真但尚未证明)"] -. "一旦被证明" .-> TH
```

### 3.2 八大核心词汇精准对照与课件原例

| 英文术语 | 中文 | 严格含义 | 课件原例与零基础解读 |
|---|---|---|---|
| **Definition** | **定义** | 规定一个数学名词的精确含义 | **陈述句（Statement）**是一句要么为真、要么为假、但绝不同时为真假的句子（如“$2+2=4$”是陈述句，“今天天气真好啊！”不是）。 |
| **Axiom** | **公理** | 无需证明、直接作为推理起点的基本前提 | ① **平行公理（Parallel Postulate）**：平面内过直线外一点至多作一条平行线；② **加法交换律（Commutativity）**：$a+b=b+a$。 |
| **Theorem** | **定理** | 经过严密逻辑证明为真的重要陈述 | 自然数集 $\mathbb{N}$ 作为实数集 $\mathbb{R}$ 的子集是**无上界（Not Bounded Above）**的（找不到一个“最大自然数”）。 |
| **Corollary** | **推论** | 由某个定理或命题几乎一步就能顺推出的真结论 | 整数集 $\mathbb{Z}$ 也是无上界的（因为 $\mathbb{N} \subseteq \mathbb{Z}$，连 $\mathbb{N}$ 都没天花板，更大的 $\mathbb{Z}$ 自然也没天花板）。 |
| **Proposition** | **命题** | 重要性略低于定理，但同样被证为真且有趣的陈述 | 对任意 $\varepsilon > 0$，总存在自然数 $n \in \mathbb{N}$ 使得 $\dfrac{1}{n} < \varepsilon$（阿基米德性质：无论要求多小的正数，总能找到足够大的 $n$ 让 $1/n$ 更小）。 |
| **Lemma** | **引理** | 专门用来辅助证明其他更重要定理的“工具型真结论” | 课件提醒：引理、命题、定理在逻辑上**没有严格界限（Rather Blurred）**，区别只在于作者认为谁是主角、谁是配角。 |
| **Conjecture** | **猜想** | 看起来非常对、验证了无数例子但尚无严格证明的陈述 | **哥德巴赫猜想（Goldbach Conjecture）**：每个大于 2 的数似乎都可以写成三个素数之和（弱/原始哥德巴赫表述，注：现代强猜想指大于 2 的偶数等于两素数之和，至今未证）。 |
| **Proof** | **证明** | 说明一个陈述为什么必然为真的逻辑链条 | 见第 5 节五大标准证明方法。 |

> [!info]- 🔧 前置知识速补：常见数集符号 $\mathbb{N}, \mathbb{Z}, \mathbb{Q}, \mathbb{R}, \mathbb{C}$ 到底是什么？
> 很多同学一看到黑板粗体字母就头大，其实它们就是初中到高中一步步扩充的数集：
> - $\mathbb{N}$：**自然数集（Natural Numbers）** $= \{1, 2, 3, \dots\}$（部分教材含 $0$，本课归纳法从 $1$ 起步）。
> - $\mathbb{Z}$：**整数集（Integers）** $= \{\dots, -2, -1, 0, 1, 2, \dots\}$（来自德语 *Zahlen*）。
> - $\mathbb{Q}$：**有理数集（Rational Numbers）** $= \left\{\dfrac{p}{q} \;\middle|\; p, q \in \mathbb{Z},\; q \neq 0\right\}$，所有能写成分数（商 Quotient）的数。
> - $\mathbb{R}$：**实数集（Real Numbers）** $=$ 有理数 $+$ **无理数（Irrational Numbers）**（如 $\sqrt{2}, \pi, e$），填满整条数轴。
> - $\mathbb{C}$：**复数集（Complex Numbers）** $= \{a + bj \mid a, b \in \mathbb{R},\; j^2 = -1\}$，下一讲线性代数就会高频用到。
>
> 包含关系：$\mathbb{N} \subset \mathbb{Z} \subset \mathbb{Q} \subset \mathbb{R} \subset \mathbb{C}$。

---

## 4. 英语听课与做报告必备：数学符号英文读法大全（Pronunciation）

全英文授课时，教授在台上随口念出一串公式，如果大脑反应不过来英语读法，很容易瞬间掉线；同样，你在第 13 周做英文 Presentation 时也需要把公式念得地道专业。

> [!info] 课件推荐的三份官方英语读法参考手册
> - `http://www.uefap.com/speaking/symbols/symbols.htm`
> - `https://www.rpi.edu/dept/math/ms_graduate/resources/SayingMath.pdf`
> - `https://par.cse.nsysu.edu.tw/link/math-pronunciation.pdf`

### 4.1 逻辑符号（Logic）

| 符号 | 英文地道读法 | 中文含义与零基础说明 |
|---|---|---|
| $\exists$ | **there exists** | **存在**（倒过来的 E = **E**xists） |
| $\forall$ | **for all** / for every | **对所有 / 任意**（倒过来的 A = **A**ll） |
| $\sim$（或 $\neg$） | **logically not** | **逻辑非**（把真变假、把假变真） |
| $p \Rightarrow q$ | **$p$ implies $q$** / if $p$, then $q$ | **$p$ 蕴含 $q$**（只要 $p$ 成立，就能推出 $q$；$p$ 是充分条件，$q$ 是必要条件） |
| $p \iff q$ | **$p$ if and only if $q$** / $p$ and $q$ are equivalent | **当且仅当（iff）**（$p$ 和 $q$ 双向互推、完全等价） |
| $q \Rightarrow p$ | **the converse of $p \Rightarrow q$** | **逆命题（Converse）**（注意：原命题真，逆命题**不一定**真！） |

> [!warning] 千万别混淆：逆命题（Converse）vs. 逆否命题（Contrapositive）
> 设原命题 $p \Rightarrow q$：“如果是企鹅（$p$），那么它是鸟（$q$）”（**真**）。
> - **逆命题（Converse）** $q \Rightarrow p$：“如果是鸟，那么它是企鹅”（**假**！麻雀也是鸟）。
> - **逆否命题（Contrapositive）** $\sim q \Rightarrow \sim p$：“如果不是鸟，那么它不是企鹅”（**永远与原命题同真同假！**）。这是第 5.3 节逆否命题证明法的理论根基。

### 4.2 集合符号（Sets）

| 符号 | 英文地道读法 | 中文含义与零基础说明 |
|---|---|---|
| $x \in A$ | $x$ belongs to $A$ / $x$ is an element (member) of $A$ | $x$ **属于**集合 $A$（元素与集合的关系） |
| $x \notin A$ | $x$ does not belong to $A$ | $x$ **不属于**集合 $A$ |
| $A \subseteq B$ | $A$ is contained in $B$ / $A$ is a subset of $B$ | $A$ 是 $B$ 的**子集**（$A$ 里所有元素都在 $B$ 里） |
| $A \supseteq B$ | $A$ contains $B$ | $A$ **包含** $B$ |
| $A \cap B$ | $A$ cap $B$ / $A$ meet $B$ / $A$ intersection $B$ | **交集**（同时在 $A$ 和 $B$ 中的公共部分） |
| $A \cup B$ | $A$ cup $B$ / $A$ join $B$ / $A$ union $B$ | **并集**（把 $A$ 和 $B$ 的元素合在一起） |
| $A \setminus B$ | $A$ minus $B$ / the difference between $A$ and $B$ | **差集**（在 $A$ 里但不在 $B$ 里的元素） |
| $A \times B$ | $A$ cross $B$ / the Cartesian product of $A$ and $B$ | **笛卡尔积**（所有有序对 $(a,b)$，如 $\mathbb{R}\times\mathbb{R}=\mathbb{R}^2$ 平面） |

### 4.3 实数运算与上下标（Real Numbers）

| 符号 | 英文地道读法 | 中文含义 |
|---|---|---|
| $x + y$ / $x - y$ | $x$ plus $y$ / $x$ minus $y$ | 加 / 减 |
| $x \pm 1$ | $x$ plus or minus one | 正负 |
| $xy$ / $(x-y)(x+y)$ | $x$ multiplied by $y$ / $x$ minus $y$, $x$ plus $y$ | 乘 |
| $x / y$ | $x$ **over** $y$ | 分之（除以） |
| $x = 5$ / $x \neq 5$ | $x$ equals 5 / $x$ is not equal to 5 | 等于 / 不等于 |
| $x \equiv y$ / $x \not\equiv y$ | $x$ is equivalent to (identical with) $y$ / not equivalent to | 恒等于（等价于） |
| $>$, $\ge$, $<$, $\le$ | greater than / greater than or equal to / less than / less than or equal to | 大于 / 大于等于 / 小于 / 小于等于 |
| $0 < x < 1$ | zero is less than $x$ is less than one | 连不等式 |
| $\lvert x \rvert$ | **mod $x$** / **modulus $x$**（美式常说 absolute value of $x$） | 绝对值 / 模 |
| $x^2$, $x^3$, $x^4$, $x^n$ | $x$ squared / $x$ cubed / $x$ to the fourth / $x$ to the $n$th | 平方 / 立方 / 四次方 / $n$ 次方 |
| $x^{-n}$ | $x$ to the (power) minus $n$ | 负 $n$ 次方 |
| $\sqrt{x}$, $\sqrt[3]{x}$, $\sqrt[n]{x}$ | (square) root $x$ / cube root of $x$ / $n$th root of $x$ | 平方根 / 立方根 / $n$ 次方根 |
| $(x+y)^2$ | $x$ plus $y$ **all squared** | 括号整体平方（强调括号范围！） |
| $\left(\frac{x}{y}\right)^2$ | $x$ over $y$ **all squared** | 分式整体平方 |
| $n!$ | $n$ **factorial** | 阶乘（$1\times 2\times\cdots\times n$） |
| $\hat{x}$, $\bar{x}$, $\tilde{x}$ | **$x$ hat** / **$x$ bar** / **$x$ tilde** | 估计值常用 $\hat{x}$、均值常用 $\bar{x}$、误差常用 $\tilde{x}$ |
| $x_i$ | $x$ sub $i$ / $x$ subscript $i$ | 下标 $i$ |
| $\sum_{i=1}^{n} a_i$ | the sum from $i$ equals one to $n$ of $a_i$ | 求和（Sigma 记号） |

### 4.4 线性代数符号（Linear Algebra）

| 符号 | 英文地道读法 | 中文含义 |
|---|---|---|
| $\|x\|$ | **the norm (or modulus) of $x$** | 向量 $x$ 的**范数（长度）** |
| $\overrightarrow{OA}$ | vector $OA$ | 从 $O$ 指向 $A$ 的有向**向量** |
| $OA$（无箭头） | the length of the segment $OA$ | 线段 $OA$ 的长度 |
| $A^\top$（或 $A^T$） | **$A$ transpose** / the transpose of $A$ | 矩阵 $A$ 的**转置**（行变列、列变行） |
| $A^{-1}$ | **$A$ inverse** / the inverse of $A$ | 矩阵 $A$ 的**逆矩阵** |

### 4.5 函数、导数与微积分（Functions & Calculus）

| 符号 | 英文地道读法 | 中文含义 |
|---|---|---|
| $f(x)$ | **$f$ of $x$** / the function $f$ of $x$ | 函数 $f(x)$ |
| $f: S \to T$ | a function $f$ from $S$ to $T$ | 从定义域 $S$ 到陪域 $T$ 的映射 |
| $x \mapsto y$ | $x$ **maps to** $y$ / $x$ is sent to $y$ | 元素 $x$ 映到 $y$ |
| $f^{-1}(x)$ | **$f$ inverse of $x$** | 反函数（注意不是 $1/f(x)$！） |
| $f'(x)$, $f''(x)$, $f'''(x)$, $f^{(4)}(x)$ | $f$ **prime** / **double-prime** / **triple-prime** / $f$ four of $x$ | 一阶、二阶、三阶、四阶导数 |
| $\dfrac{df}{dx}$, $\dfrac{d^2 f}{dx^2}$ | "D F D X" / "D squared F D X squared" / derivative of $f$ w.r.t. $x$ | $f$ 对 $x$ 的一阶/二阶常导数 |
| $\dfrac{\partial f}{\partial x_1}$, $\dfrac{\partial^2 f}{\partial x_1^2}$ | the **partial** (second partial) derivative of $f$ with respect to $x_1$ | 偏导数 / 二阶偏导数（多变量求导） |
| $\displaystyle\int_0^\infty$ | the integral from zero to infinity | 从 $0$ 到正无穷的定积分 |
| $\lim_{x\to 0}$, $\lim_{x\to 0^+}$, $\lim_{x\to 0^-}$ | the limit as $x$ approaches zero (from above / from below) | 极限 / 右极限 / 左极限 |
| $\ln y$, $\log_e y$ | **natural log of $y$** / log to the base $e$ of $y$ | 自然对数（以 $e\approx 2.718$ 为底） |

### 4.6 复杂公式怎么念才不引起歧义？（Reading Complicated Expressions）

课件第 32–33 页特别提醒：英文口语中很多写法差异（例如 $fx$、$f(x)$、$f_x$、$\overrightarrow{FX}$，或 $x+(y+z)$ 与 $(x+y)+z$、$\sqrt{a}x+b$ 与 $\sqrt{ax+b}$、$a^n-1$ 与 $a^{n-1}$）**不会逐字念出来，通常靠上下文（Context）区分**；但在容易歧义的地方，需要用 **"the quantity ..."** 和**停顿（pause）**标出括号边界：

- $y = (x-2)^{(x+1)}$ → *"y equals **the quantity** x minus two **(pause)** all raised to **the quantity** x plus one"*
- $f(z) = (7+z)^{1/z}$ → *"f of z equals **the quantity** seven plus z raised to the one over z power"*
- $\displaystyle\sum_{i=1}^{\infty} x^i$ → *"the sum from i equals one to infinity of x to the i"*
- $\displaystyle\lim_{x\to\infty}\frac{x}{\sin x}$ → *"the limit as x goes to infinity of x over sine x"*
- $\displaystyle\lim_{n\to\infty}\sum_{i=1}^{n}\left(\frac{2i}{n}\right)\left(\frac{2}{n}\right)$ → *"the limit as n goes to infinity, of the sum from i equals one to n, of two i over n times two over n"*

---

## 5. 零基础掌握五大数学证明方法（Proof Techniques in Math）

在工科本科阶段，大家习惯的是“背公式→代数字→算答案”；到了研究生数学课，最核心的思维跃迁是**从“算出来”升级为“证出来”**——也就是证明某个规律对**无穷多个情况**都 100% 成立，而不仅仅是对某几个特例成立。

本讲系统梳理最常用的**五大数学证明武器**：

1. **直接证明（Direct Proof）**
2. **穷举法 / 分类讨论（Proof by Exhaustion / Proof by Cases）**
3. **逆否命题证明（Proof by Contrapositive）**
4. **数学归纳法（Proof by Induction）**
5. **反证法（Proof by Contradiction）**

---

### 5.1 直接证明（Direct Proof）

#### ① 直觉：顺藤摸瓜，正面平推
就像从家门口出发，一步一步踩着地砖直接走到目的地：只用**逻辑（Logic）**、题目给的**假设（Assumptions）**、**定义（Definitions）**、**公理（Axioms）**和**已知定理（Known Theorems）**，从条件 $p$ 一路推到结论 $q$。

#### ② 适用时机
只要把题目里的定义“展开成代数式”，就能顺理成章地合并化简出结论时，首选直接证明。

> [!example] 课件原题 1：证明“两个奇数（Odd Integers）之和必为偶数（Even Integer）”
> **零基础拆解思路**：
> - 先问：数学上“奇数”和“偶数”怎么严格定义？
>   - 偶数：能写成 $2 \times (\text{某个整数})$ 的数；
>   - 奇数：能写成 $2 \times (\text{某个整数}) + 1$ 的数。
> - 注意坑点：**绝对不能**把两个奇数都写成 $2k+1$（那就默认它俩相等了！），必须用两个独立的整数 $k_1, k_2$。
>
> **完整证明（Proof）**：
> 设 $n_1, n_2$ 是任意两个奇数。根据奇数的定义，存在整数 $k_1, k_2 \in \mathbb{Z}$ 使得：
>
> $$n_1 = 2k_1 + 1, \qquad n_2 = 2k_2 + 1$$
>
> 将两式相加并提取公因式 $2$：
>
> $$n_1 + n_2 = (2k_1 + 1) + (2k_2 + 1) = 2k_1 + 2k_2 + 2 = 2(k_1 + k_2 + 1)$$
>
> 由于整数对加法封闭，$m := k_1 + k_2 + 1$ 仍是一个整数。因此 $n_1 + n_2 = 2m$ 符合偶数的定义，故必为偶数。$\blacksquare$

---

### 5.2 穷举法 / 分类讨论（Proof by Exhaustion / Proof by Cases）

#### ① 直觉：化整为零，逐个击破
如果问题整体看很复杂，但所有可能的情况恰好能分成**有限个互不遗漏的小盒子**，那就把每个盒子逐一打开证明一遍。

#### ② 两步铁律（缺一不可！）
1. **证明穷尽性（Exhaustive）**：必须先说明你分出来的有限几种情况已经**覆盖了 100% 的所有可能**，没有漏网之鱼；
2. **逐一证明（Prove Separately）**：对每一种情况分别证明结论成立。

> [!info]- 🔧 前置知识速补：为什么任何整数都可以分成 $3p, 3p+1, 3p-1$ 三类？
> 根据小学学过的**带余除法（Division Algorithm）**，任何整数 $n$ 除以 $3$，余数只可能是 $0, 1, 2$ 三种之一：
> - 余数为 $0$：$n = 3p$；
> - 余数为 $1$：$n = 3p + 1$；
> - 余数为 $2$：$n = 3k + 2 = 3(k+1) - 1 = 3p - 1$（写成 $3p-1$ 比 $3k+2$ 展开立方更对称好算！）。
> 因此这 3 类严格覆盖全体整数 $\mathbb{Z}$。另外记住完全立方公式：$(a \pm b)^3 = a^3 \pm 3a^2b + 3ab^2 \pm b^3$。

> [!example] 课件原题 2：证明任何整数的**完全立方数（Perfect Cube）** $n^3$ 必然是 $9$ 的倍数、比 $9$ 的倍数多 $1$、或比 $9$ 的倍数少 $1$
> **完整证明（Proof）**：
> 任意整数 $n \in \mathbb{Z}$ 按除以 $3$ 的余数，**必然且仅能**落入以下 3 种穷尽情况之一（$p \in \mathbb{Z}$）：
>
> - **情况 1（Case 1）**：$n = 3p$
>   $$n^3 = (3p)^3 = 27p^3 = 9(3p^3)$$
>   是 $9$ 的倍数。✓
>
> - **情况 2（Case 2）**：$n = 3p + 1$
>   $$n^3 = (3p+1)^3 = 27p^3 + 27p^2 + 9p + 1 = 9(3p^3 + 3p^2 + p) + 1$$
>   比 $9$ 的倍数多 $1$。✓
>
> - **情况 3（Case 3）**：$n = 3p - 1$
>   $$n^3 = (3p-1)^3 = 27p^3 - 27p^2 + 9p - 1 = 9(3p^3 - 3p^2 + p) - 1$$
>   比 $9$ 的倍数少 $1$。✓
>
> 三种情况已覆盖全体整数且全部成立，证毕。$\blacksquare$

#### ③ 数学史上最著名的计算机穷举法：四色定理（Four Color Theorem）
课件第 50–51 页由一个攀爬架上色小问题引出传奇的**四色定理**：把平面划分成任意相邻区域（“地图”），**至多只需要 4 种颜色**就能保证所有相邻区域颜色不同。
1976 年，数学家阿佩尔与哈肯用计算机证明了它：先在理论上把无穷多种地图归约到 **1,482 种核心基础构型（Map Configurations）**，再让计算机把这 1,482 种情况逐一验证完毕——这是人类历史上第一个依赖计算机穷举证明的重大定理。

---

### 5.3 逆否命题证明（Proof by Contrapositive）

#### ① 直觉：正着走是死胡同，反着推一片坦途
直接证明 $p \Rightarrow q$ 时，有时条件 $p$ 很抽象（不好展开），而结论 $q$ 的反面 $\sim q$ 非常具体好算。此时利用逻辑等价律：

$$(p \Rightarrow q) \;\equiv\; (\sim q \Rightarrow \sim p)$$

直接改证它的**逆否命题（Contrapositive）**即可！

> [!info]- 🔧 前置知识速补：用真值表 10 秒看懂为什么 $(p\Rightarrow q)$ 和 $(\sim q \Rightarrow \sim p)$ 完全等价
> 记住蕴含式 $A \Rightarrow B$ **只有在“前真后假”时才为假**（就像老板承诺“如果业绩达标就发奖金”——只有业绩达标却不发奖金才算撒谎）：
>
> | $p$ | $q$ | 原命题 $p \Rightarrow q$ | $\sim q$ | $\sim p$ | 逆否命题 $\sim q \Rightarrow \sim p$ |
> |---|---|---|---|---|---|
> | 真 (T) | 真 (T) | **T** | F | F | **T** |
> | 真 (T) | 假 (F) | **F** | T | F | **F** |
> | 假 (F) | 真 (T) | **T** | F | T | **T** |
> | 假 (F) | 假 (F) | **T** | T | T | **T** |
>
> 两列结果一模一样！所以证完逆否命题，就 100% 等价于证完了原命题。

> [!example] 课件原题 3：设 $n$ 为整数，证明“若 $n^2$ 是偶数，则 $n$ 必为偶数”
> **为什么不用直接证明？** 如果直接从“$n^2 = 2k$”出发，两边开根号 $n = \sqrt{2k}$，你很难直接说明根号里一定能提出一个整数因子 $2$，卡住了！
>
> **改用逆否命题**：
> - 原命题：$p$（$n^2$ 是偶数）$\Rightarrow$ $q$（$n$ 是偶数）
> - 逆否命题：$\sim q$（$n$ **不是偶数，即 $n$ 是奇数**）$\Rightarrow$ $\sim p$（$n^2$ **是奇数**）
>
> **完整证明（Proof）**：
> 设 $n$ 是奇数，则存在整数 $k \in \mathbb{Z}$ 使得 $n = 2k + 1$。平方展开：
>
> $$n^2 = (2k+1)^2 = 4k^2 + 4k + 1 = 2(2k^2 + 2k) + 1$$
>
> 因为 $2k^2 + 2k \in \mathbb{Z}$，所以 $n^2$ 必为奇数。
> 至此我们证明了“若 $n$ 为奇数，则 $n^2$ 为奇数”。根据逆否命题的等价性，原命题“若 $n^2$ 为偶数，则 $n$ 必为偶数”必然成立。$\blacksquare$

---

### 5.4 数学归纳法（Proof by Induction）

#### ① 直觉：推倒无限长的多米诺骨牌
你想证明一个和自然数 $n = 1, 2, 3, \dots$ 有关的命题 $P(n)$ 对**无穷多个 $n$** 都成立，不可能一个一个验算到无穷大。怎么办？只要确保两件事：
1. **基础步骤（Base Case）**：你亲手推倒了第 1 块骨牌（证明 $P(1)$ 为真）；
2. **归纳递推步（Induction Step）**：确保任意第 $k$ 块骨牌倒下时，必定会撞倒紧挨着它的第 $k+1$ 块骨牌（在**归纳假设 Induction Hypothesis** "$P(k)$ 成立"的前提下，证明 $P(k+1)$ 成立）。

那么 $1 \to 2 \to 3 \to \dots$ 连锁反应永不停歇，所有自然数 $n \ge 1$ 全部倒下（全部成立）！

> [!warning] 归纳法最容易丢分的两个大坑
> 1. **漏掉基础步骤（Base Case）**：如果不验证 $P(1)$，就像骨牌间距排得完美，却根本没人推第一块！举个荒谬反例：命题“$n = n + 1$”满足递推步（若 $k=k+1$，两边加 $1$ 得 $k+1=k+2$），但因为 $P(1)$ 不成立，整个命题是彻底错的！
> 2. **归纳步没真正用上 $P(k)$**：如果你在推导 $P(k+1)$ 时压根没把“假设 $P(k)$ 成立”代入进去，那就不是归纳法。考试时务必明确写出“由归纳假设（by the induction hypothesis）……”。

> [!example] 课件原题 4：证明对所有正整数 $n \ge 1$，前 $n$ 个正奇数之和等于 $n^2$
> $$1 + 3 + 5 + \cdots + (2n-1) = n^2$$
>
> **先代小数字找找感觉**：
> - $n=1$: $1 = 1^2$
> - $n=2$: $1 + 3 = 4 = 2^2$
> - $n=3$: $1 + 3 + 5 = 9 = 3^2$
>
> **完整证明（Proof by Induction）**：
> 记 $P(n)$ 为等式 $1 + 3 + 5 + \cdots + (2n-1) = n^2$。
>
> 1. **基础步骤（Base Case, $n=1$）**：
>    左边仅有第一项 $2(1)-1 = 1$；右边为 $1^2 = 1$。左 $=$ 右，故 $P(1)$ 成立。✓
>
> 2. **归纳假设（Induction Hypothesis）**：
>    假设对某个正整数 $k \ge 1$，$P(k)$ 成立，即：
>    $$1 + 3 + 5 + \cdots + (2k-1) = k^2$$
>
> 3. **归纳步骤（Induction Step, 证明 $P(k+1)$）**：
>    我们要证明前 $k+1$ 个奇数之和等于 $(k+1)^2$。第 $k+1$ 个奇数是 $2(k+1)-1 = 2k+1$。把 $P(k+1)$ 的左边拆成“前 $k$ 项 $+$ 第 $k+1$ 项”，并代入归纳假设：
>    $$\underbrace{1 + 3 + 5 + \cdots + (2k-1)}_{=\,k^2\ \text{（代入归纳假设）}} + (2k+1) = k^2 + 2k + 1 = (k+1)^2$$
>    正好等于 $P(k+1)$ 的右边！因此 $P(k) \Rightarrow P(k+1)$ 成立。✓
>
> 4. **结论（Conclusion）**：由数学归纳法原理，对所有 $n \ge 1$，$P(n)$ 恒成立。$\blacksquare$

> [!tip] 在后续课程里哪里会用到归纳法？
> 下周 [Lecture 2](/posts/air5023/02-linear-algebra-i/) 证明“互异特征值对应的特征向量线性无关”，以及 [Lecture 5](/posts/air5023/05-robot-kinematics/) 和 [Lecture 7](/posts/air5023/07-dynamics/) 分析 $n$ 连杆机械臂的链式递推，都会用到归纳思维！

---

### 5.5 反证法（Proof by Contradiction）

#### ① 直觉：故意顺着“反派”的话往下推，直到它自己打自己脸
想证明陈述 $p$ 为真，但正面无从下手（尤其是证明“**不存在**某种东西”或“某个数是**无理数**”）：
1. **反设（Assume $\sim p$）**：先假装 $p$ 是**假的**；
2. **推理出矛盾（Deduce a Contradiction）**：从这个假前提一路严格推理，推出某个陈述 $R$ 同时满足 **$R$ 为真且 $\sim R$ 为真**（自相矛盾，比如推出“$1 = 0$”或“既互质又有公因子 $2$”）；
3. **定案**：既然逻辑推理每一步都没错，唯一出错的只能是第 1 步的反设——因此 $p$ 必然为真！

> [!info]- 🔧 前置知识速补：有理数、无理数与“最简分数 $\gcd(p,q)=1$”
> - **有理数（Rational Number）**：能写成两个整数之比 $\dfrac{p}{q}$ 的数。
> - **最简分数（Lowest Terms）**：任何正有理数都可以通过不断约分，约到分子 $p$ 和分母 $q$ **再也没有大于 $1$ 的公因子**为止，数学记作最大公约数 $\gcd(p, q) = 1$（又称 $p, q$ **互质 / Coprime**）。例如 $\frac{6}{8}$ 约分为 $\frac{3}{4}$，$\gcd(3,4)=1$。
> - **无理数（Irrational Number）**：**无法**写成任何两个整数之比的实数。

> [!example] 课件原题 5：证明 $\sqrt{2}$ 是**无理数（Irrational Number）**
> **完整证明（Proof by Contradiction）**：
> 1. **提出反设**：假设结论不成立，即 $\sqrt{2}$ 是**有理数**。那么存在正整数 $p, q \in \mathbb{N}$，使得 $\sqrt{2}$ 能写成**最简分数**：
>    $$\sqrt{2} = \frac{p}{q}, \qquad \gcd(p, q) = 1$$
>    （记这个前提 $R$ 为“$p$ 与 $q$ 没有公因子 $2$”）。
>
> 2. **导出 $p$ 是偶数**：两边同时平方并去分母：
>    $$2 = \frac{p^2}{q^2} \;\Longrightarrow\; p^2 = 2q^2$$
>    可见 $p^2$ 是偶数。直接调用 **5.3 节刚证好的引理**（若 $n^2$ 为偶数，则 $n$ 为偶数），立即得到 **$p$ 必为偶数**！于是可设 $p = 2m$（$m \in \mathbb{N}$）。
>
> 3. **导出 $q$ 也是偶数**：把 $p = 2m$ 代回 $p^2 = 2q^2$：
>    $$(2m)^2 = 2q^2 \;\Longrightarrow\; 4m^2 = 2q^2 \;\Longrightarrow\; q^2 = 2m^2$$
>    可见 $q^2$ 也是偶数。再次调用 5.3 节引理，得到 **$q$ 也必为偶数**！
>
> 4. **发现矛盾**：既然 $p$ 和 $q$ 都是偶数，它们至少有公因子 $2$，即 $\gcd(p,q) \ge 2$（即 $\sim R$），这与第 1 步最简分数假设 $\gcd(p,q)=1$（即 $R$）**直接矛盾**！
>
> 5. **得出结论**：反设错误，因此 $\sqrt{2}$ 必然是无理数。$\blacksquare$

> [!tip] 什么时候该选“反证法”，而不是“逆否命题”？
> - 命题长得像“如果 $p$，那么 $q$”（$p \Rightarrow q$），且把 $q$ 取反后很容易算 $\to$ 用**逆否命题**（清爽直接）。
> - 命题本身是一个**否定式断言**（如“$\sqrt{2}$ **不是**有理数”、“**不存在**最大素数”、“逆矩阵唯一，**不可能**有两个不同的逆”），把它取反后瞬间变出一个**具体可算的实体**（如分数 $p/q$，或两个不同逆矩阵 $B, C$）$\to$ 这正是**反证法**大显身手的时候！

---

## 6. 全讲知识图谱、速查表与避坑指南

### 6.1 五大证明方法“一看题就知道用哪招”速查表

| 证明方法 | English | 识别信号（什么时候用？） | 核心操作步骤 | 经典例题 |
|---|---|---|---|---|
| **直接证明** | Direct Proof | 展开定义就能顺着代换化简 | $p \to \text{定义展开} \to \text{代数推导} \to q$ | 两奇数之和为偶数 |
| **穷举法 / 分类讨论** | Proof by Exhaustion / Cases | 全体对象能切分成有限类 | ① 先证穷尽无遗漏；② 逐类全证 | $n^3 \bmod 9 \in \{0,1,8\}$；四色定理 |
| **逆否命题证明** | Proof by Contrapositive | $p\Rightarrow q$ 正推卡壳，但 $\sim q$ 极具体 | 改证 $\sim q \Rightarrow \sim p$ | $n^2$ 偶 $\Rightarrow n$ 偶 |
| **数学归纳法** | Proof by Induction | 结论对所有正整数 $n$ 成立且相邻步有递推规律 | ① 验 $P(1)$；② 假定 $P(k)$ 推出 $P(k+1)$ | $1+3+\cdots+(2n-1)=n^2$ |
| **反证法** | Proof by Contradiction | 证明“无理数 / 不存在 / 唯一性” | 假定结论不成立 $\to$ 推出 $R$ 且 $\sim R$ 矛盾 | $\sqrt{2}$ 是无理数 |

### 6.2 考试与作业最易丢分的 5 大避坑清单

1. **分类讨论不交代“已穷尽”**：直接写 Case 1, 2, 3 却不说明为什么没有 Case 4，会扣逻辑完整分。
2. **归纳法忘验 Base Case 或没用到归纳假设**：哪怕 $P(1)$ 看起来像废话，也必须单独一行写清楚左 $=$ 右。
3. **直接证明把两个独立变量写成同一个字母**：证明“两奇数之和”时若写成 $n_1=2k+1, n_2=2k+1$，就只证明了“同一奇数加自己”，直接零分！
4. **混淆逆命题与逆否命题**：要证 $p \Rightarrow q$，千万别错证成 $q \Rightarrow p$（那完全不等价！）。
5. **把“举几个成立的例子”当成证明**：验证 $n=1,2,3,100$ 都对只能建立直觉（或提出猜想），绝不是数学证明；但**只要举出 1 个反例（Counterexample）**，就足以彻底推翻一个全称命题（$\forall$）！

---

## 7. 零基础自测思考题（Self-Check Quiz）

> [!faq]- 题目 1：辨析词汇——“猜想（Conjecture）”和“公理（Axiom）”都没有证明，它们有什么本质区别？
> **解析**：
> - **公理（Axiom）**是我们**主动规定接受为真**的逻辑起点（游戏规则），本身不追求去证明它（例如加法交换律、欧氏几何平行公理）。
> - **猜想（Conjecture）**是在现有公理体系内**猜测应当为真、但人类目前还没找到证明（也没找到反例）**的待攻克难题（例如哥德巴赫猜想）。一旦未来有人给出证明，猜想就晋升为**定理（Theorem）**；一旦有人找到反例，它就被彻底推翻。

> [!faq]- 题目 2：符号翻译——请把下面这句英文读法还原成标准数学公式：*"For all epsilon greater than zero, there exists n belonging to the natural numbers such that one over n is less than epsilon."*
> **解析**：
> $$\forall \varepsilon > 0,\; \exists n \in \mathbb{N} \;\text{ such that }\; \frac{1}{n} < \varepsilon$$
> 这正是课件第 39 页的 Proposition 原例（阿基米德性质）。

> [!faq]- 题目 3：选对证明方法——如果要证明“对于任意整数 $n$，若 $3n + 2$ 是奇数，则 $n$ 是奇数”，用**直接证明**还是**逆否命题证明**更丝滑？动手证一遍！
> **解析**：
> **逆否命题证明**丝滑得多！（直接证的话 $3n+2=2k+1 \Rightarrow 3n=2k-1$ 还要再套一次奇偶讨论。）
> - **逆否命题**：若 $n$ 是偶数，则 $3n + 2$ 是偶数。
> - **证明**：设 $n$ 为偶数，则存在 $k \in \mathbb{Z}$ 使得 $n = 2k$。代入得：
>   $$3n + 2 = 3(2k) + 2 = 6k + 2 = 2(3k + 1)$$
>   因为 $3k+1 \in \mathbb{Z}$，故 $3n+2$ 是偶数。由逆否命题等价性，原命题得证。$\blacksquare$

> [!faq]- 题目 4：动手练归纳法——用数学归纳法证明对所有 $n \ge 1$，有 $1 + 2 + 3 + \cdots + n = \dfrac{n(n+1)}{2}$。
> **解析**：
> 1. **Base Case（$n=1$）**：左边 $= 1$，右边 $= \frac{1\times 2}{2} = 1$，成立。✓
> 2. **Induction Hypothesis**：假设 $n=k$ 时成立，即 $1 + 2 + \cdots + k = \frac{k(k+1)}{2}$。
> 3. **Induction Step（$n=k+1$）**：
>    $$(1 + 2 + \cdots + k) + (k+1) = \frac{k(k+1)}{2} + (k+1) = (k+1)\left(\frac{k}{2} + 1\right) = \frac{(k+1)(k+2)}{2}$$
>    恰好等于把 $n=k+1$ 代入公式的右边。由数学归纳法原理，对一切 $n \ge 1$ 成立。$\blacksquare$

> [!faq]- 题目 5：动手练反证法——仿照 $\sqrt{2}$ 的证明，简述为什么“不存在最大的偶数”？
> **解析**：
> 1. **反设**：假设存在一个最大的偶数 $M$。
> 2. **推导**：既然 $M$ 是偶数，则 $M = 2k$（$k \in \mathbb{Z}$）。那么 $M + 2 = 2(k+1)$ 也是一个偶数，且严格满足 $M + 2 > M$。
> 3. **矛盾**：我们构造出了一个比“最大偶数 $M$”更大的偶数，与 $M$ 是最大偶数矛盾！
> 4. **结论**：反设不成立，故不存在最大的偶数。$\blacksquare$

---

## 8. 本讲中英双语核心术语表（Bilingual Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
|---|---|---|
| **Deterministic System** | 确定性系统 | 没有随机干扰，同样起点永远走出完全相同结果的系统 |
| **Stochastic System** | 随机系统 | 夹杂噪声与不确定性、只能用概率分布刻画的真实世界系统 |
| **Definition** | 定义 | 给数学新概念定下的精确含义（本身无真假，只看是否清晰） |
| **Axiom** | 公理 | 无需证明、默认成立的推理地基与初始规则 |
| **Conjecture** | 猜想 | 看起来极可能为真、但至今无人证出也无人推翻的数学猜测 |
| **Proposition** | 命题 | 已证为真、有趣但重要性略次于主定理的结论 |
| **Lemma** | 引理 | 为了证明核心大定理提前铺路的“工具型”真结论 |
| **Theorem** | 定理 | 经过严密证明为真的核心王牌结论 |
| **Corollary** | 推论 | 由定理几乎一步就能免费顺推出的衍生真结论 |
| **Proof** | 证明 | 保证结论对所有适用情况必为真的严密逻辑链条 |
| **Statement** | 陈述句 / 逻辑命题 | 非真即假、绝不同时真假的数学句子 |
| **Assumption** | 假设 | 建模或证明中为简化问题而预先施加的前提条件 |
| **Converse** | 逆命题 | 把 $p \Rightarrow q$ 倒写成 $q \Rightarrow p$（与原命题不等价） |
| **Contrapositive** | 逆否命题 | 把 $p \Rightarrow q$ 改写成 $\sim q \Rightarrow \sim p$（与原命题完全等价） |
| **Direct Proof** | 直接证明 | 从条件和定义出发正面顺推直至导出结论的证明法 |
| **Proof by Exhaustion / Cases** | 穷举法 / 分类讨论 | 把全部可能切成有限个不重不漏的分支逐一证明 |
| **Proof by Contrapositive** | 逆否命题证明 | 正推困难时改为证明等价的逆否命题 $\sim q \Rightarrow \sim p$ |
| **Proof by Induction** | 数学归纳法 | 借“推倒第一块 + 任意块能撞倒下一块”证明对所有自然数成立 |
| **Base Case** | 基础步骤 | 数学归纳法中验证起点（如 $n=1$）成立的第一步 |
| **Induction Hypothesis** | 归纳假设 | 数学归纳法中暂时假定第 $k$ 步成立、用于推导第 $k+1$ 步的跳板 |
| **Proof by Contradiction** | 反证法 | 先假定结论为假，再一路推导出自相矛盾以反证原结论必真 |
| **Counterexample** | 反例 | 只需 1 个就能彻底推翻“对所有……都成立”的特殊失败案例 |
| **Rational / Irrational Number** | 有理数 / 无理数 | 能否写成两个整数之比（最简分数 $p/q$）的实数分类 |
| **Perfect Cube** | 完全立方数 | 某个整数的三次方（如 $8, 27, -1$） |
| **Sensing & Perception** | 感知与传感 | 机器人通过视觉、雷达、IMU 等获取环境与自身信息的环节 |
| **Planning & Control** | 规划与控制 | 机器人决定“怎么走”并计算指令纠正误差的决策闭环 |
| **Actuation** | 驱动与执行 | 电机、液压等执行器输出力与力矩改变物理世界状态的环节 |
| **SLAM** | 同步定位与建图 | Simultaneous Localization and Mapping，在未知环境中边画地图边确定自己位置 |

---
[📚 课程总览](/posts/air5023/00-course-index/) | 下一讲：[Lecture 2 线性代数 I：域、向量空间、基与特征值](/posts/air5023/02-linear-algebra-i/)
