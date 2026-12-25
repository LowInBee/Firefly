---
title: "Lecture 6 - 逆向运动学、雅可比矩阵与数值求解 (Inverse Kinematics & Jacobian)"
published: 2026-09-07
description: "工作空间、解析与几何逆解、Pieper 准则、雅可比矩阵、奇异位形、SVD 伪逆与阻尼最小二乘（DLS）。"
tags: ["AIR5023","AIR6023","robotics","inverse-kinematics","jacobian","numerical-ik","pseudoinverse","singularity"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 6
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/) | 下一讲：[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)

# Lecture 6：逆向运动学、雅可比矩阵与数值求解（Inverse Kinematics, Jacobian & Numerical IK）

> [!abstract] 本讲学习目标与知识地图
> 如果说 [Lecture 5 正向运动学（Forward Kinematics, FK）](/posts/air5023/05-robot-kinematics/) 是在回答**“我把每个电机转到指定角度，机械爪最终会停在空间哪里？”**，那么本讲的**逆向运动学（Inverse Kinematics, IK）**就在回答机器人控制中真正实用、也真正困难的反问题：**“我想让机械爪去抓桌上的咖啡杯，每个关节电机分别该转多少度？”**
>
> 本讲横跨两份核心课件，构成两条相辅相成的路线：
> 1. **Part 1（解析路线）**：理解 IK 为什么难（存在性/工作空间、多解性、强非线性），掌握平面 3R 机械臂的**代数解法（Algebraic Solution）**与**几何解法（Geometric Solution）**、把超越方程变多项式的**万能代换（Tangent Half-Angle Substitution）**，以及支撑绝大多数 6 轴工业机械臂的**皮珀准则（Pieper's Criterion）**与**运动学解耦（Kinematic Decoupling）**。
> 2. **Part 2（数值路线）**：当机械臂太复杂算不出解析公式时，如何通过**雅可比矩阵（Jacobian Matrix）**把弯曲的非线性问题局部拉直，配合**几何叉积构造法**、**摩尔-彭罗斯伪逆（Moore–Penrose Pseudoinverse）**、**奇异值分解（SVD）**和**阻尼最小二乘法（Damped Least Squares, DLS）**迭代逼近目标，并避开致命的**奇异位形（Singularity）**。
>
> **常用简写约定（Notation）**：本讲全程沿用课件习惯，记 $c_i = \cos\theta_i$，$s_i = \sin\theta_i$，$c_{12} = \cos(\theta_1+\theta_2)$，$s_{123} = \sin(\theta_1+\theta_2+\theta_3)$。

---

## 目录

1. [什么是逆向运动学（Inverse Kinematics, IK）？](#1-什么是逆向运动学inverse-kinematics-ik)
2. [为什么 IK 这么难？三大核心障碍与方法全景](#2-为什么-ik-这么难三大核心障碍与方法全景)
3. [解析法 IK：代数解、几何解、万能代换与皮珀准则](#3-解析法-ik代数解几何解万能代换与皮珀准则)
4. [数值法 IK：从“算公式”到“小步迭代逼近”](#4-数值法-ik从算公式到小步迭代逼近)
5. [雅可比矩阵（Jacobian Matrix）：局部线性化的核心引擎](#5-雅可比矩阵jacobian-matrix局部线性化的核心引擎)
6. [几何法构造雅可比矩阵：叉积与反对称矩阵](#6-几何法构造雅可比矩阵叉积与反对称矩阵)
7. [雅可比求逆、奇异位形、伪逆与阻尼最小二乘法](#7-雅可比求逆奇异位形伪逆与阻尼最小二乘法)
8. [终极总结：核心公式、对比表、易错点、自测题与术语表](#8-终极总结核心公式对比表易错点自测题与术语表)

---

## 1. 什么是逆向运动学（Inverse Kinematics, IK）？

### 1.1 直觉与生活画面：伸手抓杯子

想象你坐在书桌前，想伸手去拿正前方的一只咖啡杯：

- **正向运动学（Forward Kinematics, FK）**就像是闭着眼睛听指令做体操：“肩关节抬起 $30^\circ$、肘关节弯曲 $45^\circ$、手腕向右拧 $20^\circ$——请问现在你的指尖在空间什么坐标？”只要连杆长度已知，把角度代进乘法矩阵，**答案永远唯一，且一定存在**。
- **逆向运动学（Inverse Kinematics, IK）**才是你每天真正在做的事：眼睛先锁定咖啡杯的位置和握持角度（**末端执行器位姿（End-Effector Pose）**），然后大脑瞬间反算出肩膀、手肘、手腕该分别转到什么角度（**关节变量（Joint Variables）**）。

这里立刻就能感受到一个震撼的直觉差异：**保持手指牢牢捏住杯柄不动，你依然可以把手肘抬高（肘上）或者放低（肘下）！**——这说明同一个目标位姿，可能对应**不止一套**关节角度。反之，如果杯子在 3 米外的桌子上，你无论怎么掰关节都够不着——说明也可能**完全无解**。

### 1.2 关节变量（Joint Variables）回顾

根据 Part 1 课件第 4 页，工业与科研机器人最常见的两类单自由度（1-DOF）关节都可以用**单个标量数值 $q_i$**（称为第 $i$ 个关节的**关节变量（Joint Variable）**）完整描述：

- **旋转关节（Revolute Joint, R）**：$q_i = \theta_i$，表示连杆 $i$ 相对于连杆 $i-1$ 的旋转角度。
- **移动关节（Prismatic Joint, P）**：$q_i = d_i$，表示连杆 $i$ 相对于连杆 $i-1$ 沿滑轨的平移位移。

把 $n$ 个关节变量排成列向量，就得到机器人的**关节空间位形（Configuration）** $q = [q_1, q_2, \dots, q_n]^\top \in \mathbb{R}^n$。

### 1.3 严格数学定义

设 $P$ 是末端执行器（坐标系 $\{6\}$）上的一个固定点，它在末端局部坐标系下的齐次坐标为 ${}^6x$。由第 5 讲的**正向运动学（Forward Kinematics）**可知，它在基座/世界坐标系 $\{0\}$ 中的坐标为：

$$
{}^0x = {}^0T_6(q)\,{}^6x
$$

在正运动学中，关节变量 $q_i$ 是**已知数**，它们“藏”在齐次变换矩阵 ${}^0T_6(q)$ 内部。

> [!important] 逆向运动学问题的形式化定义（Part 1 Slide 5）
> 给定点 $P$ 在基座坐标系下的期望位置 ${}^0d$，**逆向运动学（Inverse Kinematics, IK）**的任务是求解关节向量 $q$，使得：
>
> $$
> {}^0T_6(q)\,{}^6x = {}^0d
> $$
>
> 更一般地，若同时指定末端执行器的期望位置与期望姿态，即给定期望齐次变换矩阵 ${}^0T_6^{\text{des}}$，则求解矩阵方程：
>
> $$
> {}^0T_6(q) = {}^0T_6^{\text{des}}
> $$

**方程数与未知数个数的“错位”**：一个 $4 \times 4$ 齐次变换矩阵去掉最后一行恒定的 $[0, 0, 0, 1]$，表面上有 **$12$ 个标量方程**（旋转矩阵 $R$ 占 $9$ 个，平移向量 $p$ 占 $3$ 个）。但因为旋转矩阵必须满足正交约束 $R^\top R = I$ 且 $\det R = +1$（一共带来 $6$ 个独立约束），所以 $9$ 个旋转元素中只有 **$3$ 个独立自由度**，加上平移的 $3$ 个自由度，总共只有 **$6$ 个独立方程**。

### 1.4 理想很丰满 vs 现实很骨感：PPP 机械臂 vs PUMA 560

为什么不能像解 $Ax = b$ 那样，直接两边左乘逆矩阵解出 $q$ 呢？看看课件第 6–9 页给出的两个极端对比就明白了！

**理想情况：笛卡尔机械臂（Cartesian Manipulator / PPP 机械臂，Part 1 Slide 6）**
想象一台 3D 打印机喷头或龙门吊（三个互相垂直的移动关节 $d_1, d_2, d_3$ 分别沿 $z_0, z_1, z_2$ 滑动）：
- 它的工作空间就是一个规规矩矩的长方体。
- 正运动学极其简单：$x = d_1,\; y = d_2,\; z = d_3$（至多差常数偏置）。
- **逆运动学一步出答案**：完全线性、互不耦合、解唯一！正如课件打趣道：*“We hope all inverse kinematics problems are so simple to solve!”*

**残酷现实：6 自由度全旋转工业臂（以 PUMA 560 为例，Part 1 Slides 7–9）**
现实中的工业机械臂（如 KUKA、PUMA 560）为了兼顾大范围与高灵活性，通常采用 6 个**旋转关节（6R）**串联：
- 腰部（Waist, Joint 1，行程 $308^\circ$）、肩部（Shoulder, Joint 2，$314^\circ$）、肘部（Elbow, Joint 3，$292^\circ$）、腕部旋转（Wrist Rotation, Joint 4，$578^\circ$）、腕部弯曲（Wrist Bend, Joint 5，$244^\circ$）、法兰旋转（Flange Rotation, Joint 6，$534^\circ$）。
- 把 6 个连杆的 DH 变换矩阵连乘得到 ${}^0T_6$，你会得到 **12 个令人头皮发麻的强耦合超越方程**（Part 1 Slide 9）：

$$
\begin{aligned}
r_{11} &= c_1 \big[c_{23}(c_4 c_5 c_6 - s_4 s_6) - s_{23} s_5 c_6\big] + s_1 (s_4 c_5 c_6 + c_4 s_6) \\
r_{21} &= s_1 \big[c_{23}(c_4 c_5 c_6 - s_4 s_6) - s_{23} s_5 c_6\big] - c_1 (s_4 c_5 c_6 + c_4 s_6) \\
r_{31} &= -s_{23}(c_4 c_5 c_6 - s_4 s_6) - c_{23} s_5 c_6 \\
r_{12} &= c_1 \big[c_{23}(-c_4 c_5 s_6 - s_4 c_6) + s_{23} s_5 s_6\big] + s_1 (c_4 c_6 - s_4 c_5 s_6) \\
r_{22} &= s_1 \big[c_{23}(-c_4 c_5 s_6 - s_4 c_6) + s_{23} s_5 s_6\big] - c_1 (c_4 c_6 - s_4 c_5 s_6) \\
r_{32} &= -s_{23}(-c_4 c_5 s_6 - s_4 c_6) + c_{23} s_5 s_6 \\
r_{13} &= -c_1 (c_{23} c_4 s_5 + s_{23} c_5) - s_1 s_4 s_5 \\
r_{23} &= -s_1 (c_{23} c_4 s_5 + s_{23} c_5) + c_1 s_4 s_5 \\
r_{33} &= s_{23} c_4 s_5 - c_{23} c_5 \\
p_x &= c_1 \big[a_2 c_2 + a_3 c_{23} - d_4 s_{23}\big] - d_3 s_1 \\
p_y &= s_1 \big[a_2 c_2 + a_3 c_{23} - d_4 s_{23}\big] + d_3 c_1 \\
p_z &= -a_3 s_{23} - a_2 s_2 - d_4 c_{23}
\end{aligned}
$$

*(注：Part 1 Slide 9 原片中 $r_{11}$ 末尾有笔误写成了 $s_4 s_5$ 与 $s_5 c_5$，且 $r_{21}$ 少了一个右中括号，此处已按标准 PUMA 560 运动学补正，方便对照理解。)*

看一眼就知道：未知数 $\theta_1, \dots, \theta_6$ 不仅被包在 $\sin$、$\cos$ 里面，还以**角度之和**（如 $\theta_2+\theta_3$）的形式层层相乘！**线性代数的矩阵求逆在这里完全无能为力**——这正是我们必须学习一整讲 IK 的根本原因。

---

## 2. 为什么 IK 这么难？三大核心障碍与方法全景

Part 1 Slide 10 用三个直击灵魂的问题概括了 IK 的全部难点：
1. **解的存在性（Existence）**：目标点够得着吗？（可能**无解**）
2. **多解性（Multiplicity）**：超越函数求反函数天生多值，该选哪一套姿势？（可能**多解**甚至**无穷多解**）
3. **强非线性与求解方法（Nonlinearity & Solvers）**：面对一堆 $\sin/\cos$ 联立方程，到底怎么算？

> [!tip] 一句话建立心智模型
> - **正向运动学（FK）**是标准的**单值映射** $q \mapsto x$：便宜、唯一、定义域处处有效。
> - **逆向运动学（IK）**是棘手的**逆关系** $x \mapsto q$：昂贵、多值、且仅在工作空间内部有定义。

### 2.1 障碍一：存在性与工作空间（Workspace）

**生活直觉**：如果把你固定在椅子上，你的手能碰到的所有地方构成一个立体区域，叫做**工作空间（Workspace）**。但“指尖勉强够到杯子边沿”和“手能从上、下、左、右任何角度轻松拿住杯子”完全是两码事！由此引出两个极其常考的概念（Part 1 Slide 11）：

> [!important] 工作空间的两种严格定义
> - **可达工作空间（Reachable Workspace）**：机械臂末端执行器能够**以至少一种姿态（at least one orientation）**到达的空间体积集合。
> - **灵巧工作空间（Dexterous Workspace）**：机械臂末端执行器能够**以任意姿态（all orientations）**到达的空间体积集合。在该空间内的每一点，末端都可以朝任意方向任意旋转。

显然，永远成立包含关系：

$$
\text{灵巧工作空间（Dexterous Workspace）} \subseteq \text{可达工作空间（Reachable Workspace）}
$$

**经典设计讨论：平面 2R 机械臂的工作空间长什么样？（Part 1 Slide 12）**

考虑两根长度分别为 $L_1, L_2$ 的平面连杆，分析课件提出的三个关键问题：

1. **若 $L_1 = L_2$ 且关节可 $360^\circ$ 无限制旋转**：
   手臂完全伸直最远可达 $L_1 + L_2 = 2L_1$；完全折回时两杆重合，末端可以精确回到基座原点（最近距离 $0$）。因此**可达工作空间是半径为 $2L_1$ 的实心圆盘**。
2. **若 $L_1 \neq L_2$ 且关节可 $360^\circ$ 无限制旋转**：
   手臂完全折叠后，较长连杆多出来的那一段缩不回去！基座周围会出现一个半径为 $|L_1 - L_2|$ 的“**盲区空洞**”。因此**可达工作空间是一个圆环（Annulus）**：
   $$
   |L_1 - L_2| \le \sqrt{x^2 + y^2} \le L_1 + L_2
   $$
3. **如果 $\theta_1, \theta_2$ 不能旋转满 $360^\circ$（存在物理关节限位）呢？**
   真实的机械臂有线缆和机械挡块，关节活动范围受限（如前文 PUMA 560 肘部只有 $292^\circ$）。这会把原本完美的圆盘/圆环“啃掉”一大块，变成月牙形或扇环形，**实际可达空间严格小于理论几何空间**。
4. **平面 2R 的灵巧工作空间有多大？**
   答案是**空集（$\varnothing$）**！因为平面上指定一个点的位置 $(x, y)$ 就已经消耗掉了全部 2 个自由度，末端朝向彻底被锁死，不可能“任意调整姿态”。想在平面上拥有非空的灵巧工作空间，至少需要 **3 个自由度（如平面 3R 机械臂）**。

> [!warning] ⚠️ 高频踩坑警报：先查工作空间，再跑求解器！
> 在工程中，如果给**数值 IK 求解器**喂了一个在工作空间之外的目标点，程序不会友好地告诉你“无解”，而是会反复迭代直到达到最大次数、报错发散或停在边界上。**存在性检查本质上就是工作空间检查**。

### 2.2 障碍二：多解性（Multiple Solutions）与选解原则

为什么 IK 常常有多个解？从数学上看，$\cos\theta = 0.5$ 在 $(-180^\circ, 180^\circ]$ 内就有 $+60^\circ$ 和 $-60^\circ$ 两个解；从几何上看，机械臂的不同连杆折叠方式可以凑出同一个末端位姿：

- **PUMA 560（6R 球形腕工业臂，Part 1 Slide 13）**：课件展示了极具代表性的 **4 种臂部构型**——**左肩/右肩（Left-arm / Right-arm）** $\times$ **肘上/肘下（Elbow-up / Elbow-down）**，它们让夹爪停在完全相同的空间位置和朝向。再加上手腕的 **2 种翻转（Wrist Flip / Non-Flip）**，一共有最多 $2 \times 2 \times 2 = \mathbf{8}$ **组解**！
- **平面 3R 机械臂（Part 1 Slide 14）**：当末端的位置 $(x, y)$ 和朝向 $\phi$ 都固定时，手腕位置也就固定了，前两根连杆有 **肘上（Elbow-up）** 和 **肘下（Elbow-down）** 两组解（若不指定末端朝向 $\phi$，则有无穷多组解）。

**那么多解，机器人到底该听哪一个？（Part 1 Slide 15）**

在实际控制中，我们通常综合以下四条准则来筛选唯一执行解：

| 筛选准则 | 英文术语 | 核心逻辑与工程意义 |
| --- | --- | --- |
| **最近解优先** | Shortest Travel / Closest Solution | 选择在关节空间中离**当前位形 $q_{\text{curr}}$ 距离最近**的解（$\min \lVert q - q_{\text{curr}} \rVert$），让电机少转、省电且轨迹连续 |
| **物理限位约束** | Joint Limits | 剔除超出电机机械行程 $[\theta_i^{\min}, \theta_i^{\max}]$ 的不可行解 |
| **碰撞与避障** | Obstacle Avoidance | 剔除连杆会撞到桌面、工件或机身的解（例如桌面上方优先选“肘上”避开桌面） |
| **远离奇异与平滑性** | Smoothness & Singularity Avoidance | 剔除需要跨越奇异位形或导致构型突变的解 |

> [!tip] 为什么“最近解”在连续轨迹跟踪中生死攸关？
> 机械臂画直线或写字时，控制器每秒要调用几百到上千次 IK。如果前一毫秒选的是“肘上”，下一毫秒突然跳成了“肘下”，机械臂会试图在 $1\text{ ms}$ 内瞬间翻转整个大臂，导致**剧烈抖动甚至撞机**！因此，**分支连续性（Branch Continuity）**是工程选解的第一铁律。

### 2.3 IK 求解方法全景图（Taxonomy of IK Methods）

面对 IK 问题，学术界和工业界发展出四大技术路线（Part 1 Slide 16）：

```mermaid
flowchart TD
    IK["逆向运动学求解方法 (IK Methods)"] --> A["解析法 / 闭式法 (Analytical / Closed-Form)"]
    IK --> B["数值法 / 迭代法 (Numerical / Iterative)"]
    IK --> C["数据驱动法 (Data-Driven / Learning)"]
    IK --> D["混合法 (Hybrid Methods)"]

    A --> A1["代数解法 (Algebraic Solution)"]
    A --> A2["几何解法 (Geometric Solution)"]
    A --> A3["球形腕解耦 (Pieper's Criterion)"]

    B --> B1["雅可比伪逆法 (Pseudoinverse)"]
    B --> B2["阻尼最小二乘法 (DLS / Levenberg-Marquardt)"]
    B --> B3["转置雅可比 / CCD / 共轭梯度"]

    C --> C1["神经网络映射 (Neural Network IK)"]
    D --> D1["解析降维 + 数值精修"]
```

| 方法类别 | 核心思想 | 优势（Pros） | 劣势（Cons） |
| --- | --- | --- | --- |
| **解析法（Analytical）** | 通过代数消元或平面几何推导显式闭式公式 | 一次算出**全部解**；能精确判定是否无解；运行速度极快（微秒级）；无需初值与调参 | 推导繁琐易错；**一机一公式**，换个构型就得重推；通用 6R/冗余臂往往无解析解 |
| **数值法（Numerical）** | 从初值 $q_0$ 出发，沿误差下降方向反复迭代 | **通吃任意构型**（含 7-DOF 冗余臂、人形机器人） | 依赖初值种子；通常只返回一个局部解；速度较慢；在**奇异点附近易发散或卡死** |
| **数据驱动（Data-Driven）** | 用神经网络直接学习映射 $x \mapsto q$ | 推理瞬间完成；可拟合极复杂结构 | 需要大量训练数据；缺乏严格精度与收敛保证；泛化能力受限 |
| **混合法（Hybrid）** | 解析法消去部分自由度 + 数值法求剩余变量 | 兼顾速度、通用性与收敛可靠性 | 系统工程实现相对复杂 |

---

## 3. 解析法 IK：代数解、几何解、万能代换与皮珀准则

在动手推导公式前，先花 1 分钟把要用到的中学三角和编程函数“武器库”擦亮！

> [!info]- 🔧 前置知识速补：三角恒等式、余弦定理与双参数反正切 `Atan2(y, x)`
> 如果你对三角公式有点生疏，这 4 条公式就是整个第 3 章的全部地基：
> 1. **勾股恒等式**：$\sin^2\theta + \cos^2\theta = 1$。
> 2. **和差角公式**：
>    - $\cos(\alpha \pm \beta) = \cos\alpha\cos\beta \mp \sin\alpha\sin\beta$
>    - $\sin(\alpha \pm \beta) = \sin\alpha\cos\beta \pm \cos\alpha\sin\beta$
>    - $\tan(\alpha - \beta) = \dfrac{\tan\alpha - \tan\beta}{1 + \tan\alpha\tan\beta}$
> 3. **余弦定理（Law of Cosines）**：在三边长为 $a, b, c$ 且 $c$ 的对角为 $\gamma$ 的三角形中：
>    $$
>    c^2 = a^2 + b^2 - 2ab\cos\gamma
>    $$
>    特别地，若外角为 $\theta_2$，则三角形内角为 $\gamma = \pi - \theta_2$，由于 $\cos(\pi - \theta_2) = -\cos\theta_2$，公式里的减号变成**加号**：$c^2 = a^2 + b^2 + 2ab\cos\theta_2$。
> 4. **为什么机器人学永远用 `Atan2(y, x)` 而不用 `acos` 或 `atan(y/x)`？**
>    - 单参数 `atan(y/x)` 只看比值 $y/x$，分不清第一象限 $(+1, +1)$ 和第三象限 $(-1, -1)$，值域只有 $(-\frac{\pi}{2}, \frac{\pi}{2})$，而且 $x=0$ 时直接除零崩溃！
>    - 单参数 `acos(c)` 值域只有 $[0, \pi]$，完全丢失了负角度（例如分不清 $+60^\circ$ 和 $-60^\circ$）。
>    - **双参数反正切 `Atan2(y, x)`** 同时接收 $\sin$ 分量（$y$）和 $\cos$ 分量（$x$）的符号，能够**无歧义地覆盖完整圆周 $(-\pi, \pi]$**，且 $x=0$ 时安全返回 $\pm\frac{\pi}{2}$！在机器人 IK 代码里请把 `Atan2` 焊死在手里。

### 3.1 代数解法（Algebraic Solution）：平面 3R 机械臂全步拆解

考虑 Part 1 Slides 18–24 的经典**平面 3R 机械臂（Planar 3R Manipulator）**：三个旋转关节的转轴全部垂直于纸面（互相平行），连杆长度分别为 $l_1, l_2, l_3$。

> [!warning] ⚠️ 坐标系对齐提醒（避免和第 5 章混淆！）
> 请仔细观察 Part 1 Slide 18–19：这里我们把坐标系 `{3}` 建立在**手腕关节（第 3 关节轴心）**上，先求腕部坐标系 `{3}` 相对于基座 `{0}` 的变换 ${}^{\text{Base}}T_{\text{Wrist}} = {}^0T_3$。因此位置 $(x, y)$ 是**腕心**坐标，式子里只出现 $l_1, l_2$ 而不含 $l_3$！
>
> 如果题目给的是最末端指尖的坐标 $(x_e, y_e)$ 和总朝向 $\phi$，只需先做一步“回退”算出腕心坐标，即可直接套用下面的全部公式：
>
> $$
> x = x_e - l_3 \cos\phi, \qquad y = y_e - l_3 \sin\phi
> $$

#### 第 1 步：列出正运动学与目标位姿的对应方程

由第 5 讲正运动学，腕部坐标系相对于基座为：

$$
{}^{\text{Base}}T_{\text{Wrist}} = {}^0T_3 =
\begin{bmatrix}
c_{123} & -s_{123} & 0 & l_1 c_1 + l_2 c_{12} \\
s_{123} &  c_{123} & 0 & l_1 s_1 + l_2 s_{12} \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

给定期望的腕部目标位置 $(x, y)$ 与总姿态角 $\phi = \theta_1 + \theta_2 + \theta_3$，期望变换矩阵为：

$$
{}^{\text{Base}}T_{\text{Wrist}}^{\text{des}} =
\begin{bmatrix}
c_\phi & -s_\phi & 0 & x \\
s_\phi &  c_\phi & 0 & y \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

逐项比对矩阵元素，得到关于 $(\theta_1, \theta_2, \theta_3)$ 的 **4 个非线性方程**：

$$
c_\phi = c_{123}, \qquad s_\phi = s_{123}, \qquad x = l_1 c_1 + l_2 c_{12}, \qquad y = l_1 s_1 + l_2 s_{12}
$$

前两个方程只是说明 $\theta_1 + \theta_2 + \theta_3 = \phi$，真正的核心难点在于从后两个方程里解出 $\theta_1$ 和 $\theta_2$。

#### 第 2 步：核心招式一——平方相加消元法求 $\theta_2$

$\theta_1$ 同时出现在两个式子里很烦人，怎么一口气把它干掉？**把 $x$ 和 $y$ 分别平方再相加**，利用 $c_1^2 + s_1^2 = 1$ 瞬间消掉 $\theta_1$！

$$
\begin{aligned}
x^2 + y^2 &= (l_1 c_1 + l_2 c_{12})^2 + (l_1 s_1 + l_2 s_{12})^2 \\
&= l_1^2 \underbrace{(c_1^2 + s_1^2)}_{=1} + l_2^2 \underbrace{(c_{12}^2 + s_{12}^2)}_{=1} + 2 l_1 l_2 \underbrace{(c_1 c_{12} + s_1 s_{12})}_{=\cos((\theta_1+\theta_2)-\theta_1) = \cos\theta_2} \\
&= l_1^2 + l_2^2 + 2 l_1 l_2 c_2
\end{aligned}
$$

移项直接解出 $c_2 = \cos\theta_2$：

$$
c_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2}
$$

**存在性检查（工作空间验证，Part 1 Slide 21）**：因为实数角的余弦值必须满足 $-1 \le c_2 \le 1$，我们必须先检查：

$$
\left| \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2} \right| \le 1 \iff (l_1 - l_2)^2 \le x^2 + y^2 \le (l_1 + l_2)^2
$$

如果 $|c_2| > 1$，立刻停止——**目标超出可达工作空间，无解！**

若 $|c_2| \le 1$，则由勾股恒等式，正弦值 $s_2$ 有**正负两个分支**（这就是肘下/肘上多解的代数起源！）：

$$
s_2 = \pm \sqrt{1 - c_2^2}
$$

再用双参数反正切算出 $\theta_2$：

$$
\theta_2 = \operatorname{Atan2}(s_2,\; c_2)
$$

*(注：Part 1 Slide 22 指出，取 $+$ 和 $-$ 两个分支分别对应一组独立的 $\theta_2$，后续每个 $\theta_2$ 都会各自推导出一套专属的 $(\theta_1, \theta_3)$。)*

#### 第 3 步：核心招式二——极坐标代换法（辅助角公式）求 $\theta_1$

现在 $\theta_2$ 已经成了已知数，我们把 $x, y$ 中的 $c_{12}, s_{12}$ 用和角公式展开，把未知的 $c_1, s_1$ 提取出来：

$$
\begin{aligned}
x &= l_1 c_1 + l_2(c_1 c_2 - s_1 s_2) = \underbrace{(l_1 + l_2 c_2)}_{k_1} c_1 - \underbrace{(l_2 s_2)}_{k_2} s_1 \\
y &= l_1 s_1 + l_2(s_1 c_2 + c_1 s_2) = \underbrace{(l_1 + l_2 c_2)}_{k_1} s_1 + \underbrace{(l_2 s_2)}_{k_2} c_1
\end{aligned}
$$

其中 $k_1 = l_1 + l_2 c_2$ 和 $k_2 = l_2 s_2$ 全是已知实数！怎么从 $x = k_1 c_1 - k_2 s_1$ 和 $y = k_1 s_1 + k_2 c_1$ 中解出 $\theta_1$？

**妙招：把 $(k_1, k_2)$ 看成直角坐标系里的一个点，写成极坐标 $(r\cos\gamma,\; r\sin\gamma)$！**

令：

$$
r = +\sqrt{k_1^2 + k_2^2}, \qquad \gamma = \operatorname{Atan2}(k_2,\; k_1)
$$

则必然有 $k_1 = r\cos\gamma$，$k_2 = r\sin\gamma$。代入方程并两边同除以 $r$（注意 $r = \sqrt{x^2+y^2} > 0$）：

$$
\begin{aligned}
\frac{x}{r} &= \cos\gamma\cos\theta_1 - \sin\gamma\sin\theta_1 = \cos(\gamma + \theta_1) \\
\frac{y}{r} &= \cos\gamma\sin\theta_1 + \sin\gamma\cos\theta_1 = \sin(\gamma + \theta_1)
\end{aligned}
$$

再次调用 `Atan2`（正缩放因子 $1/r$ 不改变象限和角度）：

$$
\gamma + \theta_1 = \operatorname{Atan2}\!\left(\frac{y}{r},\; \frac{x}{r}\right) = \operatorname{Atan2}(y,\; x)
$$

移项得最终闭式解：

$$
\theta_1 = \operatorname{Atan2}(y,\; x) - \operatorname{Atan2}(k_2,\; k_1)
$$

#### 第 4 步：顺手算出 $\theta_3$

$$
\theta_3 = \phi - \theta_1 - \theta_2 = \operatorname{Atan2}(s_\phi,\; c_\phi) - \theta_1 - \theta_2
$$

> [!tip] 课件特别提示（Part 1 Slide 24）
> 当机械臂有两根或更多连杆在同一个平面内运动时，推导过程中**极其频繁地出现关节角之和**（如 $\theta_1+\theta_2$、$\theta_1+\theta_2+\theta_3$）。记住**“平方相加消元 + 极坐标 $(r,\gamma)$ 合并”**这套组合拳，几乎能通杀所有平面解析 IK 题！

---

### 3.2 几何解法（Geometric Solution）：把空间拆成平面三角形

**核心思想（Part 1 Slides 25–27）**：尝试把机械臂的空间几何分解为若干个**平面三角形问题**。当连杆扭角 $\alpha_i = 0^\circ$ 或 $\pm 90^\circ$ 时尤其好用——一眼就能看出连杆落在哪个平面里！

1. **用余弦定理求 $\theta_2$**：
   连接基座原点与腕心 $(x, y)$，构成边长为 $l_1$、$l_2$ 和 $r = \sqrt{x^2+y^2}$ 的三角形。由图可见肘部外角为 $\theta_2$，对应内角为 $\pi - \theta_2$：
   $$
   x^2 + y^2 = l_1^2 + l_2^2 - 2 l_1 l_2 \cos(\pi - \theta_2) = l_1^2 + l_2^2 + 2 l_1 l_2 \cos\theta_2
   $$
   于是：
   $$
   \theta_2 = \pm\cos^{-1}\!\left(\frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2}\right)
   $$
   （取正号为肘下解，取负号为镜像对称的肘上解。）

2. **用角度差求 $\theta_1$**：
   如图所示（Part 1 Slide 25 & 27），定义两个辅助角：
   - $\alpha$：从 $x$ 轴到基座-腕心连线的仰角，$\tan\alpha = \dfrac{y}{x}$；
   - $\beta$：连杆 $l_1$ 与基座-腕心连线之间的夹角。将 $l_2$ 沿 $l_1$ 延长线和垂直方向分解，直角边分别为 $l_1 + l_2\cos\theta_2$ 和 $l_2\sin\theta_2$，故：
     $$
     \tan\beta = \frac{l_2 \sin\theta_2}{l_1 + l_2 \cos\theta_2}
     $$
   由图直接读出 $\theta_1 = \alpha - \beta$。代入正切差角公式 $\tan(\alpha - \beta) = \dfrac{\tan\alpha - \tan\beta}{1 + \tan\alpha\tan\beta}$：
   $$
   \tan\theta_1 = \frac{\dfrac{y}{x} - \dfrac{l_2\sin\theta_2}{l_2\cos\theta_2 + l_1}}{1 + \dfrac{y}{x}\cdot\dfrac{l_2\sin\theta_2}{l_2\cos\theta_2 + l_1}} = \frac{y(l_2\cos\theta_2 + l_1) - x l_2\sin\theta_2}{x(l_2\cos\theta_2 + l_1) + y l_2\sin\theta_2}
   $$
   注意分子正是 $y k_1 - x k_2$，分母正是 $x k_1 + y k_2$！实际写代码时同样写成 $\theta_1 = \operatorname{Atan2}(y k_1 - x k_2,\; x k_1 + y k_2)$ 即可全象限无错——与代数解法 100% 等价！

> [!tip] 代数法 vs 几何法：怎么选？
> - **几何法**用来**建立直觉**：画张三角形就能一眼看出肘上/肘下两支解，以及拉直时的奇异点。
> - **代数法**用来**写代码与推广高维**：不用画图、不易漏掉负号或象限情况，能直接推广到三维 6R 机械臂。

---

### 3.3 一步不跳手算例题：平面 3R 解析 IK 全流程

> [!example] 例题 3.1：平面 3R 机械臂解析 IK 手算（含代数法 + 几何法 + FK 验算）
> **已知**：某平面 3R 机械臂连杆长度 $l_1 = 1,\; l_2 = 1$。要求腕部坐标系 `{3}` 到达目标位置 $(x, y) = (1, 1)$，且末端总姿态角 $\phi = 90^\circ$。求所有关节角解 $(\theta_1, \theta_2, \theta_3)$。
>
> **步骤 1：检查可达工作空间并求 $c_2$**
> $$
> c_2 = \frac{x^2 + y^2 - l_1^2 - l_2^2}{2 l_1 l_2} = \frac{1^2 + 1^2 - 1^2 - 1^2}{2 \times 1 \times 1} = \frac{0}{2} = 0
> $$
> 因为 $|c_2| = 0 \le 1$，目标在工作空间圆盘（半径 $2$）内部，**解存在**！
>
> **步骤 2：求 $s_2$ 与 $\theta_2$（分裂出 2 个分支）**
> $$
> s_2 = \pm\sqrt{1 - c_2^2} = \pm\sqrt{1 - 0} = \pm 1
> $$
>
> - **分支 A（肘下解，取 $s_2 = +1$）**：
>   - $\theta_2 = \operatorname{Atan2}(+1, 0) = +90^\circ$
>   - $k_1 = l_1 + l_2 c_2 = 1 + 1\times 0 = 1$，$k_2 = l_2 s_2 = 1 \times (+1) = 1$
>   - $\theta_1 = \operatorname{Atan2}(y, x) - \operatorname{Atan2}(k_2, k_1) = \operatorname{Atan2}(1, 1) - \operatorname{Atan2}(1, 1) = 45^\circ - 45^\circ = 0^\circ$
>   - $\theta_3 = \phi - \theta_1 - \theta_2 = 90^\circ - 0^\circ - 90^\circ = 0^\circ$
>   - **第一组解**：$(\theta_1, \theta_2, \theta_3) = (0^\circ,\; +90^\circ,\; 0^\circ)$。
>   - *画面感*：大臂水平向右伸到 $(1,0)$，小臂垂直向上折到 $(1,1)$，手腕笔直朝上。
>
> - **分支 B（肘上解，取 $s_2 = -1$）**：
>   - $\theta_2 = \operatorname{Atan2}(-1, 0) = -90^\circ$
>   - $k_1 = 1 + 0 = 1$，$k_2 = 1 \times (-1) = -1$
>   - $\theta_1 = \operatorname{Atan2}(1, 1) - \operatorname{Atan2}(-1, 1) = 45^\circ - (-45^\circ) = +90^\circ$
>   - $\theta_3 = \phi - \theta_1 - \theta_2 = 90^\circ - 90^\circ - (-90^\circ) = +90^\circ$
>   - **第二组解**：$(\theta_1, \theta_2, \theta_3) = (+90^\circ,\; -90^\circ,\; +90^\circ)$。
>   - *画面感*：大臂垂直向上伸到 $(0,1)$，小臂水平向右折到 $(1,1)$，手腕再向上拐 $90^\circ$ 保持朝上！
>
> **步骤 3：几何法交叉验证（以分支 A $\theta_2 = +90^\circ$ 为例）**
> - $\tan\alpha = \dfrac{1}{1} = 1 \implies \alpha = 45^\circ$；$\tan\beta = \dfrac{1\cdot\sin 90^\circ}{1\cdot\cos 90^\circ + 1} = 1 \implies \beta = 45^\circ$；
> - $\theta_1 = \alpha - \beta = 0^\circ$，完全一致！
>
> **步骤 4：正运动学（FK）回代验算**
> - 分支 A：$x = \cos 0^\circ + \cos 90^\circ = 1$，$y = \sin 0^\circ + \sin 90^\circ = 1$，$\theta_1+\theta_2+\theta_3 = 90^\circ$ ✅
> - 分支 B：$x = \cos 90^\circ + \cos 0^\circ = 1$，$y = \sin 90^\circ + \sin 0^\circ = 1$，$\theta_1+\theta_2+\theta_3 = 90^\circ$ ✅

---

### 3.4 万能代换 / 半角正切代换（Tangent Half-Angle Substitution）

在更复杂的空间 6R 机械臂解析推导中，经常会撞见形如

$$
a\cos\theta + b\sin\theta = c
$$

的**超越方程（Transcendental Equation）**。除了上面用的极坐标法，还有一个更强大的代数杀手锏——**万能代换 / 半角正切代换（Tangent Half-Angle / Weierstrass Substitution，Part 1 Slide 28）**，它能把**任意含 $\sin\theta$ 和 $\cos\theta$ 的超越方程一键变成关于单个变量 $u$ 的多项式方程**！

#### 公式与手推证明

令 $u = \tan\dfrac{\theta}{2}$，则：

$$
\cos\theta = \frac{1 - u^2}{1 + u^2}, \qquad \sin\theta = \frac{2u}{1 + u^2}
$$

**一步不跳的推导**：
1. 先由 $\sec^2\frac{\theta}{2} = 1 + \tan^2\frac{\theta}{2} = 1 + u^2$，倒过来立刻得到 $\cos^2\frac{\theta}{2} = \dfrac{1}{1+u^2}$。
2. 利用二倍角公式：
   - $\sin\theta = 2\sin\frac{\theta}{2}\cos\frac{\theta}{2} = 2\dfrac{\sin(\theta/2)}{\cos(\theta/2)}\cos^2\frac{\theta}{2} = \dfrac{2u}{1+u^2}$；
   - $\cos\theta = \cos^2\frac{\theta}{2} - \sin^2\frac{\theta}{2} = \cos^2\frac{\theta}{2}\left(1 - \tan^2\frac{\theta}{2}\right) = \dfrac{1-u^2}{1+u^2}$。✅

#### 代入求解 $a\cos\theta + b\sin\theta = c$

将两式代入原方程，两边同乘 $(1+u^2)$ 去分母：

$$
a(1 - u^2) + 2bu = c(1 + u^2)
$$

整理成标准一元二次方程：

$$
(a + c)u^2 - 2bu + (c - a) = 0
$$

套用一元二次求根公式（注意二次项系数为 $a+c$，一次项为 $-2b$，常数项为 $c-a$）：

$$
u = \frac{2b \pm \sqrt{4b^2 - 4(a+c)(c-a)}}{2(a+c)} = \frac{b \pm \sqrt{b^2 - (c^2 - a^2)}}{a+c}
$$

最终结论：

$$
u = \tan\frac{\theta}{2} = \frac{b \pm \sqrt{a^2 + b^2 - c^2}}{a + c} \implies \theta = 2\arctan(u)
$$

**判别式的物理直觉**：根号内部是 $\Delta = a^2 + b^2 - c^2$。因为 $a\cos\theta + b\sin\theta$ 的最大振幅恰好是 $\sqrt{a^2+b^2}$，所以：
- $\Delta < 0$（$|c| > \sqrt{a^2+b^2}$）：**无实数解**（超出可达范围）；
- $\Delta = 0$（$|c| = \sqrt{a^2+b^2}$）：两解合并为一解（恰好触及边界）；
- $\Delta > 0$（$|c| < \sqrt{a^2+b^2}$）：**两个不同实解**。

> [!example] 例题 3.2：用万能代换求解 $\cos\theta + \sin\theta = 1$
> 对应系数 $a = 1,\; b = 1,\; c = 1$。
> 1. 检查判别式：$a^2 + b^2 - c^2 = 1 + 1 - 1 = 1 > 0$（有 2 个解）。
> 2. 代入公式：
>    $$
>    u = \frac{1 \pm \sqrt{1}}{1 + 1} = \frac{1 \pm 1}{2}
>    $$
> 3. 解得：
>    - $u_1 = 1 \implies \dfrac{\theta_1}{2} = 45^\circ \implies \theta_1 = 90^\circ$（验算：$\cos 90^\circ + \sin 90^\circ = 1$ ✅）
>    - $u_2 = 0 \implies \dfrac{\theta_2}{2} = 0^\circ \implies \theta_2 = 0^\circ$（验算：$\cos 0^\circ + \sin 0^\circ = 1$ ✅）

> [!warning] ⚠️ 边界陷阱警报：当分母 $a + c = 0$ 时怎么办？
> 当 $a + c = 0$ 时，二次项 $(a+c)u^2$ 消失，方程退化为线性方程 $2bu = 2c$，只算出一个有限根 $u = c/b$。另一个根去哪了？因为此时 $\theta = \pi$ 恰好满足 $a\cos\pi + b\sin\pi = -a = c$，而 $u = \tan(\pi/2) \to \infty$！**代码实现时必须单独检查 $a + c = 0$ 的情况，把 $\theta = \pi$ 补回来！**

---

### 3.5 皮珀准则（Pieper's Criterion）与运动学解耦（Kinematic Decoupling）

前面看到 PUMA 560 的 12 个方程乱如麻团，凭什么工程师却能为它写出漂亮的解析解？背后的定海神针就是机器人学最著名的定理之一——**皮珀准则（Pieper's Criterion，Part 1 Slides 29–30）**！

> [!important] 皮珀定理（Pieper's Theorem）
> 对于 **6 自由度（6-DOF）** 串联机械臂，如果**有三个相邻关节的转轴相交于空间同一点**（或者三轴互相平行），那么该机械臂**必然存在解析解（闭式解）**。

**关于皮珀准则的 3 个关键认知**：
1. **它是充分条件（Sufficient Condition），不是必要条件**：满足皮珀准则一定有解析解；不满足的个别特殊结构（如某些特定偏置的 UR 机械臂利用三个平行轴）也可能有解析解，但一般任意 6R 机械臂没有闭式解。
2. **它直接塑造了现代工业机械臂的长相**：看看工厂里的 PUMA 560、ABB、KUKA、FANUC 六轴臂，它们的最后三个关节（关节 4、5、6）的轴线被刻意设计成交于同一个点——称为**球形腕（Spherical Wrist）**，交点叫做**腕心（Wrist Center）**（对照 Part 1 Slides 7–8 里的 `{4}`, `{5}`, `{6}` 坐标系原点，它们全部重合在这个点上！）。
3. **核心魔法——运动学解耦（Kinematic Decoupling）**：
   想象你握紧拳头，手腕不管怎么转圈、弯曲、拧动，**手腕关节中心点本身的空间位置 $(x, y, z)$ 纹丝不动！**
   也就是说，**腕心位置只取决于前 3 个关节 $(\theta_1, \theta_2, \theta_3)$**，与后 3 个关节 $(\theta_4, \theta_5, \theta_6)$ 毫无关系！这样原本 6 个未知数纠缠在一起的噩梦，瞬间被一刀切成了两个轻松的 3 自由度子问题：

```mermaid
flowchart LR
    T["期望末端位姿 0_T_6_des"] --> P1["步骤 1：计算腕心位置 0_P_4ORG"]
    P1 --> S1["位置子问题 (仅含 θ1, θ2, θ3)：0_P_4ORG = 0_T_1 · 1_T_2 · 2_T_3 · 3_P_4ORG"]
    S1 --> Q1["解出前三个关节 (θ1, θ2, θ3) → 算出 0_R_3"]
    Q1 --> S2["姿态子问题 (仅含 θ4, θ5, θ6)：3_R_6 = (0_R_3)^T · 0_R_6_des"]
    T --> S2
    S2 --> Q2["提取 Z-Y-Z 欧拉角解出 (θ4, θ5, θ6)"]
    Q2 --> Out["汇总最多 2×2×2 = 8 组闭式解"]
```

**两个子问题的数学公式**：
1. **平移/位置子问题（求 $\theta_1, \theta_2, \theta_3$）**：
   $$
   {}^0P_{4\text{ORG}} = {}^0T_1(\theta_1)\,{}^1T_2(\theta_2)\,{}^2T_3(\theta_3)\,{}^3P_{4\text{ORG}} = \begin{bmatrix} x \\ y \\ z \\ 1 \end{bmatrix}
   $$
   用前面讲过的代数/几何消元技巧解出 $(\theta_1, \theta_2, \theta_3)$（通常产生 $2 \times 2 = 4$ 组肩/肘构型）。
2. **旋转/姿态子问题（求 $\theta_4, \theta_5, \theta_6$）**：
   一旦 $(\theta_1, \theta_2, \theta_3)$ 已知，旋转矩阵 ${}^0R_3(\theta_1, \theta_2, \theta_3)$ 就是已知数！利用旋转矩阵正交性 $({}^0R_3)^{-1} = ({}^0R_3)^\top$，立刻剥离出后三个关节的相对旋转矩阵：
   $$
   {}^3R_6(\theta_4, \theta_5, \theta_6) = \big({}^0R_3\big)^\top \, {}^0R_6^{\text{des}}
   $$
   球形腕的 ${}^3R_6$ 本质上就是一组标准 **Z-Y-Z（或 Z-X-Z）欧拉角（Euler Angles）**！直接套用 [Lecture 5](/posts/air5023/05-robot-kinematics/) 的欧拉角反解公式即可解出 $(\theta_4, \theta_5, \theta_6)$（每个位置解又对应 $2$ 组手腕正/反翻转，共 $4 \times 2 = 8$ 组解）。

---

## 4. 数值法 IK：从“算公式”到“小步迭代逼近”

如果手头是一台 **7 自由度冗余臂**（如 Franka Panda、KUKA iiwa）、一台不满足皮珀准则的异形机械臂，甚至是一台全身 30 个关节的**人形机器人**，你根本推不出解析公式。此时就轮到 Part 2 课件的主角——**数值解法（Numerical Solution）**登场！

### 4.1 数值法的直觉：蒙着眼睛走下山

想象你在黑夜里站在山坡上，想走到山谷最低点（误差为 $0$ 的目标位姿）：
- 你没有整座山的地图（没有解析公式），但你脚下能感受到哪个方向是**下坡**（局部导数 / 梯度）。
- 于是你从当前站的位置（**初始种子位形（Seed Configuration） $q_0$**）出发，朝下坡迈一小步到 $q_1$，再测一次坡度迈到 $q_2$……直到脚下离谷底足够近（误差小于阈值 $\varepsilon$），就大功告成！

### 4.2 数值 IK 的统一迭代框架（Part 2 Slides 5–6）

几乎所有数值 IK 算法本质上都是一个**优化问题（Optimization Problem）**，共享以下 4 步通用骨架：

1. **定义任务空间误差函数 $f(q)$**：不再直接盯着坐标本身，而是盯着“目标位置与当前正运动学位置之间的差距”：
   $$
   f(q) = {}^0x^{\text{des}} - \text{FK}(q)
   $$
2. **给定初始种子位形（Seed Configuration） $q_0$**：工程中通常直接取机器人**当前的实时关节角**，这样收敛最快且自然选到“最近解”。
3. **迭代更新**：生成一串关节位形序列 $q_1, q_2, \dots, q_k$，使误差范数 $\|f(q_k)\|$ 逐步减小。
4. **终止条件（Termination Criteria）**：当满足以下任一条件时停止循环：
   - 误差降到容差阈值以下：$\|f(q_k)\| < \varepsilon$（**成功收敛**）；
   - 迭代次数超过上限 $k > N_{\max}$（**超时放弃**，通常意味着目标不可达或陷入局部极小值）。

*(Part 2 Slide 8 展示了 3 连杆平面机械臂在圆形工作空间内，通过数值迭代一步步把末端牵引到红色目标点的经典演示。)*

### 4.3 常见数值 IK 算法家族（Part 2 Slide 7）

| 算法名称 | 核心更新思想 | 一句话点评 |
| --- | --- | --- |
| **雅可比伪逆法（Pseudoinverse Method）** | $\Delta q = J^+ \Delta x$ | **本讲核心主力**；满秩时收敛快、物理意义清晰，但奇异点附近会爆炸 |
| **转置雅可比法（Transpose Jacobian）** | $\Delta q = \alpha J^\top \Delta x$ | 不用求逆、计算极便宜且永不爆炸；但收敛慢，步长 $\alpha$ 需要调 |
| **循环坐标下降（Cyclic Coordinate Descent, CCD）** | 从末端往基座，每次只调一个关节对准目标 | 实现极简，游戏动画骨骼常用；但运动轨迹有时不够自然 |
| **阻尼最小二乘法（Damped Least Squares, DLS）** | $\Delta q = J^\top (JJ^\top + \lambda^2 I)^{-1} \Delta x$ | **工业界最稳健首选**；巧妙压制奇异点爆炸（详见第 7.5 节） |
| **共轭梯度法（Conjugate Gradient Method）** | 利用历史搜索方向构造共轭下降方向 | 迭代步数少，适合大规模高自由度优化 |
| **神经网络法（Neural Network-based）** | 数据拟合逆映射 $x \mapsto q$ | 推理极快，但精度与安全边界难以严格保证 |

**关键问题来了**：在第 3 步“如何算出这一步该调整多少关节角 $\Delta q$，才能让末端误差 $\Delta x$ 迅速缩小？”——答案就在接下来的核心武器：**雅可比矩阵（Jacobian Matrix）**！

---

## 5. 雅可比矩阵（Jacobian Matrix）：局部线性化的核心引擎

> [!info]- 🔧 前置知识速补：多元函数偏导数与一阶泰勒展开（以直代曲）
> 如果你对高等数学里的“偏导数”和“微分”已经模糊，记住下面两个大白话概念就够了：
> 1. **偏导数（Partial Derivative） $\dfrac{\partial x}{\partial \theta_1}$**：当你的机械臂有多个关节 $(\theta_1, \theta_2, \dots)$ 时，**把其他所有关节锁死不动，只把第 1 个关节轻轻拧动一点点**，看末端坐标 $x$ 变化得有多快（即“变化率 / 灵敏度”）。
>    - 常用求导公式：$(\sin\theta)' = \cos\theta$，$(\cos\theta)' = -\sin\theta$。
>    - 链式法则：对 $\cos(\theta_1 + \theta_2)$ 求 $\theta_1$ 的偏导，把 $\theta_2$ 当常数，结果是 $-\sin(\theta_1+\theta_2) \cdot 1$。
> 2. **一阶泰勒展开（First-Order Taylor Expansion）**：对于一元函数 $y = f(x)$，只要步长 $\Delta x$ 足够小，曲线就能用切线来近似：$\Delta y \approx f'(x)\,\Delta x$。
>    推广到多元函数 $y = f(x_1, x_2)$，总变化量约等于各个变量单独贡献的变化量叠加（**全微分**）：
>    $$
>    \Delta y \approx \frac{\partial f}{\partial x_1}\Delta x_1 + \frac{\partial f}{\partial x_2}\Delta x_2
>    $$
>    **把很多个输出变量的全微分整齐叠成矩阵，那个装满偏导数的矩阵，就是雅可比矩阵！**

### 5.1 为什么雅可比矩阵是机器人学的“瑞士军刀”？

在 Part 2 Slide 10 中，老师直呼它为 *"The famous Jacobian Matrix, or 'Jacobian' for short in robotics!"*，因为它在整个机器人学里身兼三大重任：

1. **速度映射（Velocity Mapping）**：把关节转速 $\dot{q}$ 线性映射到末端在世界坐标系中的线速度与角速度 $v = J(q)\dot{q}$。
2. **静力学/力矩映射（Force–Torque Mapping）**：把末端受到的外力/力矩 $F$ 映射回各关节需要抵抗的电机力矩 $\tau = J^\top(q) F$（将在 [Lecture 7 动力学](/posts/air5023/07-dynamics/) 中大放异彩！）。
3. **数值逆运动学引擎（Numerical IK Engine）**：把非线性的位姿求解转化为局部线性的 $\Delta q = J^+\Delta x$ 迭代步进。

### 5.2 数学定义：从全微分到速度方程（Part 2 Slides 11–14）

假设有 6 个输出函数，每个都是 6 个自变量的函数：

$$
\begin{cases}
y_1 = f_1(x_1, x_2, x_3, x_4, x_5, x_6) \\
\vdots \\
y_6 = f_6(x_1, x_2, x_3, x_4, x_5, x_6)
\end{cases}
\quad \Longleftrightarrow \quad Y = F(X)
$$

对每一行求全微分（链式法则）：

$$
\delta y_i = \frac{\partial f_i}{\partial x_1}\delta x_1 + \frac{\partial f_i}{\partial x_2}\delta x_2 + \cdots + \frac{\partial f_i}{\partial x_6}\delta x_6 \qquad (i = 1, \dots, 6)
$$

写成紧凑的矩阵向量乘法形式：

$$
\delta Y = \frac{\partial F}{\partial X}\,\delta X \implies \delta Y = J(X)\,\delta X
$$

> [!important] 雅可比矩阵的定义与速度映射
> 偏导数矩阵 $J(X) = \dfrac{\partial F}{\partial X}$ 称为**雅可比矩阵（Jacobian Matrix）**。
> 将 $\delta Y = J(X)\,\delta X$ 两边同时除以微小时间间隔 $\delta t$，立刻得到**速度映射关系**：
>
> $$
> \dot{Y} = J(X)\,\dot{X}
> $$
>
> 在机器人学中，记末端执行器在笛卡尔空间的广义速度为 $v$，关节速度为 $\dot{q}$，则：
>
> $$
> v = J(q)\,\dot{q} \qquad \text{（微小位移形式：}\Delta r \approx J(q)\,\Delta q\text{）}
> $$

**两个必须刻在脑子里的性质**：
- **雅可比是时变线性变换（Time-Varying Linear Transformation）**：$J(q)$ 依赖于当前关节角 $q$！它只在**当前这一瞬间**是精确的线性映射；下一毫秒机械臂动了一点，$q$ 变了，$J(q)$ 也随之改变。
- **$J$ 可以是方阵，也可以是长方形矩阵（非方阵）**。

---

### 5.3 手算例题（微积分偏导法）：平面 2R 与平面 3R 雅可比

> [!example] 例题 5.1：平面 2 连杆机械臂的雅可比矩阵（Part 2 Slides 15–16）
> **正运动学**：
> $$
> x = L_1\cos\theta_1 + L_2\cos(\theta_1 + \theta_2), \qquad y = L_1\sin\theta_1 + L_2\sin(\theta_1 + \theta_2)
> $$
> **逐项求偏导**：
> - $\dfrac{\partial x}{\partial \theta_1} = -L_1\sin\theta_1 - L_2\sin(\theta_1+\theta_2)$
> - $\dfrac{\partial x}{\partial \theta_2} = -L_2\sin(\theta_1+\theta_2)$（注意第一项不含 $\theta_2$，求偏导为 $0$！）
> - $\dfrac{\partial y}{\partial \theta_1} = L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2)$
> - $\dfrac{\partial y}{\partial \theta_2} = L_2\cos(\theta_1+\theta_2)$
>
> **写成矩阵形式 $\Delta r = J\Delta q$**：
> $$
> \begin{bmatrix} dx \\ dy \end{bmatrix}
> =
> \underbrace{\begin{bmatrix}
> -L_1 s_1 - L_2 s_{12} & -L_2 s_{12} \\
>  L_1 c_1 + L_2 c_{12} &  L_2 c_{12}
> \end{bmatrix}}_{J \in \mathbb{R}^{2\times 2}}
> \begin{bmatrix} d\theta_1 \\ d\theta_2 \end{bmatrix}
> $$

> [!example] 例题 5.2：平面 3 连杆机械臂的雅可比矩阵（Part 2 Slides 17–18）
> 现在多加一根连杆 $L_3$，正运动学为末端指尖位置：
> $$
> x = L_1 c_1 + L_2 c_{12} + L_3 c_{123}, \qquad y = L_1 s_1 + L_2 s_{12} + L_3 s_{123}
> $$
> 同样逐项求偏导，得到 **$2 \times 3$ 雅可比矩阵**：
> $$
> J =
> \begin{bmatrix}
> \dfrac{\partial x}{\partial \theta_1} & \dfrac{\partial x}{\partial \theta_2} & \dfrac{\partial x}{\partial \theta_3} \\[8pt]
> \dfrac{\partial y}{\partial \theta_1} & \dfrac{\partial y}{\partial \theta_2} & \dfrac{\partial y}{\partial \theta_3}
> \end{bmatrix}
> =
> \begin{bmatrix}
> -L_1 s_1 - L_2 s_{12} - L_3 s_{123} & -L_2 s_{12} - L_3 s_{123} & -L_3 s_{123} \\
>  L_1 c_1 + L_2 c_{12} + L_3 c_{123} &  L_2 c_{12} + L_3 c_{123} &  L_3 c_{123}
> \end{bmatrix}
> $$
> **检查维度（Part 2 Slide 18 特别提问！）**：$2$ 行（任务空间只有 $x, y$ 两个位置坐标）$\times$ $3$ 列（$3$ 个关节）$= 2 \times 3$！这是一个**胖矩阵（列多于行）**，说明对纯位置控制任务而言，这个机械臂是**冗余机械臂（Redundant Manipulator）**——多出了 1 个自由度可以在末端不动的情况下调整自身姿态。

---

### 5.4 雅可比矩阵的维度纪律与“列视角”（Part 2 Slides 19–23）

记住铁律：**行对应任务空间坐标（Task Coordinates），列对应关节变量（Joints）**！

| 任务类型 | 末端速度 $v$ 维度 | 关节速度 $\dot{q}$ 维度 | 雅可比矩阵 $J$ 维度 |
| --- | --- | --- | --- |
| 平面位置 $(x, y)$ | $2 \times 1$ | $n \times 1$ | $2 \times n$ |
| 三维空间位置 $(x, y, z)$ | $3 \times 1$ | $n \times 1$ | $3 \times n$ |
| 完整空间位姿 $(x, y, z, \alpha, \beta, \gamma)$ | $6 \times 1$（$3\times 1$ 线速度 + $3\times 1$ 角速度） | $n \times 1$ | $6 \times n$ |

特别是对于通用 6 关节空间机器人，$q \in \mathbb{R}^{6\times 1}$，$v = [\dot{P}_x, \dot{P}_y, \dot{P}_z, \omega_x, \omega_y, \omega_z]^\top \in \mathbb{R}^{6\times 1}$，此时 $J \in \mathbb{R}^{6\times 6}$ 为方阵。

**按列拆解视角（Column-wise Representation，Part 2 Slide 23）**：

$$
J = \begin{bmatrix} J_1 & J_2 & \cdots & J_n \end{bmatrix}, \qquad
J_i = \begin{bmatrix}
\partial P_x / \partial q_i \\
\partial P_y / \partial q_i \\
\partial P_z / \partial q_i \\
\partial O_x / \partial q_i \\
\partial O_y / \partial q_i \\
\partial O_z / \partial q_i
\end{bmatrix}
$$

其中 $P$ 代表**位置（Position）**，$O$ 代表**姿态（Orientation）**。

**每一列 $J_i$ 的物理含义极其直观**：**锁死其他所有关节，只让第 $i$ 个关节以单位速度（$\dot{q}_i = 1$）转动/滑动时，末端执行器产生的瞬时线速度和角速度！**最终末端总速度，就是所有关节各自贡献的速度矢量之和：$v = J_1 \dot{q}_1 + J_2 \dot{q}_2 + \cdots + J_n \dot{q}_n$。

### 5.5 几何直觉：雅可比的本质就是“线性近似”！（Part 2 Slide 24）

Part 2 Slide 24 用一张非常精彩的三联图揭示了雅可比的灵魂：
- 图中画了一根 3 连杆平面机械臂，分别锁死其余两关节，只转动第 1、第 2 或第 3 个关节。
- 当第 $i$ 个关节单独转动时，末端执行器的**真实轨迹是一段圆弧（虚线弧）**，圆心就是第 $i$ 个关节的转轴！
- 而雅可比矩阵的第 $i$ 列 $J_i$，画出来就是**圆弧在当前末端点处的那条切线（实线直线）**！

> [!important] 一句话参透雅可比
> **The nature of Jacobian is linear approximation!（雅可比的本质就是线性近似！）**
> 只要步长 $\Delta q$ 足够小，切线几乎紧贴圆弧；但如果步长 $\Delta q$ 迈得太大，切线就会飞离圆弧产生明显误差——这正是为什么数值 IK **不能一步到位，必须小步迭代、每走一步就重新算一次新切线（新雅可比）**的原因！

---

## 6. 几何法构造雅可比矩阵：叉积与反对称矩阵

对于 2R、3R 机械臂，把正运动学写出来求偏导还算轻松；可如果面对 6 轴 PUMA 560 那种十几行长的三角连乘式，靠手求偏导简直是灾难！
既然刚才发现了**“雅可比第 $i$ 列 = 仅第 $i$ 关节以单位速度运动时末端的速度”**，我们完全可以用高中/大一物理的刚体旋转速度公式直接**几何组装（Geometric Jacobian）**每一列，**连一个偏导数都不用求**！

> [!info]- 🔧 前置知识速补：向量叉积（Cross Product）与刚体旋转线速度 $v = \omega \times r$
> 想象一把电风扇在旋转：
> - 旋转轴方向（按右手螺旋定则：四指顺着转动方向弯曲，大拇指指向的方向）用单位向量 $\hat{\omega}$ 表示，转速大小是 $\dot{\theta}$，合起来叫**角速度矢量** $\boldsymbol{\omega} = \hat{\omega}\dot{\theta}$。
> - 从转轴上任意一点指向扇叶尖端的位置矢量记为 $\mathbf{r}$。
> - 扇叶尖端飞出去的**瞬时线速度矢量**方向既垂直于转轴 $\boldsymbol{\omega}$、又垂直于半径臂 $\mathbf{r}$，大小等于转速 $\times$ 垂直旋转半径（$|\boldsymbol{\omega}||\mathbf{r}|\sin\theta$）——这在数学上精准对应**向量叉积（Cross Product）**：
>   $$
>   \mathbf{v} = \boldsymbol{\omega} \times \mathbf{r}
>   $$

### 6.1 向量叉积与反对称矩阵 $[\mathbf{a}]_\times$ 完整复习（Part 2 Slides 26–28）

两个三维向量 $\mathbf{a}, \mathbf{b} \in \mathbb{R}^3$ 的**叉积（Cross Product）**结果仍是一个**三维向量**：
- **长度**：$|\mathbf{a} \times \mathbf{b}| = |\mathbf{a}|\,|\mathbf{b}|\sin\theta$（几何上恰好等于以 $\mathbf{a}, \mathbf{b}$ 为邻边的**平行四边形面积**）。
- **方向**：满足**右手定则（Right-Hand Rule）**——右手四指从 $\mathbf{a}$ 转向 $\mathbf{b}$，大拇指指向即为 $\mathbf{a} \times \mathbf{b}$ 的方向。

#### 数值计算的两种等价写法（必须滚瓜烂熟！）

1. **三阶行列式展开法（手算最不易错）**：
   $$
   \mathbf{a} \times \mathbf{b}
   =
   \begin{vmatrix}
   \vec{i} & \vec{j} & \vec{k} \\
   a_1 & a_2 & a_3 \\
   b_1 & b_2 & b_3
   \end{vmatrix}
   =
   \begin{vmatrix} a_2 & a_3 \\ b_2 & b_3 \end{vmatrix}\vec{i}
   -
   \begin{vmatrix} a_1 & a_3 \\ b_1 & b_3 \end{vmatrix}\vec{j}
   +
   \begin{vmatrix} a_1 & a_2 \\ b_1 & b_2 \end{vmatrix}\vec{k}
   =
   \begin{bmatrix}
   a_2 b_3 - a_3 b_2 \\
   a_3 b_1 - a_1 b_3 \\
   a_1 b_2 - a_2 b_1
   \end{bmatrix}
   $$
   *(注意中间 $\vec{j}$ 项前面有一个**负号**！)*

2. **反对称矩阵（Skew-Symmetric Matrix）乘法（编程与线性代数推导神器！）**：
   $$
   \mathbf{a} \times \mathbf{b} = [\mathbf{a}]_\times \mathbf{b} =
   \begin{bmatrix}
   0 & -a_3 & a_2 \\
   a_3 & 0 & -a_1 \\
   -a_2 & a_1 & 0
   \end{bmatrix}
   \begin{bmatrix} b_1 \\ b_2 \\ b_3 \end{bmatrix}
   $$
   矩阵 $[\mathbf{a}]_\times$ 满足 $[\mathbf{a}]_\times^\top = -[\mathbf{a}]_\times$，称为向量 $\mathbf{a}$ 对应的**反对称矩阵（Skew-Symmetric Matrix）**。它把叉积变成了普通矩阵乘法，将在下一讲 [Lecture 7](/posts/air5023/07-dynamics/) 中用于推导旋转矩阵导数 $\dot{R} = [\boldsymbol{\omega}]_\times R$！

#### 叉积核心代数性质（Part 2 Slide 28）
- 分配律：$\mathbf{a} \times (\mathbf{b} + \mathbf{c}) = \mathbf{a} \times \mathbf{b} + \mathbf{a} \times \mathbf{c}$
- 数乘结合：$\mathbf{a} \times (k\mathbf{c}) = k(\mathbf{a} \times \mathbf{c})$
- **反交换律**：$\mathbf{a} \times \mathbf{b} = -\mathbf{b} \times \mathbf{a}$（顺序不能随便换！）
- 平行判据：$\mathbf{a} \times \mathbf{b} = \mathbf{0} \iff \mathbf{a}$ 与 $\mathbf{b}$ 平行
- 标准正交基循环规律：$\vec{i}\times\vec{i} = \vec{j}\times\vec{j} = \vec{k}\times\vec{k} = \mathbf{0}$；顺循环 $\vec{i}\times\vec{j}=\vec{k},\; \vec{j}\times\vec{k}=\vec{i},\; \vec{k}\times\vec{i}=\vec{j}$，逆循环取负。

---

### 6.2 几何法组装雅可比各列（Part 2 Slide 25）

只需从正向运动学中读取每个关节轴在基座坐标系下的**单位方向向量**和**关节原点位置**，即可一秒写出任意 6-DOF 甚至 100-DOF 机械臂的完整 $6 \times n$ 雅可比矩阵：

1. **若第 $i$ 关节为旋转关节（Revolute Joint）**：
   设 $\boldsymbol{\omega}_i \in \mathbb{R}^3$ 为第 $i$ 关节转轴的单位向量（通常即坐标系 $\{i-1\}$ 的 $z$ 轴方向 $z_{i-1}$），$\mathbf{r}_i = \mathbf{p}_{\text{end}} - \mathbf{p}_{\text{joint } i}$ 为**从第 $i$ 关节指向末端执行器的位置矢量**。
   当第 $i$ 关节以 $\dot{q}_i$ 转动时，末端获得线速度 $(\boldsymbol{\omega}_i \times \mathbf{r}_i)\dot{q}_i$ 和角速度 $\boldsymbol{\omega}_i \dot{q}_i$，故第 $i$ 列为：
   $$
   J_i = \begin{bmatrix} \boldsymbol{\omega}_i \times \mathbf{r}_i \\ \boldsymbol{\omega}_i \end{bmatrix} \in \mathbb{R}^{6 \times 1}
   $$

2. **若第 $i$ 关节为移动关节（Prismatic Joint）**：
   设 $\text{axis}_i \in \mathbb{R}^3$ 为第 $i$ 关节滑轨的单位方向向量。纯平移只产生沿滑轨方向的线速度，**不产生任何旋转角速度**，故下半块全为 $0$：
   $$
   J_i = \begin{bmatrix} \text{axis}_i \\ 0 \\ 0 \\ 0 \end{bmatrix} \in \mathbb{R}^{6 \times 1}
   $$

*(注：Part 2 Slide 25 记为 $[\omega_i \times r_i]^T$ 等是将行向量转置为列向量排入矩阵的简写，实际拼出的 $J_i$ 是标准的 $6 \times 1$ 列向量。)*

---

### 6.3 一步不跳手算例题：用几何叉积法重算平面 2R 雅可比（还原 Part 2 Slide 29！）

> [!example] 例题 6.1：几何法计算平面 2R 机械臂雅可比（验证与偏导法完全一致！）
> **已知**：平面 2 连杆机械臂在 $xy$ 平面内运动，末端位置为：
> $$
> x = L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2), \qquad y = L_1\sin\theta_1 + L_2\sin(\theta_1+\theta_2)
> $$
> 两个旋转关节的转轴均垂直纸面向外（即 $+z$ 方向），因此单位转轴向量均为：
> $$
> \boldsymbol{\omega}_1 = \boldsymbol{\omega}_2 = \begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}
> $$
>
> **计算第 1 列 $J_1$（关节 1 在原点 $(0,0,0)$）**：
> - 从关节 1 指向末端的矢量：$\mathbf{r}_1 = \begin{bmatrix} x \\ y \\ 0 \end{bmatrix}$。
> - 做叉积：
>   $$
>   \boldsymbol{\omega}_1 \times \mathbf{r}_1 =
>   \begin{vmatrix}
>   \vec{i} & \vec{j} & \vec{k} \\
>   0 & 0 & 1 \\
>   x & y & 0
>   \end{vmatrix}
>   = (0\cdot 0 - 1\cdot y)\vec{i} - (0\cdot 0 - 1\cdot x)\vec{j} + (0\cdot y - 0\cdot x)\vec{k}
>   = \begin{bmatrix} -y \\ x \\ 0 \end{bmatrix}
>   $$
> - 取平面 $(x, y)$ 分量：
>   $$
>   J_1 = \begin{bmatrix} -y \\ x \end{bmatrix} = \begin{bmatrix} -L_1\sin\theta_1 - L_2\sin(\theta_1+\theta_2) \\ L_1\cos\theta_1 + L_2\cos(\theta_1+\theta_2) \end{bmatrix}
>   $$
>
> **计算第 2 列 $J_2$（关节 2 在 $(L_1 c_1, L_1 s_1, 0)$）**：
> - 从关节 2 指向末端的矢量（恰好就是第 2 根连杆本身！）：
>   $$
>   \mathbf{r}_2 = \mathbf{p}_{\text{end}} - \mathbf{p}_{\text{joint }2} = \begin{bmatrix} L_2\cos(\theta_1+\theta_2) \\ L_2\sin(\theta_1+\theta_2) \\ 0 \end{bmatrix}
>   $$
> - 做叉积：
>   $$
>   \boldsymbol{\omega}_2 \times \mathbf{r}_2 =
>   \begin{vmatrix}
>   \vec{i} & \vec{j} & \vec{k} \\
>   0 & 0 & 1 \\
>   L_2\cos(\theta_1+\theta_2) & L_2\sin(\theta_1+\theta_2) & 0
>   \end{vmatrix}
>   = \begin{bmatrix} -L_2\sin(\theta_1+\theta_2) \\ L_2\cos(\theta_1+\theta_2) \\ 0 \end{bmatrix}
>   $$
> - 取平面 $(x, y)$ 分量：
>   $$
>   J_2 = \begin{bmatrix} -L_2\sin(\theta_1+\theta_2) \\ L_2\cos(\theta_1+\theta_2) \end{bmatrix}
>   $$
>
> **拼装结果**：$J = [J_1\;\; J_2]$ 与例题 5.1 用微积分求偏导算出来的矩阵**一字不差，完全一致！** ✅
> 更妙的是，几何法直接省去了对复杂复合三角函数求导的麻烦，只需知道各关节坐标做一次 $3\times 3$ 叉积，天然适合计算机高速计算！

---

## 7. 雅可比求逆、奇异位形、伪逆与阻尼最小二乘法

### 7.1 朴素求逆为什么会翻车？（Part 2 Slides 31–32）

拿到 $\Delta r = J\,\Delta q$ 之后，最自然的念头就是两边左乘 $J^{-1}$：

$$
\Delta q = J^{-1}\,\Delta r
$$

但课件立刻抛出灵魂一问：**“However, is $J$ invertible?”（$J$ 真的可逆吗？）**

只有当矩阵 $J$ **既是方阵，又满秩（$\det J \neq 0$）**时，常规逆矩阵 $J^{-1}$ 才存在！现实中它经常遭遇**两大死穴**：
1. **非方阵（Non-Square，$m \neq n$）**：例如平面 3R 冗余臂（$2 \times 3$）或 7 轴工业臂（$6 \times 7$），压根就没有传统意义上的逆矩阵！
2. **奇异位形（Singularity，$\det J = 0$ 或秩亏 Rank-Deficient）**：哪怕 $J$ 是方阵，在某些特定姿势下行列式恰好变成 $0$，$J^{-1}$ 不存在，而在接近这个姿势时 $J^{-1}$ 会**爆炸到趋近无穷大**！

---

### 7.2 奇异位形（Singularity）：手臂伸直为什么往外推不动？

**生活直觉**：现在请你把自己的右臂**完全笔直地向前伸直**（肘关节弯曲角 $\theta_2 = 0^\circ$），保持肩膀固定不动，试着让指尖**再往前多伸 1 毫米**——你会发现无论肩膀和手肘以多快的速度旋转，指尖在第一瞬间只能**向上或向下画圆弧（切向运动）**，绝对不可能沿着手臂延长线往外伸（径向运动）！

在机器人学中，这种**机械臂瞬间丧失了至少一个空间运动方向自由度**的特殊姿势，就叫**奇异位形（Singularity / Singular Configuration）**！

#### 平面 2R 奇异条件的完整手算推导

把例题 5.1 的 $2 \times 2$ 雅可比矩阵拿来算行列式：

$$
\begin{aligned}
\det J &=
\begin{vmatrix}
-L_1 s_1 - L_2 s_{12} & -L_2 s_{12} \\
 L_1 c_1 + L_2 c_{12} &  L_2 c_{12}
\end{vmatrix} \\
&= (-L_1 s_1 - L_2 s_{12})(L_2 c_{12}) - (-L_2 s_{12})(L_1 c_1 + L_2 c_{12}) \\
&= -L_1 L_2 s_1 c_{12} \cancel{- L_2^2 s_{12} c_{12}} + L_1 L_2 s_{12} c_1 \cancel{+ L_2^2 s_{12} c_{12}} \\
&= L_1 L_2 (s_{12} c_1 - c_{12} s_1)
\end{aligned}
$$

套用正弦差角公式 $\sin(A-B) = \sin A\cos B - \cos A\sin B$（令 $A = \theta_1+\theta_2,\; B = \theta_1$）：

$$
\det J = L_1 L_2 \sin\theta_2
$$

令 $\det J = 0$，由于连杆长度 $L_1, L_2 > 0$，唯一条件是：

$$
\sin\theta_2 = 0 \iff \theta_2 = 0 \text{（手臂完全伸直）} \quad \text{或} \quad \theta_2 = \pi \text{（手臂完全折叠）}
$$

**看懂背后深刻的三位一体等价性**：
- **几何视角**：$\theta_2 = 0$ 或 $\pi$ 时，两根连杆共线，关节 1 和关节 2 产生的末端切向速度方向**完全平行**，所以雅可比矩阵的两列变得**线性相关（Linearly Dependent）**，无法张成整个二维平面（失去径向运动能力）。这叫做**边界奇异（Boundary Singularity）**。
- **扩展到三维 6R**：除了伸直/折叠的边界奇异，球形腕在 $\theta_5 = 0$ 时关节 4 与关节 6 的转轴重合，即使手臂在工作空间正中间也会丢掉一个自由度，称为**内部奇异 / 腕部奇异（Internal / Wrist Singularity）**。
- **控制灾难视角**：因为 $J^{-1} \propto \dfrac{1}{\det J} = \dfrac{1}{L_1 L_2 \sin\theta_2}$，当手臂**非常接近伸直**（如 $\theta_2 = 0.01\text{ rad}$）时，只要控制器命令末端往外移动极小距离，算出来的关节速度 $\dot{q} = J^{-1} v$ 就会**瞬间飙升几十上百倍**，导致电机疯狂甩动甚至触发急停保护！

#### 补充指标：可操作度（Manipulability）

怎么用一个数字衡量机械臂当前“离奇异点有多远、好不好使劲”？Yoshikawa 提出了著名的**可操作度（Manipulability）**指标：

$$
w(q) = \sqrt{\det\big(J(q)J(q)^\top\big)} = \prod_{i=1}^{m} \sigma_i
$$

（对平面 2R 方阵，$w(q) = |\det J| = L_1 L_2 |\sin\theta_2|$，在 $\theta_2 = \pm 90^\circ$ 时最大、最灵活，在 $\theta_2 = 0, \pi$ 时归零！）
从 [Lecture 4 SVD](/posts/air5023/04-matrix-decomposition-svd/) 的视角看，$w(q)$ 恰好等于雅可比矩阵所有**奇异值（Singular Values）**的乘积——**只要有一个奇异值 $\sigma_i \to 0$，机械臂就掉进奇异坑里了！**

---

### 7.3 摩尔-彭罗斯伪逆（Moore–Penrose Pseudoinverse, $A^+$）

> [!info]- 🔧 前置知识速补：回顾 [Lecture 4 SVD](/posts/air5023/04-matrix-decomposition-svd/) 与线性方程组解的直觉
> 面对一般的矩阵方程 $Ax = b$（$A \in \mathbb{R}^{m\times n}$）：
> 1. **方程多、未知数少（$m > n$，欠驱动/超定 Over-determined）**：通常找不到让误差严格为 $0$ 的精确解，最合理的妥协是找让误差平方和 $\|Ax - b\|_2^2$ 最小的**最小二乘解（Least-Squares Solution）**。
> 2. **方程少、未知数多（$m < n$，冗余/欠定 Under-determined）**：有无穷多组精确解都能满足 $Ax = b$，最省力的选择是找关节变动总量 $\|x\|_2^2$ 最小的**最小范数解（Minimum-Norm Solution）**。
> 3. **奇异值分解（SVD）**：任意矩阵 $A \in \mathbb{R}^{m\times n}$ 都能分解为 $A = U D V^\top = \sum_{i=1}^r \sigma_i u_i v_i^\top$，其中 $U, V$ 是正交矩阵，$r = \operatorname{rank}(A)$，$\sigma_1 \ge \dots \ge \sigma_r > 0$ 为非零奇异值。它把矩阵动作拆成“旋转 $\to$ 沿各轴拉伸 $\sigma_i$ 倍 $\to$ 旋转”。

为了把“求逆”优雅地推广到**任意长方形矩阵甚至奇异矩阵**，数学家发明了**摩尔-彭罗斯伪逆（Moore–Penrose Pseudoinverse，Part 2 Slides 33–35）**。

> [!important] 摩尔-彭罗斯伪逆定理（Part 2 Slide 33）
> 设 $A \in \mathbb{R}^{m \times n}$。矩阵 $G = A^+ \in \mathbb{R}^{n \times m}$ 是 $A$ 的伪逆，当且仅当它同时满足以下 **4 条 Moore–Penrose 条件**：
> 1. $AGA = A$（广义逆作用在列空间上还原 $A$）
> 2. $GAG = G$（$G$ 自身是弱逆）
> 3. $(AG)^\top = AG$（$AG$ 对称，几何上是对列空间的正交投影）
> 4. $(GA)^\top = GA$（$GA$ 对称，几何上是对行空间的正交投影）
>
> **核心保证**：对于**任何**实矩阵 $A$（不管是不是方阵、不管满不满秩），伪逆 $A^+$ **永远存在且唯一**！

#### 特例与满秩闭式公式（Part 2 Slides 34–35）

- **标量情形**：对任意实数 $\alpha$，
  $$
  \alpha^+ = \begin{cases} \alpha^{-1}, & \alpha \neq 0 \\ 0, & \alpha = 0 \end{cases}
  $$
  （遇到 $0$ 不除以零爆炸，而是优雅地置零！）
- **列满秩（左可逆，$m \ge n$）**：$A^+ = (A^\top A)^{-1} A^\top$
- **行满秩（右可逆，$m \le n$）**：$A^+ = A^\top (A A^\top)^{-1}$

直接套用到**满秩**的 $m \times n$ 雅可比矩阵 $J$ 上，就得到机器人学最常用的三段公式：

$$
J^+ =
\begin{cases}
J^\top \big(J J^\top\big)^{-1}, & m < n \quad \text{（冗余臂：给出最小关节速度范数解 }\min \|\dot{q}\|_2\text{）} \\[6pt]
J^{-1}, & m = n \quad \text{（非奇异方阵：退化为普通逆矩阵）} \\[6pt]
\big(J^\top J\big)^{-1} J^\top, & m > n \quad \text{（欠驱动：给出最小任务误差二乘解 }\min \|J\dot{q}-v\|_2\text{）}
\end{cases}
$$

**验证左伪逆满足条件 (1)**：令 $G = (A^\top A)^{-1} A^\top$，则 $AGA = A(A^\top A)^{-1}(A^\top A) = A I = A$ ✅；且 $(AG)^\top = (A(A^\top A)^{-1} A^\top)^\top = A(A^\top A)^{-\top}A^\top = AG$（因 $A^\top A$ 对称）✅。

> [!tip] 冗余机械臂的隐藏彩蛋：零空间（Null Space）与自运动（Self-Motion）
> 当 $n > m$（例如 7 轴人臂完成 6 轴抓杯任务）时，完整的逆解不止是 $\dot{q} = J^+ v$，还可以叠加一个**零空间投影项**：
>
> $$
> \dot{q} = J^+ v + (I - J^+ J)\,\dot{q}_0
> $$
>
> 验证一下末端速度：$J\dot{q} = J J^+ v + (J - J J^+ J)\dot{q}_0 = v + \mathbf{0} = v$！
> 这意味着我们可以随意设定辅助目标 $\dot{q}_0$（比如**避开桌沿障碍物、远离关节限位、保持高可操作度**），机械臂会在**末端纹丝不动**的前提下优雅地调整手肘姿势！**冗余不是负担，而是极其宝贵的控制资源**。

---

### 7.4 用 SVD 构造通用伪逆：彻底看透奇异爆炸（Part 2 Slide 36）

注意 Part 2 Slide 35 的红字警告：**上面的 $(JJ^\top)^{-1}$ 和 $(J^\top J)^{-1}$ 公式仅在 $J$ 满秩时可用！**一旦机械臂撞上奇异点，$JJ^\top$ 和 $J^\top J$ 自己也变得不可逆！

这时候，[Lecture 4 的 SVD 奇异值分解](/posts/air5023/04-matrix-decomposition-svd/) 闪亮登场！设雅可比矩阵的秩为 $r = \operatorname{rank}(J)$，其 SVD 分解为：

$$
J = U D V^\top = \sum_{i=1}^{m} \sigma_i u_i v_i^\top = \sum_{i=1}^{r} \sigma_i u_i v_i^\top
$$

（因为 $i > r$ 的奇异值 $\sigma_i = 0$，自动消失。）则**对任意矩阵（含奇异矩阵）永远有效的 SVD 伪逆公式**为：

$$
J^+ = V D^+ U^\top = \sum_{i=1}^{r} \frac{1}{\sigma_i} v_i u_i^\top
$$

其中 $D^+$ 只需把 $D$ 对角线上的**非零奇异值取倒数 $1/\sigma_i$，零奇异值保持为 $0$**，再转置即可！

**一行验证 $J J^+ J = J$**：利用正交基性质 $u_i^\top u_j = \delta_{ij}$ 和 $v_i^\top v_j = \delta_{ij}$：

$$
J J^+ J = \left(\sum_{i=1}^r \sigma_i u_i v_i^\top\right) \left(\sum_{j=1}^r \frac{1}{\sigma_j} v_j u_j^\top\right) \left(\sum_{k=1}^r \sigma_k u_k v_k^\top\right) = \sum_{i=1}^r \sigma_i u_i v_i^\top = J \quad \checkmark
$$

> [!warning] ⚠️ 致命洞见：为什么纯伪逆在“接近奇异点”时依然会炸？
> 盯紧 SVD 公式里的系数 $\dfrac{1}{\sigma_i}$：
> - 当机械臂**精确**落在奇异点上时，$\sigma_i = 0$，SVD 伪逆把它置零，看似安全；
> - **但在真实世界里，关节角几乎不可能精确等于 $0.000000$，而是常常停在极其接近奇异的位置，比如 $\sigma_i = 10^{-5}$！**
> - 此时 $\sigma_i \neq 0$，伪逆不会置零，而是会毫不留情地把它放大 $\dfrac{1}{10^{-5}} = 100{,}000$ 倍！只要目标在该方向上有一丁点噪声，算出的 $\Delta q$ 就会**瞬间突破天际**！

---

### 7.5 阻尼最小二乘法（Damped Least Squares, DLS）：工程界防奇异爆炸终极方案

怎么把接近 $0$ 时的 $\dfrac{1}{\sigma_i} \to \infty$ 驯服住？很简单——在分母里加一个小小的正数阻尼项 $\lambda^2$（**Levenberg–Marquardt / 阻尼最小二乘法（Damped Least Squares, DLS）**）：

优化目标不再只是死磕误差最小，而是**在“减小末端误差”和“限制关节步幅不要太狂野”之间做权衡**：

$$
\min_{\Delta q} \; \| J \Delta q - \Delta x \|_2^2 + \lambda^2 \| \Delta q \|_2^2
$$

对 $\Delta q$ 求导令其为 $0$，解得阻尼伪逆 $J^\star$：

$$
J^\star = J^\top \big( J J^\top + \lambda^2 I \big)^{-1} = \big( J^\top J + \lambda^2 I \big)^{-1} J^\top
$$

**转到 SVD 视角，美妙之处一目了然！**

$$
J^\star = \sum_{i=1}^{r} \frac{\sigma_i}{\sigma_i^2 + \lambda^2}\, v_i u_i^\top
$$

看看这个阻尼放大系数 $g(\sigma_i) = \dfrac{\sigma_i}{\sigma_i^2 + \lambda^2}$ 有多聪明：
- **远离奇异点（$\sigma_i \gg \lambda$）**：$\lambda^2$ 可以忽略，$\dfrac{\sigma_i}{\sigma_i^2 + \lambda^2} \approx \dfrac{1}{\sigma_i}$，几乎退化为**精确伪逆**，收敛飞快！
- **逼近奇异点（$\sigma_i \to 0$）**：分母被 $\lambda^2$ 牢牢托底，系数**平滑地趋向于 $0$**（而不是冲向 $\infty$！），彻底杜绝关节速度爆炸！

**调参权衡（Trade-off）**：$\lambda$ 越大，步子越稳、越安全，但收敛越慢；$\lambda$ 越小，收敛越快、精度越高，但奇异点附近越抖。实际控制器常用**自适应阻尼**：远离奇异时 $\lambda \approx 0$，靠近奇异时自动增大 $\lambda$。

#### 完整工业级数值 IK 闭环架构

```mermaid
flowchart TD
    Start["输入：期望位姿 x_des，初始种子 q ← q0，容差 ε，最大迭代 N"] --> FK["1. 正向运动学计算当前位姿：x_curr = FK(q)"]
    FK --> Err["2. 计算任务空间误差：e = x_des - x_curr"]
    Err --> Check{"3. ‖e‖ < ε 或 迭代数 > N ?"}
    Check -->|"是 (收敛或超时)"| Done["输出最终关节角 q"]
    Check -->|"否 (继续迭代)"| Jac["4. 几何法计算当前雅可比矩阵 J(q)"]
    Jac --> Solve["5. 求解增量：Δq = J^+(q) e 或 DLS: J^T (JJ^T + λ^2 I)^(-1) e"]
    Solve --> Clamp["6. 安全限幅与限位：clamp(Δq, Δq_max)"]
    Clamp --> Update["7. 更新关节位形：q ← q + Δq"]
    Update --> FK
```

```python
# 工业级数值 IK 核心伪代码（基于阻尼最小二乘法 DLS）
q = q0.copy()
for k in range(max_iters):
    e = x_des - FK(q)                         # 6x1 任务空间误差（位置+姿态误差）
    if norm(e) < eps:
        break                                 # 收敛成功！
    J = compute_geometric_jacobian(q)         # 6xn 雅可比矩阵
    # 阻尼最小二乘求解 Δq（避免直接显式求逆，实际用线性方程求解器 solve）
    dq = J.T @ solve(J @ J.T + (lam**2) * I, e)
    dq = clamp(dq, -dq_max, dq_max)           # 单步安全限幅，防止线性近似走太远
    q = clamp(q + dq, q_min, q_max)           # 关节机械限位裁剪
```

---

### 7.6 一步不跳手算例题：数值 IK 单步迭代 & 奇异爆炸 vs DLS 救场！

光看公式不手算，永远不知道数值 IK 是怎么动起来的。下面用两个超清晰的数字实验，让你亲眼见证！

> [!example] 例题 7.1（Part A）：正常位形下的数值 IK 单步迭代手算
> **已知**：平面 2R 机械臂，$L_1 = 1,\; L_2 = 1$。当前种子位形 $q_0 = \begin{bmatrix} 0 \\ \pi/2 \end{bmatrix}$（即 $\theta_1 = 0^\circ,\; \theta_2 = 90^\circ$），期望末端到达新目标 $p_{\text{des}} = \begin{bmatrix} 0.9 \\ 1.1 \end{bmatrix}$。手算第 1 步数值 IK 迭代，并检验误差缩小了多少！
>
> **第 1 步：算当前 FK 位置**
> $$
> x_0 = \cos 0 + \cos\frac{\pi}{2} = 1, \qquad y_0 = \sin 0 + \sin\frac{\pi}{2} = 1 \implies p(q_0) = \begin{bmatrix} 1 \\ 1 \end{bmatrix}
> $$
>
> **第 2 步：算任务空间误差 $\Delta r$**
> $$
> \Delta r = p_{\text{des}} - p(q_0) = \begin{bmatrix} 0.9 - 1 \\ 1.1 - 1 \end{bmatrix} = \begin{bmatrix} -0.1 \\ +0.1 \end{bmatrix}, \qquad \|\Delta r\|_2 = \sqrt{0.01 + 0.01} \approx 0.1414
> $$
>
> **第 3 步：算当前位形的雅可比矩阵 $J(q_0)$**
> 代入 $s_1 = 0,\; c_1 = 1,\; s_{12} = 1,\; c_{12} = 0$：
> $$
> J(q_0) = \begin{bmatrix} -L_1 s_1 - L_2 s_{12} & -L_2 s_{12} \\ L_1 c_1 + L_2 c_{12} & L_2 c_{12} \end{bmatrix} = \begin{bmatrix} -1 & -1 \\ 1 & 0 \end{bmatrix}
> $$
>
> **第 4 步：检查奇异性并求逆**
> $\det J = (-1)(0) - (-1)(1) = +1 \neq 0$（完美满秩，可操作度处于峰值！）。利用二阶逆矩阵公式 $\begin{bmatrix}a&b\\c&d\end{bmatrix}^{-1} = \frac{1}{ad-bc}\begin{bmatrix}d&-b\\-c&a\end{bmatrix}$：
> $$
> J^{-1} = \begin{bmatrix} 0 & 1 \\ -1 & -1 \end{bmatrix}
> $$
>
> **第 5 步：算关节增量 $\Delta q$ 并更新 $q_1$**
> $$
> \Delta q = J^{-1} \Delta r = \begin{bmatrix} 0 & 1 \\ -1 & -1 \end{bmatrix} \begin{bmatrix} -0.1 \\ +0.1 \end{bmatrix} = \begin{bmatrix} +0.1 \\ 0 \end{bmatrix}\text{ rad}
> \implies q_1 = q_0 + \Delta q = \begin{bmatrix} 0.1 \\ \pi/2 \end{bmatrix}
> $$
> *(直观理解：把整个呈 $90^\circ$ 的 L 形手臂当刚体，只让底座逆时针转 $0.1\text{ rad} \approx 5.73^\circ$，$(1,1)$ 恰好沿着 $(-1, +1)$ 切线朝 $(0.9, 1.1)$ 飞奔过去！)*
>
> **第 6 步：检验新误差！**
> 查三角函数值：$\cos(0.1) \approx 0.99500$，$\sin(0.1) \approx 0.09983$，$\cos(\frac{\pi}{2}+0.1) = -\sin(0.1) \approx -0.09983$，$\sin(\frac{\pi}{2}+0.1) = \cos(0.1) \approx 0.99500$。
> $$
> x_1 = 0.99500 - 0.09983 = 0.89517, \qquad y_1 = 0.09983 + 0.99500 = 1.09483
> $$
> $$
> e_1 = p_{\text{des}} - p(q_1) = \begin{bmatrix} +0.00483 \\ +0.00517 \end{bmatrix}, \qquad \|e_1\|_2 \approx 0.00707
> $$
> **震撼结果**：仅仅 **1 次迭代**，误差就从 **$0.1414$ 暴跌到 $0.0071$（缩小了 20 倍！）**。为什么没有直接归零？正是因为雅可比是“切线线性近似”，走直线会比真实圆弧略微偏离 $O(\|\Delta q\|^2)$——再迭代 1–2 次误差就会落到 $10^{-5}$ 以下！

> [!example] 例题 7.2（Part B）：近奇异位形下，$J^{-1}$ 爆炸 vs DLS 阻尼救场！
> **场景**：同一台 2R 机械臂（$L_1=L_2=1$），现在手臂几乎完全拉直：$\theta_1 = 0,\; \theta_2 = 0.01\text{ rad}$（约 $0.57^\circ$）。此时我们命令末端**沿 $+x$ 方向往外只推 $1\text{ cm}$**：$\Delta r = \begin{bmatrix} 0.01 \\ 0 \end{bmatrix}$。
>
> 此时 $s_{12} \approx 0.01,\; c_{12} \approx 1$，雅可比矩阵及其行列式为：
> $$
> J \approx \begin{bmatrix} -0.01 & -0.01 \\ 2 & 1 \end{bmatrix}, \qquad \det J = L_1 L_2 \sin(0.01) \approx 0.01
> $$
>
> **方案 1：直接用精确逆 $J^{-1}$（灾难现场！）**
> $$
> J^{-1} \approx \frac{1}{0.01}\begin{bmatrix} 1 & 0.01 \\ -2 & -0.01 \end{bmatrix} = \begin{bmatrix} 100 & 1 \\ -200 & -1 \end{bmatrix}
> \implies \Delta q = J^{-1} \begin{bmatrix} 0.01 \\ 0 \end{bmatrix} = \begin{bmatrix} +1\text{ rad} \\ -2\text{ rad} \end{bmatrix} \approx \begin{bmatrix} +57.3^\circ \\ -114.6^\circ \end{bmatrix}
> $$
> **为了往前挪区区 $1\text{ cm}$，电机竟下达了瞬间狂甩 $57^\circ$ 和 $-115^\circ$ 的疯癫指令！**（若 $\theta_2 = 0.001$，增量直接飙到 $573^\circ$ 和 $-1146^\circ$！）
>
> **方案 2：改用阻尼最小二乘法 DLS（取 $\lambda = 0.1 \implies \lambda^2 = 0.01$）**
> 1. 先算 $JJ^\top + \lambda^2 I$：
>    $$
>    JJ^\top \approx \begin{bmatrix} 0.0002 & -0.03 \\ -0.03 & 5 \end{bmatrix}
>    \implies
>    M = JJ^\top + 0.01 I = \begin{bmatrix} 0.0102 & -0.03 \\ -0.03 & 5.01 \end{bmatrix}
>    $$
> 2. 算行列式与线性方程解 $z = M^{-1}\Delta r$：
>    $$
>    \det M = 0.0102 \times 5.01 - (-0.03)^2 \approx 0.05020
>    \implies
>    z = \frac{1}{0.05020}\begin{bmatrix} 5.01 & 0.03 \\ 0.03 & 0.0102 \end{bmatrix}\begin{bmatrix} 0.01 \\ 0 \end{bmatrix} \approx \begin{bmatrix} 0.9980 \\ 0.00598 \end{bmatrix}
>    $$
> 3. 左乘 $J^\top$ 得安全增量：
>    $$
>    \Delta q_{\text{DLS}} = J^\top z \approx \begin{bmatrix} -0.01 & 2 \\ -0.01 & 1 \end{bmatrix}\begin{bmatrix} 0.9980 \\ 0.00598 \end{bmatrix} = \begin{bmatrix} +0.00197 \\ -0.00400 \end{bmatrix}\text{ rad} \approx \begin{bmatrix} +0.11^\circ \\ -0.23^\circ \end{bmatrix}
>    $$
> **震撼对比**：从狂甩 **$115^\circ$** 瞬间驯服成平滑安全的 **$0.23^\circ$**！虽然末端因为物理极限确实推不出去（留了一点稳态误差），但机械臂保住了电机和安全——这就是阻尼最小二乘法成为工业界默认标准的全部秘密！

---

## 8. 终极总结：核心公式、对比表、易错点、自测题与术语表

### 8.1 核心公式速查表（Formula Cheat Sheet）

| 序号 | 知识点 | 必背核心公式 |
| --- | --- | --- |
| 1 | IK 形式化定义 | ${}^0T_6(q)\,{}^6x = {}^0d$ 或 ${}^0T_6(q) = {}^0T_6^{\text{des}}$ |
| 2 | 平面 3R 求 $\theta_2$ | $c_2 = \dfrac{x^2+y^2-l_1^2-l_2^2}{2l_1 l_2},\; s_2 = \pm\sqrt{1-c_2^2},\; \theta_2 = \operatorname{Atan2}(s_2, c_2)$ |
| 3 | 平面 3R 代数求 $\theta_1, \theta_3$ | $k_1 = l_1 + l_2 c_2,\; k_2 = l_2 s_2;\; \theta_1 = \operatorname{Atan2}(y,x) - \operatorname{Atan2}(k_2,k_1);\; \theta_3 = \phi - \theta_1 - \theta_2$ |
| 4 | 平面 3R 几何求 $\theta_1$ | $\tan\theta_1 = \dfrac{y(l_2 c_2 + l_1) - x l_2 s_2}{x(l_2 c_2 + l_1) + y l_2 s_2}$ |
| 5 | 万能代换（半角正切） | $u = \tan\frac{\theta}{2},\; \cos\theta = \dfrac{1-u^2}{1+u^2},\; \sin\theta = \dfrac{2u}{1+u^2}$ |
| 6 | 求解 $a\cos\theta + b\sin\theta = c$ | $u = \dfrac{b \pm \sqrt{a^2 + b^2 - c^2}}{a + c}$（注意 $a+c=0$ 时补根 $\theta=\pi$） |
| 7 | 球形腕运动学解耦 | 位置：${}^0P_{4\text{ORG}} = {}^0T_3\,{}^3P_{4\text{ORG}}$；姿态：${}^3R_6 = ({}^0R_3)^\top {}^0R_6^{\text{des}}$ |
| 8 | 雅可比速度映射 | $\delta Y = J(X)\,\delta X \implies v = J(q)\,\dot{q}$ |
| 9 | 几何雅可比列公式 | 旋转关节：$J_i = \begin{bmatrix}\omega_i \times r_i \\ \omega_i\end{bmatrix}$；移动关节：$J_i = \begin{bmatrix}\text{axis}_i \\ \mathbf{0}_{3\times 1}\end{bmatrix}$ |
| 10 | 平面 2R 奇异条件与可操作度 | $\det J = L_1 L_2 \sin\theta_2 = 0 \iff \theta_2 = 0,\pi$；$w(q) = \sqrt{\det(JJ^\top)} = \prod \sigma_i$ |
| 11 | 伪逆（满秩与 SVD 通用式） | $J^+ = J^\top(JJ^\top)^{-1}\,(m<n)$，$(J^\top J)^{-1}J^\top\,(m>n)$；通用：$J^+ = V D^+ U^\top = \sum_{i=1}^r \sigma_i^{-1} v_i u_i^\top$ |
| 12 | 阻尼最小二乘法（DLS） | $J^\star = J^\top(JJ^\top + \lambda^2 I)^{-1} = \sum_{i=1}^r \dfrac{\sigma_i}{\sigma_i^2 + \lambda^2} v_i u_i^\top$ |

---

### 8.2 解析 IK vs 数值 IK 全面对比表

| 对比维度 | 解析 IK（Analytical IK） | 数值 IK（Numerical IK） |
| --- | --- | --- |
| **适用机械臂** | 特定构型（如满足皮珀准则的 6R 工业臂、平面 2R/3R） | **任意构型**（含 7-DOF 冗余臂、仿人机器人、复杂串联链） |
| **解的完整性** | 一次性给出**全部解**（如 8 组），并能严格证明无解 | 每次只给出离初值 $q_0$ 最近的**单个局部解** |
| **计算速度** | 极快（纯三角函数代值，微秒级） | 较慢（需多轮迭代，每步做 FK + 雅可比 + 线性求解） |
| **对初值的依赖** | 无需初值，无需调参 | 强依赖初值种子 $q_0$、步长、阻尼系数 $\lambda$ |
| **奇异点表现** | 在分支判别处直接显式体现 | 普通逆/伪逆会剧烈爆炸，必须配合 **DLS 阻尼**与限幅 |
| **冗余避障扩展性** | 难以融入额外优化目标 | 极易通过**零空间投影**融合避障、限位、力矩优化 |

---

### 8.3 高频易错点与考场排雷清单

> [!warning] 考前必看的 6 大高频丢分坑
> 1. **把 `Atan2(y, x)` 写成 `acos` 或 `atan(y/x)`**：用 `acos` 直接丢掉肘上/肘下一半解；用 `atan(y/x)` 会搞错第三、四象限且在 $x=0$ 时炸掉。另外注意 `Atan2(s, c)` 的参数顺序是**先正弦（$y$），后余弦（$x$）**！
> 2. **把雅可比矩阵的行和列搞反**：牢记**行 = 任务空间维度（如 $x,y,z$），列 = 关节个数 $n$**。平面 3 连杆只控 $(x,y)$ 时，雅可比是 $2 \times 3$，绝不是 $3 \times 2$！
> 3. **忘了检查存在性就直接解 IK**：见到 $\cos\theta_2 = \dfrac{x^2+y^2-l_1^2-l_2^2}{2l_1 l_2}$ 或 $a\cos\theta + b\sin\theta = c$，第一步必须验证 $\lvert c_2 \rvert \le 1$ 或 $a^2+b^2-c^2 \ge 0$。
> 4. **几何雅可比的 $\mathbf{r}_i$ 方向画反**：$\mathbf{r}_i = \mathbf{p}_{\text{end}} - \mathbf{p}_{\text{joint }i}$ 是**从关节指向末端**！画反了整列差一个负号！
> 5. **以为“任何时候都能直接用 $J^\top(JJ^\top)^{-1}$ 算伪逆”**：错！该公式要求 $J$ **行满秩**。在奇异位形下 $JJ^\top$ 不可逆，必须使用 **SVD 伪逆**或 **DLS 阻尼逆**。
> 6. **混淆皮珀准则的充分性与必要性**：皮珀准则（三相邻轴相交于一点）是存在解析解的**充分条件**，而非必要条件。

---

### 8.4 零基础自测思考题（合上笔记检验掌握度！）

**问题 1**：一台平面 2R 机械臂连杆长度为 $L_1 = 3,\; L_2 = 1$（关节可 $360^\circ$ 旋转）。请问：(a) 它的可达工作空间和灵巧工作空间分别是什么？(b) 点 $(1, 1)$ 是否在可达工作空间内？为什么？

> [!faq]- 参考答案（点击展开）
> - **(a)** 可达工作空间是内半径 $|L_1 - L_2| = 2$、外半径 $L_1 + L_2 = 4$ 的**圆环**：$2 \le \sqrt{x^2+y^2} \le 4$。灵巧工作空间为**空集 $\varnothing$**（因为只有 2 个自由度，在平面内固定位置后无法任意改变末端朝向）。
> - **(b)** 点 $(1, 1)$ 到原点距离为 $\sqrt{1^2+1^2} = \sqrt{2} \approx 1.414 < 2$，落在中心盲区空洞内，**不在可达工作空间内**，IK 无解！用代数判别验证：$c_2 = \dfrac{2 - 9 - 1}{2\cdot 3\cdot 1} = -\dfrac{8}{6} < -1$，无实解。

**问题 2**：为什么 6 自由度工业机械臂（如 PUMA 560）通常把最后三个关节设计成转轴交于一点的“球形腕”？这样做是如何把一个 6 维难题拆解的？

> [!faq]- 参考答案（点击展开）
> 依据**皮珀准则（Pieper's Criterion）**，当最后三个关节（4、5、6）转轴交于同一点（**腕心**）时，后三个关节的旋转只改变末端朝向，绝不改变腕心的空间位置 $(x, y, z)$。因此实现了**运动学解耦（Kinematic Decoupling）**：
> 1. 先仅用前 3 个关节解腕心位置子问题 ${}^0P_{4\text{ORG}} = {}^0T_3\,{}^3P_{4\text{ORG}}$，求出 $(\theta_1, \theta_2, \theta_3)$；
> 2. 再算出剩余相对旋转 ${}^3R_6 = ({}^0R_3)^\top {}^0R_6^{\text{des}}$，通过欧拉角反解轻松求出 $(\theta_4, \theta_5, \theta_6)$。

**问题 3**：假设一台 3 连杆平面机械臂（只关心末端位置 $x, y$，不关心朝向）的雅可比矩阵是 $J \in \mathbb{R}^{2\times 3}$。如果当前位形行满秩，应该使用哪一个伪逆公式？这个伪逆给出的关节速度解有什么物理最优性质？

> [!faq]- 参考答案（点击展开）
> 因为任务维度 $m = 2 < n = 3$（冗余机械臂，行满秩），应使用右伪逆公式：
> $$
> J^+ = J^\top (J J^\top)^{-1}
> $$
> 在无穷多组能让末端产生相同速度 $v$ 的关节速度解中，$\dot{q} = J^+ v$ 给出的是**最小范数解（Minimum-Norm Solution）**，即让所有关节速度的平方和 $\|\dot{q}\|_2^2 = \dot{\theta}_1^2 + \dot{\theta}_2^2 + \dot{\theta}_3^2$ 最小（最省力、总变动最小）。

**问题 4**：为什么不能只算一次 $q = q_0 + J(q_0)^{-1}(x_{\text{des}} - \text{FK}(q_0))$ 就直接结束数值 IK，而必须放进循环里反复迭代？

> [!faq]- 参考答案（点击展开）
> 因为正运动学 $\text{FK}(q)$ 是高度**非线性**的（旋转关节扫出的是圆弧），而雅可比矩阵 $J(q_0)$ 只是当前位形处的一阶泰勒展开（**局部切线线性近似**）。只有当步长 $\Delta q \to 0$ 时 $\Delta x \approx J\Delta q$ 才精确；走出一大步后切线会偏离真实圆弧产生误差，必须在新位置重新计算正运动学误差与新雅可比矩阵，循环逼近直到误差小于容差。

**问题 5**：在奇异位形附近，为什么用 SVD 构造的纯伪逆 $J^+ = \sum_{i=1}^r \frac{1}{\sigma_i} v_i u_i^\top$ 依然会导致机器人“抽风”？阻尼最小二乘法（DLS）是如何用一行修改解决这个问题的？

> [!faq]- 参考答案（点击展开）
> 在**接近**奇异位形（但尚未精确到达奇异点）时，某个最小奇异值 $\sigma_r$ 虽然极小（如 $10^{-4}$），但并不严格为 $0$，于是纯伪逆依然会计算它的倒数 $1/\sigma_r = 10^4$，将极小的误差或噪声放大上万倍，导致关节速度爆炸。
> **阻尼最小二乘法（DLS）**把每个放大系数 $\dfrac{1}{\sigma_i}$ 替换为 $\dfrac{\sigma_i}{\sigma_i^2 + \lambda^2}$（对应矩阵公式 $J^\star = J^\top(JJ^\top + \lambda^2 I)^{-1}$）：当 $\sigma_i \gg \lambda$ 时近似原伪逆；当 $\sigma_i \to 0$ 时系数平滑趋近于 $0$ 而非无穷大，从而彻底防止奇异爆炸。

---

### 8.5 中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
| --- | --- | --- |
| Inverse Kinematics (IK) | 逆向运动学 | 已知机械手想去的目标位置和姿态，反推各个关节该转多少度 |
| Joint Variable | 关节变量 | 描述单个关节状态的数值（旋转关节是角度 $\theta_i$，移动关节是位移 $d_i$） |
| End-Effector Pose | 末端执行器位姿 | 机械手最前端工具（如夹爪）在空间中的位置与朝向总称 |
| Workspace | 工作空间 | 机械臂末端能够触及的空间范围 |
| Reachable Workspace | 可达工作空间 | 末端至少能以某一种姿态碰到的所有空间点集合 |
| Dexterous Workspace | 灵巧工作空间 | 末端能以任意朝向轻松到达的空间点集合（必为可达空间的子集） |
| Multiple Solutions | 多解性 | 同一个末端目标位姿可由多种不同关节姿势（如肘上/肘下）实现 |
| Analytical / Closed-Form Solution | 解析解 / 闭式解 | 通过代数或几何推导出的显式数学公式，一步代入即可算出所有解 |
| Numerical Solution | 数值解 | 从初始猜测出发，通过迭代一步步缩小误差逼近目标的通用算法 |
| Transcendental Equation | 超越方程 | 未知数藏在 $\sin$、$\cos$ 等非多项式函数里的非线性方程 |
| Two-Argument Arctangent (`Atan2`) | 双参数反正切 | 同时接收正弦与余弦分量符号、能准确区分全圆周四个象限的反正切函数 |
| Tangent Half-Angle Substitution | 万能代换 / 半角正切代换 | 令 $u = \tan(\theta/2)$ 将三角超越方程转化为多项式方程的代数神技 |
| Pieper's Criterion | 皮珀准则 | 6 轴臂若有三个相邻转轴交于一点，则必存在解析解的充分条件 |
| Kinematic Decoupling | 运动学解耦 | 利用球形腕将 6 自由度 IK 拆成“前 3 轴定位置 + 后 3 轴定姿态” |
| Spherical Wrist / Wrist Center | 球形腕 / 腕心 | 后三轴交于一点的工业腕部结构，旋转时交点位置纹丝不动 |
| Jacobian Matrix | 雅可比矩阵 | 装满末端位姿对各关节偏导数的矩阵，把关节速度线性映射到末端速度 |
| Linear Approximation | 线性近似 | 用局部切线代替弯曲轨迹的一阶近似思想，是雅可比和迭代 IK 的本质 |
| Cross Product | 向量叉积 | 两个三维向量相乘得到垂直于两者的向量，用于几何法求旋转线速度 $\omega \times r$ |
| Skew-Symmetric Matrix | 反对称矩阵 | 满足 $S^\top = -S$ 的矩阵 $[a]_\times$，把向量叉积写成标准矩阵乘法 |
| Singularity | 奇异位形 / 奇异点 | 机械臂失去某些方向瞬时运动能力、雅可比秩亏（$\det J = 0$）的危险姿势 |
| Manipulability | 可操作度 | 衡量机械臂离奇异点远近与各方向灵活程度的标量指标 $w=\sqrt{\det(JJ^\top)}$ |
| Redundant Manipulator | 冗余机械臂 | 关节自由度数大于任务空间维度（$n > m$）、可利用零空间自运动的机械臂 |
| Moore–Penrose Pseudoinverse | 摩尔-彭罗斯伪逆 | 适用于任意非方阵与奇异矩阵的唯一广义逆 $A^+$，兼顾最小范数与最小二乘 |
| Null Space | 零空间 | 不会引起末端移动的关节运动子空间，供冗余臂执行避障等附加任务 |
| Damped Least Squares (DLS) | 阻尼最小二乘法 | 在伪逆分母加入阻尼 $\lambda^2 I$ 以牺牲微小精度换取奇异点绝对稳定的算法 |

---

[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/) | 下一讲：[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)
