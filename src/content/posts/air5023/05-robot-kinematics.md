---
title: "Lecture 5 — 机器人运动学：坐标系、旋转矩阵、齐次变换与 D-H 参数法"
published: 2026-09-06
description: "旋转矩阵 SO(3)、欧拉角与万向锁、齐次变换 SE(3)、固定系左乘与运动系右乘及 D-H 参数建模法。"
tags: ["robotics","kinematics","forward-kinematics","rotation-matrix","homogeneous-transformation","dh-parameters","AIR5023","AIR6023","CUHKSZ"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 5
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 4 矩阵分解、谱分解与 SVD](/posts/air5023/04-matrix-decomposition-svd/) | 下一讲：[Lecture 6 逆向运动学](/posts/air5023/06-inverse-kinematics/)

# Lecture 5 — 机器人运动学：坐标系、旋转矩阵、齐次变换与 D-H 参数法

> [!abstract] 本讲定位与核心目标
> **课程**：CUHK(SZ) AIR5023 / AIR6023《机器人数学基础》（Prof. Xiaoqiang JI）
> **覆盖课件**：Lecture 5 Part 1 *Robot Kinematics*（36 页） + Part 2 *More Forward Kinematics*（43 页）
> **一句话主线**：如果我告诉你机械臂每个电机转了多少度（或伸缩了多少厘米），你怎么用一套统一、优雅的矩阵乘法，精准算出机械手爪尖端在三维空间里的**位置**与**朝向**？
> **符号约定**：${}^{j}p_{i}$ 表示坐标系 $\{i\}$ 原点在坐标系 $\{j\}$ 下的位置；${}^{j}R_{i}$ 表示 $\{i\}$ 相对 $\{j\}$ 的姿态旋转矩阵；${}^{j}T_{i}$ 表示 $\{i\}$ 相对 $\{j\}$ 的 $4\times 4$ 齐次变换矩阵；三角简写 $c_{i}=\cos\theta_{i}$，$s_{i}=\sin\theta_{i}$，$c_{12}=\cos(\theta_{1}+\theta_{2})$，$s_{12}=\sin(\theta_{1}+\theta_{2})$。

```mermaid
flowchart LR
    A["物理问题：机械臂末端在哪？朝哪？"] --> B["位姿 Pose = 位置 p + 姿态 R"]
    B --> C["旋转矩阵 SO(3) 与欧拉角"]
    C --> D["困境：平移用加法，旋转用乘法"]
    D --> E["升维至 4x4 齐次变换矩阵 SE(3)"]
    E --> F["链式连乘：0T_n = 0T_1 · 1T_2 · ... · n-1T_n"]
    F --> G["D-H 两条几何约束：6 参数降至 4 参数"]
    G --> H["6 步建系 + D-H 参数表 = 完整正向运动学"]
```

---

## 目录

1. [机器人运动学基础：运动学 vs 动力学、FK vs IK](#1-机器人运动学基础运动学-vs-动力学fk-vs-ik)
2. [把机械臂看成一条运动链：连杆、关节与四大构型](#2-把机械臂看成一条运动链连杆关节与四大构型)
3. [位姿与位置：上下标读写口诀与平移的三重含义](#3-位姿与位置上下标读写口诀与平移的三重含义)
4. [姿态与旋转矩阵：从点积推导到 $SO(3)$ 群](#4-姿态与旋转矩阵从点积推导到-so3-群)
5. [旋转的三重含义与旋转矩阵复合](#5-旋转的三重含义与旋转矩阵复合)
6. [欧拉角、固定角与万向锁](#6-欧拉角固定角与万向锁)
7. [为什么必须升维到 $4\times 4$ 齐次变换矩阵？](#7-为什么必须升维到-4times-4-齐次变换矩阵)
8. [齐次变换矩阵 $SE(3)$：构造、链式连乘与求逆](#8-齐次变换矩阵-se3构造链式连乘与求逆)
9. [固定坐标系左乘 vs 运动坐标系右乘（全讲最易错！）](#9-固定坐标系左乘-vs-运动坐标系右乘全讲最易错)
10. [D-H 参数法：两条约束如何把 6 参数降成 4 参数](#10-d-h-参数法两条约束如何把-6-参数降成-4-参数)
11. [D-H 建系 6 步实操手册与三大特殊轴线情况](#11-d-h-建系-6-步实操手册与三大特殊轴线情况)
12. [完整机械臂手算例题全解（2R 平面臂、RPP 圆柱臂与 SCARA 巩固）](#12-完整机械臂手算例题全解2r-平面臂rpp-圆柱臂与-scara-巩固)
13. [必背公式速查表与考场避坑指南](#13-必背公式速查表与考场避坑指南)
14. [零基础自测思考题（含折叠详解）](#14-零基础自测思考题含折叠详解)
15. [中英双语核心术语表（Glossary）](#15-中英双语核心术语表glossary)

---

## 1. 机器人运动学基础：运动学 vs 动力学、FK vs IK

### 1.1 物理画面与直觉：伸手去拿桌上的水杯

想象你坐在书桌前，想伸出右手去拿桌角的一个水杯：

- **只看“几何位置和姿势”**：你的肩关节抬起 $30^\circ$、肘关节弯曲 $60^\circ$、手腕旋转 $45^\circ$，此时你的指尖正好停在杯柄旁边，掌心朝左。**我们完全不管你用了多大力气、手臂有多重、重力拉了多少牛顿**——这叫**运动学（Kinematics）**。
- **追问“需要多大肌肉力气”**：如果杯子里装满了 1 公斤水，你的肱二头肌需要输出多少牛·米的力矩（Torque）才能在 0.5 秒内平稳端起水杯而不晃洒？——把“力、质量、惯性、加速度”算进来的学科，叫**动力学（Dynamics）**。

### 1.2 严格定义对比

> [!important] 核心概念：运动学 vs 动力学
> - **运动学（Kinematics）**：力学中研究物体运动的几何规律、**但不考虑产生运动的力与力矩**的分支，也称**运动的几何学（Geometry of Motion）**。在机器人学中，它通过连杆的**刚体变换（Rigid Transformation）**来描述位置、姿态、速度与加速度之间的关系。
> - **动力学（Dynamics）**：研究物体**在力（Forces）和力矩（Torques）作用下**如何运动的分支。动力学方程建立驱动力/接触力与加速度、运动轨迹之间的定量关系。

一句话分清：**运动学问“去哪儿、朝哪儿、多快？”；动力学问“为什么这么动、需要多大劲儿？”**。

### 1.3 正向运动学（FK）vs 逆向运动学（IK）

继续用“拿水杯”作比喻：
- **已知关节角度 $\to$ 求手在哪里**：我规定你“大臂抬 $30^\circ$、小臂弯 $60^\circ$”，问你指尖现在在空间的哪个坐标？——答案**唯一确定**，算起来只是做几次乘法。这就是**正向运动学（Forward Kinematics, FK）**。
- **已知水杯在哪 $\to$ 反推关节怎么弯**：我把水杯放在坐标 $(40, 20, 10)\text{ cm}$ 处，让你把手伸过去握住它，问你的肩、肘、腕分别该转多少度？——你会发现，**把手肘抬高也能拿到，把手肘放低也能拿到**（多个解！）；如果水杯在 5 米外，你怎么伸都够不着（无解！）。这就是**逆向运动学（Inverse Kinematics, IK）**。

| 对比维度 | **正向运动学（Forward Kinematics, FK）** | **逆向运动学（Inverse Kinematics, IK）** |
|---|---|---|
| **已知输入** | 所有关节变量 $q$ + 连杆几何尺寸 | 期望的末端执行器位姿 + 连杆几何尺寸 |
| **求解目标** | 末端执行器相对于基座的位姿 | 满足该位姿所需的各关节变量 $q$ |
| **数学本质** | 矩阵连乘（线性代数运算，极快） | 求解非线性三角方程组（复杂） |
| **解的个数** | **有且仅有唯一解（Always Unique）** | **通常有多个解（Multi-valued）**，甚至可能无解或无穷多解 |
| **课程安排** | **本讲（Lecture 5）彻底解决** | 下一讲（Lecture 6）重点攻克 |

---

## 2. 把机械臂看成一条运动链：连杆、关节与四大构型

### 2.1 运动链、连杆与关节编号铁律

从机械结构上看，一台工业机械臂（Robotic Manipulator）本质上是一条**运动链（Kinematic Chain）**：由若干个**刚体（Rigid Bodies）**两两相连构成，相邻刚体之间通过**机械约束（Mechanical Constraint）**实现相对运动。

- 刚体构件叫做**连杆（Links）**——就像人的上臂骨、前臂骨、手掌，假设它们绝对坚硬、不会弯曲变形。
- 连接相邻连杆的机械约束叫做**关节（Joints）**——就像肩关节、肘关节、腕关节。
- 固定在地面或工作台上的底座叫做**基座（Base）**。
- 安装在机械臂最末端、真正干活的部件叫做**末端执行器（End-Effector）**。课件 Part 1 第 8 页给出了常见末端执行器实例：
  - **夹持类**：机械夹爪（Mechanical Gripper，如 Robotiq 二指/三指夹爪）、真空吸盘（Vacuum Gripper）、电磁/磁力吸盘（Magnetic Gripper）；
  - **加工与医疗类**：钻头（Drilling）、铣刀（Milling）、微创手术器械与激光刀（Surgical Tools & Laser）。

#### 串联机械臂 vs 并联机械臂（Part 1 Slides 5–7）

按运动链的拓扑结构，机械臂分为两大阵营：

| 构型分类 | 结构特征 | 优缺点直觉 | 课件典型实物案例 |
|---|---|---|---|
| **串联机械臂（Serial Manipulator）** | **单条开环运动链（Open Kinematic Chain）**：从基座一根接一根串到末端，像人的单条手臂 | 工作空间大、灵巧性好；但末端误差会逐级累积、刚度相对较低 | **KUKA 工业六轴机械臂**、**达芬奇手术机器人（da Vinci Surgical System）** |
| **并联机械臂（Parallel Manipulator）** | **多条独立支链并行连接（Closed-loop Chains）**：多根“腿”同时托住同一个末端动平台 | 刚度极高、承载能力强、速度极快、精度高；但工作空间小、运动学分析更复杂 | **斯图尔特六自由度平台（Stewart Platform / Hexapod）**、**ABB FlexPicker 德尔塔高速分拣机器人（Delta Robot）** |

> [!important] 串联机械臂编号铁律（Part 2 Slide 15）
> 一条拥有 **$n$ 个关节** 的串联机械臂，必然有 **$n+1$ 根连杆**：
>
> $$\underbrace{\text{Link } 0}_{\text{基座 Base（固定不动）}} \;\text{—}\; \text{Joint } 1 \;\text{—}\; \underbrace{\text{Link } 1}_{\text{由 Joint 1 驱动}} \;\text{—}\; \text{Joint } 2 \;\text{—}\; \cdots \;\text{—}\; \text{Joint } n \;\text{—}\; \underbrace{\text{Link } n}_{\text{末端连杆}}$$
>
> **记住这句话**：**关节 $i$（Joint $i$）连接连杆 $i-1$ 与连杆 $i$**——也就是说，驱动关节 $i$ 时，**连杆 $i$** 相对于连杆 $i-1$ 运动！

### 2.2 关节类型、自由度与关节变量（Part 1 Slides 10–11）

一个关节允许两个连杆之间产生多少种独立的相对运动，就叫它有多少个**自由度（Degree of Freedom, DOF）**。课件第 10 页列出了机械原理中经典的 6 种低副（Lower-Pair）关节：

| 关节名称 | 简称 | 自由度（DOF） | 运动形式（大白话类比） |
|---|---|---|---|
| **旋转关节（Revolute Joint）** | R | **1 DOF** | 门合页 / 手肘：绕一根固定轴旋转 |
| **移动关节（Prismatic Joint）** | P | **1 DOF** | 抽屉滑轨 / 望远镜伸缩杆：沿一根直线滑动 |
| **螺旋关节（Helical Joint）** | H | **1 DOF** | 拧螺丝：旋转和平移被螺纹锁死耦合，转一圈前进一个螺距，故仍只有 1 DOF |
| **圆柱关节（Cylindrical Joint）** | C | **2 DOF** | 既能绕轴转、又能沿轴上下滑，两者互不干扰（等价于 R + P） |
| **万向节（Universal Joint）** | U | **2 DOF** | 汽车传动轴十字头：可绕两条互相垂直的轴转动（等价于两个正交 R） |
| **球铰（Spherical Joint）** | S | **3 DOF** | 人的肩关节 / 汽车球头：绕空间三个方向自由旋转（等价于三个轴线交于一点的 R） |

在绝大多数机器人中，电机只做单轴旋转或单轴直线推进，因此**机械臂几乎全部由 1-DOF 的旋转关节（R）和移动关节（P）组成**（哪怕需要万向节或球铰，也通常用 2 个或 3 个轴线相交的 R 关节来等效替代）。

每个 1-DOF 关节只需 **1 个实数**即可完全描述其状态，称为**关节变量（Joint Variable）** $q_i$：

$$
q_i =
\begin{cases}
\theta_i, & \text{旋转关节（Revolute Joint）：连杆 } i \text{ 相对连杆 } i-1 \text{ 的转角}\\[4pt]
d_i, & \text{移动关节（Prismatic Joint）：连杆 } i \text{ 相对连杆 } i-1 \text{ 的直线位移}
\end{cases}
$$

> [!tip] 提前剧透：D-H 表的黄金自检法
> 因为每个 1-DOF 关节只有 1 个关节变量，所以后面写 D-H 参数表时，**每一行里 $\{\theta_i, d_i\}$ 有且仅有一个是变量（标 `*`），另一个必须是固定常数**！如果你发现某一行同时有两个变量，或者一个变量都没有，立刻停下来查错！

### 2.3 四大经典机械臂构型（Part 1 Slides 12–15）

机械臂前三个关节主要负责把末端送到三维空间的某个目标位置（定位机构）。课件详细展示了 4 种最经典的构型——**请特别注意 Spherical 和 SCARA 都是 R-R-P，但轴线方向完全不同**！

| 构型名称 | 关节序列 | 轴线几何排布 | 工作空间形状与典型代表 |
|---|---|---|---|
| **直角坐标机械臂（Cartesian Manipulator）** | **P-P-P** | 三个移动轴 $z_0, z_1, z_2$ 两两互相垂直（分别沿 $d_1, d_2, d_3$ 滑动） | **长方体（Rectangular Box）**；3D 打印机龙门架、龙门铣床、抓娃娃机 |
| **关节型机械臂（Articulated Manipulator）** | **R-R-R** | $z_0$ 竖直（腰部 Waist）；$z_1 \perp z_0$（肩部 Shoulder）；$z_2 \parallel z_1$（肘部 Elbow） | **近似球体（Sphere-like）**，灵巧度最高；常见工业六轴臂（如 PUMA、KUKA、UR） |
| **球坐标机械臂（Spherical Manipulator）** | **R-R-P** | $z_0$ 竖直旋转（$\theta_1$）；$z_1 \perp z_0$ 俯仰旋转（$\theta_2$）；$z_2 \perp z_1$ 径向伸缩（$d_3$） | **球壳（Spherical Shell）**，形如高射炮塔；经典代表为**斯坦福机械臂（Stanford Arm）** |
| **SCARA 机械臂（Selective Compliant Articulated Robot for Assembly）** | **R-R-P** | 三个轴 $z_0 \parallel z_1 \parallel z_2$ **全部竖直平行**！水平面内两连杆旋转定位（$\theta_1, \theta_2$），末端竖直上下插拔（$d_3$） | **圆柱体/扇形柱体**；水平方向柔顺、竖直方向刚性强，专为电子厂 PCB 贴片与装配设计 |

> [!warning] 易错辨析：为什么球坐标（Spherical）和 SCARA 都是 R-R-P？
> 很多同学容易把球坐标机械臂误记成 R-P-R！对照原课件 Part 1 第 14 页与第 15 页：
> - **球坐标（Stanford Arm）** 是 **R-R-P**：先左右转炮台（$\theta_1$），再上下抬炮管（$\theta_2$），最后炮管伸缩（$d_3$），本质是三维球坐标系 $(\phi, \theta, r)$。
> - **SCARA** 也是 **R-R-P**：但它的三根关节轴**全部互相平行且竖直**（像在桌面上摆动折叠台灯，最后垂直往下按压），本质是平面 2R + 竖直升降。
> - 而后文第 12 节的重头戏 **圆柱坐标机械臂（Cylindrical Manipulator）** 则是 **R-P-P**：先绕竖直轴转（$\theta_1$），再竖直升降（$d_2$），再水平径向伸缩（$d_3$）。

---

## 3. 位姿与位置：上下标读写口诀与平移的三重含义

### 3.1 零基础前置速补：右手定则与三维坐标系

> [!info]- 🔧 前置知识速补：什么是右手坐标系与右手定则？
> 在机器人学中，**所有坐标系默认都是右手坐标系（Right-Handed Coordinate Frame）**。
>
> 1. **坐标轴方向判定（右手三指 / 握拳法则）**：
>    - 伸出右手，四指指向 **$\hat{x}$ 轴**正方向，向掌心弯曲转 $90^\circ$ 指向 **$\hat{y}$ 轴**正方向，此时竖起的大拇指所指方向就是 **$\hat{z}$ 轴**正方向。
>    - 用向量叉积表示：$\hat{x} \times \hat{y} = \hat{z}$，$\hat{y} \times \hat{z} = \hat{x}$，$\hat{z} \times \hat{x} = \hat{y}$（记住循环顺序 $x \to y \to z \to x$，顺着来是正，逆着来是负，如 $\hat{y} \times \hat{x} = -\hat{z}$）。
> 2. **旋转正方向判定（右手螺旋定则）**：
>    - 右手大拇指指向某根旋转轴的**正方向**，其余四指自然弯曲的方向，就是绕该轴的**正角度（$+\theta$）**旋转方向。
>    - 当轴朝向你的眼睛（垂直纸面向外）时，**逆时针为正，顺时针为负**。

### 3.2 什么是位姿（Pose）与坐标系（Coordinate Frame）？

假设桌子上放着一部手机。只告诉我“手机中心在桌面 $(20\text{ cm}, 15\text{ cm}, 0\text{ cm})$ 处”，够不够让机械臂去抓它？不够！因为手机可能是横着放、竖着放，甚至是斜着立起来的。

> [!important] 严格定义（Part 1 Slides 16–18）
> - **位姿（Pose）**：刚体在三维空间中的**位置（Position）**与**姿态/朝向（Orientation）**合称为位姿。
> - **最小自由度**：在三维空间中完整描述一个刚体的位姿，**最少需要 6 个独立参数**——**3 个决定位置** $(x, y, z)$，**3 个决定姿态**（如俯仰、偏航、滚转）。
> - **坐标系（Coordinate Frame）**：为了用数学描述刚体，我们在每个刚体上“焊死”一个随它一起动的参考坐标系 $\{i\}$，由原点 $O_i$ 和三个互相垂直的单位基向量 $(\hat{x}_i, \hat{y}_i, \hat{z}_i)$ 组成。
> - **相对性**：没有“绝对位姿”——说“刚体 $i$ 的位姿”，本质上是说**坐标系 $\{i\}$ 相对于参考坐标系 $\{j\}$ 的位姿**。

### 3.3 位置向量与“上下标读写口诀”

坐标系 $\{i\}$ 的原点相对于坐标系 $\{j\}$ 的**位置向量（Position Vector）**写作一个 $3\times 1$ 列向量：

$$
{}^{j}p_{i} = \begin{bmatrix} {}^{j}p_{i}^{x} \\ {}^{j}p_{i}^{y} \\ {}^{j}p_{i}^{z} \end{bmatrix}
$$

> [!tip] 全课救命口诀：如何一秒读懂 ${}^{j}p_{i}$、${}^{j}R_{i}$、${}^{j}T_{i}$ 的上下标？
> 机器人学的符号看起来满屏上下标，其实只有三条死规矩，记住后永不混淆：
>
> 1. **左上标 $j$ = “站在哪儿看”（观察者 / 参考坐标系 Reference Frame）**；
> 2. **右下标 $i$ = “正在看谁”（被描述的目标坐标系 / 目标点 Target）**；
> 3. **右上标 $x, y, z$ = “坐标分量标签”（不是乘方！）**——千万不要把 $p_i^x$ 读成“$p_i$ 的 $x$ 次方”！
>
> **中文直译模板**：
> - ${}^{j}p_{i}$ $\longrightarrow$ “**站在 $\{j\}$ 里看**，**$\{i\}$ 原点**在哪儿”；
> - ${}^{j}R_{i}$ $\longrightarrow$ “**站在 $\{j\}$ 里看**，**$\{i\}$ 的三根坐标轴**朝哪儿”；
> - ${}^{j}T_{i}$ $\longrightarrow$ “**站在 $\{j\}$ 里看**，**$\{i\}$ 的完整位姿**是啥”（同时也能把 $\{i\}$ 里的坐标翻译成 $\{j\}$ 里的坐标）。

### 3.4 平移向量的“三重含义”（Part 1 Slides 19–21）

同一个二维平移向量 ${}^{0}d_{1} = \begin{bmatrix} 3 \\ 0 \end{bmatrix}$，在机器人学里可以扮演**三种截然不同的角色**。一定要现在吃透，因为后面的旋转矩阵和齐次变换矩阵完全继承了这三重含义！

1. **含义一：作为位置的描述（Description of a Location）**
   - 场景：房间里有两个坐标系 $\{0\}$ 和 $\{1\}$，坐标系 $\{1\}$ 的原点在 $\{0\}$ 的正右方 3 米处。
   - 公式：${}^{0}d_{1} = {}^{0}o_{1} - {}^{0}o_{0} = \begin{bmatrix} 3 \\ 0 \end{bmatrix} - \begin{bmatrix} 0 \\ 0 \end{bmatrix} = \begin{bmatrix} 3 \\ 0 \end{bmatrix}$。
   - 物理直觉：它就像一张**地址标签**，告诉你“$\{1\}$ 的家安在 $\{0\}$ 的 $(3, 0)$ 处”。

2. **含义二：作为坐标映射/翻译官（Coordinate Transformation / Mapping）**
   - 场景：地上有一块**纹丝不动**的石头 $P$。站在 $\{1\}$ 里量，它的坐标是 ${}^{1}p_{1} = \begin{bmatrix} 1 \\ 1 \end{bmatrix}$。现在问：站在 $\{0\}$ 里看，**同一块石头**的坐标是多少？
   - 公式：
     $$
     {}^{0}p_{1} = {}^{0}d_{1} + {}^{1}p_{1} = \begin{bmatrix} 3 \\ 0 \end{bmatrix} + \begin{bmatrix} 1 \\ 1 \end{bmatrix} = \begin{bmatrix} 4 \\ 1 \end{bmatrix}
     $$
   - 物理直觉：**点没动，换了观察者（换了坐标系）**。这叫**被动变换（Passive Transformation）**。

3. **含义三：作为运动算子（Operator / Motion）**
   - 场景：全屋**只有一个坐标系 $\{0\}$**。原本有一个箱子放在 ${}^{0}p = \begin{bmatrix} -1 \\ 1 \end{bmatrix}$，现在我用力把箱子沿着向量 $d = \begin{bmatrix} 3 \\ 0 \end{bmatrix}$ 推到新位置 ${}^{0}q$。
   - 公式：
     $$
     {}^{0}q = d + {}^{0}p = \begin{bmatrix} 3 \\ 0 \end{bmatrix} + \begin{bmatrix} -1 \\ 1 \end{bmatrix} = \begin{bmatrix} 2 \\ 1 \end{bmatrix}
     $$
   - 物理直觉：**观察者没动，物体自己真的搬家了**。这叫**主动变换（Active Transformation）**。

> [!warning] 为什么分清含义二和含义三生死攸关？
> 含义二（换坐标系）和含义三（移动物体）算起来都是做加法，**数字一模一样，物理意义却完全相反**！稍后第 9 节的“左乘 vs 右乘”大坑，根源就在于到底是在用含义二还是含义三！

---

## 4. 姿态与旋转矩阵：从点积推导到 $SO(3)$ 群

描述三维姿态的方法不止一种，课件第 22 页列出了五大常用家族：
1. **旋转矩阵（Rotation Matrices）**：$3\times 3$ 矩阵，无奇异点、易连乘（本讲核心）；
2. **欧拉角（Euler Angles）**：3 个绕运动轴的角（第 6 节详解）；
3. **固定角（Fixed Angles）**：3 个绕固定轴的角（如航空 Roll-Pitch-Yaw）；
4. **轴角表示（Angle-Axis Representation）**：一根旋转轴向量 + 一个转角；
5. **四元数（Quaternions）**：4 个数的超复数，无万向锁、插值丝滑，工程软件（ROS/Unity/飞控）最常用。

它们之间都可以互相转换，而**旋转矩阵是一切线性代数运算的基石**。

### 4.1 零基础前置速补：向量点积就是“投影”

> [!info]- 🔧 前置知识速补：为什么两个单位向量的点积等于坐标分量？
> 设 $\hat{u}$ 和 $\hat{v}$ 是两个长度为 1 的单位向量，夹角为 $\phi$，则它们的**点积（Dot Product）**定义为：
>
> $$
> \hat{u} \cdot \hat{v} = \|\hat{u}\| \|\hat{v}\| \cos\phi = \cos\phi
> $$
>
> 几何意义极其直观：**$\hat{u} \cdot \hat{v}$ 就是单位向量 $\hat{u}$ 在 $\hat{v}$ 方向上的投影长度！**
> 因此，如果我们想知道坐标系 $\{i\}$ 的新 $\hat{x}_i$ 轴在参考坐标系 $\{j\}$ 下的三个坐标分量 $(a, b, c)$，只需要把 $\hat{x}_i$ 分别投影到 $\hat{x}_j, \hat{y}_j, \hat{z}_j$ 上即可：
>
> $$
> {}^{j}\hat{x}_i = \begin{bmatrix} \hat{x}_i \cdot \hat{x}_j \\ \hat{x}_i \cdot \hat{y}_j \\ \hat{x}_i \cdot \hat{z}_j \end{bmatrix}
> $$

### 4.2 旋转矩阵的严格定义与“按列摆放”铁律

> [!important] 定义：旋转矩阵（Rotation Matrix, Part 1 Slide 23）
> 坐标系 $\{i\}$ 相对于坐标系 $\{j\}$ 的姿态，可以通过把 $\{i\}$ 的三个单位基向量 $[\hat{x}_i,\ \hat{y}_i,\ \hat{z}_i]$ 全部用 $\{j\}$ 的基向量 $[\hat{x}_j,\ \hat{y}_j,\ \hat{z}_j]$ 表达出来得到。把这三个列向量并排拼成一个 $3\times 3$ 矩阵，就是**旋转矩阵** ${}^{j}R_{i}$：
>
> $$
> {}^{j}R_{i} = \Big[\; {}^{j}\hat{x}_{i} \;\Big|\; {}^{j}\hat{y}_{i} \;\Big|\; {}^{j}\hat{z}_{i} \;\Big]
> = \begin{bmatrix}
> \hat{x}_{i}\cdot\hat{x}_{j} & \hat{y}_{i}\cdot\hat{x}_{j} & \hat{z}_{i}\cdot\hat{x}_{j}\\[3pt]
> \hat{x}_{i}\cdot\hat{y}_{j} & \hat{y}_{i}\cdot\hat{y}_{j} & \hat{z}_{i}\cdot\hat{y}_{j}\\[3pt]
> \hat{x}_{i}\cdot\hat{z}_{j} & \hat{y}_{i}\cdot\hat{z}_{j} & \hat{z}_{i}\cdot\hat{z}_{j}
> \end{bmatrix}
> $$

**如何一眼不出错地读懂每个元素？**
- 看**列（Column）**：第 1 列是 $\{i\}$ 的 $\hat{x}_i$ 轴在 $\{j\}$ 中的坐标；第 2 列是 $\hat{y}_i$ 在 $\{j\}$ 中的坐标；第 3 列是 $\hat{z}_i$ 在 $\{j\}$ 中的坐标。
- 看**行（Row）**：第 1 行是 $\{j\}$ 的 $\hat{x}_j$ 轴在 $\{i\}$ 中的坐标；第 2 行是 $\hat{y}_j$ 在 $\{i\}$ 中的坐标；第 3 行是 $\hat{z}_j$ 在 $\{i\}$ 中的坐标！

这立刻推出了一个惊人而有用的结论：把 ${}^{j}R_{i}$ **转置（行变列、列变行）**，就正好变成“用 $\{i\}$ 表达 $\{j\}$ 的三根轴”，也就是反过来的旋转矩阵：

$$
{}^{i}R_{j} = \left({}^{j}R_{i}\right)^{\top} = \left({}^{j}R_{i}\right)^{-1}
$$

> [!warning] 考场头号杀手：行列写反！
> 如果你错把 $\{i\}$ 的三根轴按**行**写进矩阵，你写出来的其实是 ${}^{i}R_{j}$，正好是正确答案的**转置（逆旋转）**！记住口诀：**“目标轴，竖着排（列向量）”**。

### 4.3 三大基本旋转矩阵（$R_X, R_Y, R_Z$）手推与负号规律

当坐标系 $\{i\}$ 最初与 $\{j\}$ 重合，然后绕 $\{j\}$ 的某一根坐标轴按右手定则旋转角度 $\theta$ 时，得到三个**基本旋转矩阵（Elementary Rotation Matrices）**：

$$
R_{Z}(\theta) = \begin{bmatrix} c\theta & -s\theta & 0 \\ s\theta & c\theta & 0 \\ 0 & 0 & 1 \end{bmatrix}, \qquad
R_{Y}(\theta) = \begin{bmatrix} c\theta & 0 & s\theta \\ 0 & 1 & 0 \\ -s\theta & 0 & c\theta \end{bmatrix}, \qquad
R_{X}(\theta) = \begin{bmatrix} 1 & 0 & 0 \\ 0 & c\theta & -s\theta \\ 0 & s\theta & c\theta \end{bmatrix}
$$

#### 一步不跳手推 $R_Z(\theta)$（亲手推一次，这辈子不再背混正负号！）

假设 $\hat{z}$ 轴垂直纸面向外（对着你的眼睛），$\hat{x}$ 轴水平向右，$\hat{y}$ 轴竖直向上。把坐标系绕 $\hat{z}$ 逆时针转过 $+\theta$：
1. 新 $\hat{x}'$ 轴从水平向右往右上偏转 $\theta$，所以在旧坐标系里的投影是：$\hat{x}' = \cos\theta\,\hat{x} + \sin\theta\,\hat{y} + 0\,\hat{z}$，写成第 1 列 $\begin{bmatrix} c\theta \\ s\theta \\ 0 \end{bmatrix}$；
2. 新 $\hat{y}'$ 轴从竖直向上往左上偏转 $\theta$，它倒向了 **$\hat{x}$ 的负半轴**！所以在旧坐标系里的投影是：$\hat{y}' = -\sin\theta\,\hat{x} + \cos\theta\,\hat{y} + 0\,\hat{z}$，写成第 2 列 $\begin{bmatrix} -s\theta \\ c\theta \\ 0 \end{bmatrix}$；
3. 新 $\hat{z}'$ 轴就是旋转轴本身，一动不动：$\hat{z}' = 0\,\hat{x} + 0\,\hat{y} + 1\,\hat{z}$，写成第 3 列 $\begin{bmatrix} 0 \\ 0 \\ 1 \end{bmatrix}$。

把三列拼在一起，就是 $R_Z(\theta)$！

#### 为什么 $R_Y(\theta)$ 的负号看起来“反过来了”？

许多初学者的噩梦是：“为什么 $R_Z$ 和 $R_X$ 的 $-\sin\theta$ 都在右上角，唯独 $R_Y$ 的 $-\sin\theta$ 在左下角？”

答案全藏在**右手循环顺序 $x \to y \to z \to x$** 里：
- 绕 $\hat{z}$ 转：按循环顺序是 $\hat{x}$ 转向 $\hat{y}$（第 1 轴 $\to$ 第 2 轴），正方向一致，所以 $-\sin\theta$ 在上三角 $(1,2)$；
- 绕 $\hat{x}$ 转：按循环顺序是 $\hat{y}$ 转向 $\hat{z}$（第 2 轴 $\to$ 第 3 轴），正方向一致，所以 $-\sin\theta$ 在上三角 $(2,3)$；
- 绕 $\hat{y}$ 转：按循环顺序是 **$\hat{z}$ 转向 $\hat{x}$**（第 3 轴 $\to$ 第 1 轴）！矩阵行号是从 1 到 3 排的，所以原本“第 1 轴”和“第 3 轴”在循环里反着排！当你绕 $\hat{y}$ 正转 $\theta$ 时，$\hat{x}$ 往 $-\hat{z}$ 方向倒（第 1 列为 $[c\theta, 0, -s\theta]^\top$），而 $\hat{z}$ 往 $+\hat{x}$ 方向倒（第 3 列为 $[s\theta, 0, c\theta]^\top$）——这就让 $-\sin\theta$ 精准落在了左下角 $(3,1)$！

> [!tip] 三秒检查 $R_Y(\theta)$ 符号的绝招
> 永远记住：**绕哪根轴转，哪一行哪一列就是单位向量（对角线是 1，其余为 0）**；剩下的 $2\times 2$ 子块里，**$R_X, R_Z$ 负号在右上，$R_Y$ 负号在左下**（或者代入 $\theta = 90^\circ$ 用右手比划一下 $\hat{x}'$ 指向哪里，一秒验算！）。

### 4.4 旋转矩阵的四大性质与特殊正交群 $SO(3)$（Part 1 Slide 28）

任何一个合法的 $3\times 3$ 旋转矩阵 $R$ 必然同时满足以下四条性质：

1. **各列互为单位向量**：$\|r_1\| = \|r_2\| = \|r_3\| = 1$（旋转不拉伸、不压缩坐标轴长度）；
2. **各列两两正交**：$r_1 \cdot r_2 = r_2 \cdot r_3 = r_3 \cdot r_1 = 0$（旋转保持三根轴互相垂直）；
3. **转置即逆矩阵**：$R^{\top} R = R R^{\top} = I_3 \iff R^{\top} = R^{-1}$（正交矩阵的性质）；
4. **行列式严格等于 $+1$**：$\det(R) = +1$。

> [!important] 为什么必须要求 $\det(R) = +1$？（特殊正交群 $SO(3)$）
> 只满足 $R^\top R = I$ 的矩阵叫做正交矩阵（$O(3)$），它们的行列式可以是 $+1$ 或 $-1$。
> - 当 $\det(R) = -1$ 时（例如把 $x$ 轴反向 $\mathrm{diag}(-1, 1, 1)$），对应的是**照镜子（镜像反射 Reflection）**，它会把右手坐标系变成左手坐标系——你在现实物理世界里怎么扭转刚体，都不可能把右手掰成左手！
> - 因此，只有同时满足 $R^\top R = I$ 且 $\det(R) = +1$ 的矩阵集合，才代表真实的刚体旋转，数学上称为**三维特殊正交群（Special Orthogonal Group, $SO(3)$）**：
>
> $$
> SO(3) = \left\{ R \in \mathbb{R}^{3\times 3} \;\middle|\; R^{\top} R = I_3,\ \det(R) = +1 \right\}
> $$
>
> **自由度核对**：$3\times 3$ 矩阵表面上有 9 个数字，但 3 条“列长度为 1”的方程 + 3 条“列两两正交”的方程一共施加了 6 个独立约束，所以真正的自由度恰好是 $9 - 6 = \mathbf{3}$！

---

## 5. 旋转的三重含义与旋转矩阵复合

### 5.1 旋转矩阵的三重含义（Part 1 Slides 25–27）

与平移向量完全对应，同一个旋转矩阵 $R = \begin{bmatrix} c\theta & -s\theta \\ s\theta & c\theta \end{bmatrix}$ 也有三种物理含义：

1. **含义一：作为姿态描述（Orientation Description）**
   - ${}^{0}R_{1}$ 直接描述了“坐标系 $\{1\}$ 相对 $\{0\}$ 歪了多少度”。
2. **含义二：作为坐标映射（Coordinate Mapping，换观察者）**
   - 空间里有一个**不动的点**，在 $\{1\}$ 中坐标为 ${}^{1}p_1 = \begin{bmatrix} 1 \\ 1 \end{bmatrix}$。现在想知道站在 $\{0\}$ 里看，这个点的坐标是多少：
     $$
     {}^{0}p_{1} = {}^{0}R_{1}\,{}^{1}p_{1} = \begin{bmatrix} c\theta & -s\theta \\ s\theta & c\theta \end{bmatrix} \begin{bmatrix} 1 \\ 1 \end{bmatrix}
     $$
   - **具体代入 $\theta = 90^\circ$ 验证直觉**：如果 $\{1\}$ 相对 $\{0\}$ 逆时针转了 $90^\circ$（$\hat{x}_1$ 朝上，$\hat{y}_1$ 朝左），那在 $\{1\}$ 里位于 $(1, 1)$（右上 $45^\circ$）的点，站在 $\{0\}$ 里看应该位于**左上 $45^\circ$**，即 $(-1, 1)$！算一下矩阵：
     $$
     \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix} \begin{bmatrix} 1 \\ 1 \end{bmatrix} = \begin{bmatrix} -1 \\ 1 \end{bmatrix} \quad \checkmark
     $$
3. **含义三：作为旋转算子（Rotation Operator，转动物体）**
   - 全场**只有一个坐标系 $\{0\}$**。原本有一个点在 ${}^{0}p = \begin{bmatrix} 1 \\ 1 \end{bmatrix}$，我们用手捏住这个点，绕原点逆时针转 $\theta = 90^\circ$ 到新位置 ${}^{0}q$：
     $$
     {}^{0}q = R\,{}^{0}p = \begin{bmatrix} 0 & -1 \\ 1 & 0 \end{bmatrix} \begin{bmatrix} 1 \\ 1 \end{bmatrix} = \begin{bmatrix} -1 \\ 1 \end{bmatrix} \quad \checkmark
     $$

> [!tip] 超级直觉：扭头看世界 vs 世界在转
> 对比含义二与含义三的奇妙对偶：
> - 把坐标系 $\{1\}$ 逆时针转 $+90^\circ$，等价于原本绑在 $\{1\}$ 上的那个点跟着一起被逆时针转了 $+90^\circ$，所以算出来都在 $(-1, 1)$！
> - 反过来，如果点不动、而是**观察者自己**（坐标系 $\{0\}$）顺着看去转 $+90^\circ$（即问 $\{0\}$ 里的点 $(1,1)$ 在 $\{1\}$ 里是多少），那就要乘以逆矩阵 $R^\top$（相当于物体相对观察者反方向转了 $-90^\circ$）！

### 5.2 旋转矩阵的复合与“相邻下标消去律”（Part 1 Slide 29）

如果有三个坐标系 $\{k\}, \{j\}, \{i\}$，已知 $\{i\}$ 在 $\{j\}$ 中的姿态 ${}^{j}R_{i}$，又已知 $\{j\}$ 在 $\{k\}$ 中的姿态 ${}^{k}R_{j}$，那么 $\{i\}$ 在 $\{k\}$ 中的姿态就是简单的矩阵乘法：

$$
{}^{k}R_{i} = {}^{k}R_{\cancel{j}}\;{}^{\cancel{j}}R_{i}
$$

**一步看懂证明**：对空间任意一个向量 $v$，先把它在 $\{i\}$ 中的坐标 ${}^{i}v$ 翻译到 $\{j\}$ 中：${}^{j}v = {}^{j}R_{i}\,{}^{i}v$；再把 ${}^{j}v$ 翻译到 $\{k\}$ 中：${}^{k}v = {}^{k}R_{j}\,{}^{j}v = ({}^{k}R_{j}\,{}^{j}R_{i})\,{}^{i}v$。对照定义 ${}^{k}v = {}^{k}R_{i}\,{}^{i}v$，立刻得证 ${}^{k}R_{i} = {}^{k}R_{j}\,{}^{j}R_{i}$！

> [!tip] 下标消去自检口诀
> 就像分数连乘 $\frac{k}{j}\cdot\frac{j}{i} = \frac{k}{i}$ 一样，**左边矩阵的右下标必须和右边矩阵的左上标完全相同，才能像多米诺骨牌一样“碰掉消去”**！一旦发现相邻下标对不上（比如写成了 ${}^{j}R_{i}\,{}^{k}R_{j}$），那乘法顺序绝对写反了！

---

## 6. 欧拉角、固定角与万向锁

### 6.1 为什么还要欧拉角？直观场景：开飞机

虽然旋转矩阵算起来很爽，但让你对着一台无人机说“请把姿态调整到 $\begin{bmatrix} 0.43 & -0.75 & 0.50 \\ \dots \end{bmatrix}$”，人类大脑瞬间宕机。我们更习惯用**3 个角度**说话（最小参数表示 Minimal Representation）：先水平偏航（Yaw）多少度、再抬头俯仰（Pitch）多少度、最后侧身滚转（Roll）多少度。

> [!important] 定义：欧拉角（Euler Angles, Part 1 Slide 30）
> 用三个角 $[\alpha, \beta, \gamma]$ 依次绕**当前运动坐标系（Moving Frame）**的坐标轴旋转来描述姿态，称为**欧拉角**。
>
> 以工程中最经典的 **Z-Y-X 欧拉角** $[\alpha, \beta, \gamma]$ 为例（初始时运动系 $\{i\}$ 与固定系 $\{j\}$ 重合）：
> 1. 绕 $\{i\}$ 的 $\hat{z}$ 轴转 $\alpha$（偏航 Yaw）；
> 2. 绕**已经转过一次的新** $\hat{y}'$ 轴转 $\beta$（俯仰 Pitch）；
> 3. 绕**已经转过两次的新** $\hat{x}''$ 轴转 $\gamma$（滚转 Roll）。

> [!warning] 旋转顺序不可交换（Order Matters!）
> 拿起身边的手机亲自做个实验：
> - **方案 A**：先绕竖直轴转 $90^\circ$，再绕屏幕左右轴往前翻 $90^\circ$；
> - **方案 B**：先绕屏幕左右轴往前翻 $90^\circ$，再绕竖直轴转 $90^\circ$。
> 你会发现手机最终朝向完全不同！这对应矩阵乘法**不满足交换律**（$AB \neq BA$）。因此说欧拉角时，**必须明确说出旋转顺序（如 Z-Y-X 还是 X-Y-Z）**！

### 6.2 Z-Y-X 欧拉角矩阵的完整手推（Part 1 Slide 31）

因为每一次旋转都是绕**当前运动坐标系**的轴，根据“绕运动系右乘”原则（第 9 节严格证明），三个旋转矩阵按发生顺序从左到右依次**右乘（Post-multiply）**：

$$
{}^{j}R_{i} = R_{Z}(\alpha)\,R_{Y}(\beta)\,R_{X}(\gamma)
$$

**第一步：先算前两个矩阵相乘 $R_{Z}(\alpha) R_{Y}(\beta)$**

$$
R_{Z}(\alpha)\,R_{Y}(\beta) =
\begin{bmatrix} c_\alpha & -s_\alpha & 0 \\ s_\alpha & c_\alpha & 0 \\ 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} c_\beta & 0 & s_\beta \\ 0 & 1 & 0 \\ -s_\beta & 0 & c_\beta \end{bmatrix}
=
\begin{bmatrix}
c_\alpha c_\beta & -s_\alpha & c_\alpha s_\beta \\
s_\alpha c_\beta & c_\alpha & s_\alpha s_\beta \\
-s_\beta & 0 & c_\beta
\end{bmatrix}
$$

- 核对关键项 $(1,1)$：$c_\alpha c_\beta + (-s_\alpha)\cdot 0 + 0\cdot(-s_\beta) = c_\alpha c_\beta$ $\checkmark$
- 核对关键项 $(3,1)$：$0\cdot c_\beta + 0\cdot 0 + 1\cdot(-s_\beta) = -s_\beta$ $\checkmark$

**第二步：再右乘 $R_{X}(\gamma)$**

$$
{}^{j}R_{i} =
\begin{bmatrix}
c_\alpha c_\beta & -s_\alpha & c_\alpha s_\beta \\
s_\alpha c_\beta & c_\alpha & s_\alpha s_\beta \\
-s_\beta & 0 & c_\beta
\end{bmatrix}
\begin{bmatrix} 1 & 0 & 0 \\ 0 & c_\gamma & -s_\gamma \\ 0 & s_\gamma & c_\gamma \end{bmatrix}
=
\begin{bmatrix}
c_\alpha c_\beta & c_\alpha s_\beta s_\gamma - s_\alpha c_\gamma & c_\alpha s_\beta c_\gamma + s_\alpha s_\gamma \\
s_\alpha c_\beta & s_\alpha s_\beta s_\gamma + c_\alpha c_\gamma & s_\alpha s_\beta c_\gamma - c_\alpha s_\gamma \\
-s_\beta & c_\beta s_\gamma & c_\beta c_\gamma
\end{bmatrix}
$$

- 逐项抽检 $(1,2)$：$c_\alpha c_\beta\cdot 0 + (-s_\alpha)c_\gamma + (c_\alpha s_\beta)s_\gamma = c_\alpha s_\beta s_\gamma - s_\alpha c_\gamma$ $\checkmark$
- 逐项抽检 $(2,3)$：$s_\alpha c_\beta\cdot 0 + c_\alpha(-s_\gamma) + (s_\alpha s_\beta)c_\gamma = s_\alpha s_\beta c_\gamma - c_\alpha s_\gamma$ $\checkmark$
- 逐项抽检 $(3,3)$：$(-s_\beta)\cdot 0 + 0\cdot(-s_\gamma) + c_\beta c_\gamma = c_\beta c_\gamma$ $\checkmark$

### 6.3 从旋转矩阵反解欧拉角 & 为什么必须用 $\operatorname{atan2}(y,x)$？

> [!info]- 🔧 前置知识速补：为什么机器人学一律用 $\operatorname{atan2}(y, x)$ 而不用 $\arctan(y/x)$？
> 普通反正切函数 $\arctan(y/x)$ 有两个致命缺陷：
> 1. **丢失象限信息**：$(1, 1)$ 在第一象限（$+45^\circ$），$(-1, -1)$ 在第三象限（$-135^\circ$），但它们的比值 $y/x$ 都是 $+1$！$\arctan(1)$ 永远只能吐出 $+45^\circ$，把第三、第二象限全弄丢了（值域只有 $(-\frac{\pi}{2}, \frac{\pi}{2})$）。
> 2. **分母为零崩溃**：当角度是 $\pm 90^\circ$ 时 $x = 0$，算 $y/x$ 直接除零报错！
>
> **双参数反正切 $\operatorname{atan2}(y, x)$** 分别接收分子 $y$ 和分母 $x$ 的正负号，精准输出覆盖整个圆周 $(-\pi, \pi]$ 的唯一角度，且当 $x=0, y>0$ 时稳稳返回 $+\frac{\pi}{2}$！

观察上面最终矩阵的**第 1 列**和**第 3 行**（元素记为 $r_{kl}$），只要 $c_\beta \neq 0$（即 $\beta \neq \pm 90^\circ$）：
- 由 $r_{11} = c_\alpha c_\beta$、$r_{21} = s_\alpha c_\beta$ 得 $r_{11}^2 + r_{21}^2 = c_\beta^2$，结合 $r_{31} = -s_\beta$：
  $$
  \beta = \operatorname{atan2}\!\left(-r_{31},\; \pm\sqrt{r_{11}^2 + r_{21}^2}\right)
  $$
- 当取 $c_\beta > 0$（即 $\beta \in (-90^\circ, 90^\circ)$）时，两端同除正数 $c_\beta$ 不改变符号，直接读出：
  $$
  \alpha = \operatorname{atan2}(r_{21},\; r_{11}), \qquad \gamma = \operatorname{atan2}(r_{32},\; r_{33})
  $$
- 当取负根号 $-\sqrt{\cdot}$（即 $c_\beta < 0$）时，得到另一组等价解 $(\alpha + \pi,\; \pi - \beta,\; \gamma + \pi)$。因此欧拉角对同一姿态存在**二对一（2-to-1）的多值性**。

### 6.4 什么是万向锁（Gimbal Lock）？代入公式一看就懂！

想象一架战斗机垂直冲天（抬头俯仰角 $\beta = +90^\circ$），此时机头直指天空——你会惊恐地发现，原本“绕世界竖直轴水平转头（$\alpha$）”和“绕机头中轴线翻滚（$\gamma$）”，**两根旋转轴重合到一起了**！

直接把 $\beta = +90^\circ$（$c_\beta = 0, s_\beta = 1$）代入上面推导的 Z-Y-X 矩阵，利用三角差角公式化简：

$$
{}^{j}R_{i}\Big|_{\beta=90^\circ}
= \begin{bmatrix}
0 & c_\alpha s_\gamma - s_\alpha c_\gamma & c_\alpha c_\gamma + s_\alpha s_\gamma \\
0 & s_\alpha s_\gamma + c_\alpha c_\gamma & s_\alpha c_\gamma - c_\alpha s_\gamma \\
-1 & 0 & 0
\end{bmatrix}
= \begin{bmatrix}
0 & -\sin(\alpha - \gamma) & \cos(\alpha - \gamma) \\
0 & \cos(\alpha - \gamma) & \sin(\alpha - \gamma) \\
-1 & 0 & 0
\end{bmatrix}
$$

**看结果！** 矩阵里所有元素**只依赖于差值 $(\alpha - \gamma)$**！此时：
1. 你无法唯一解出 $\alpha$ 和 $\gamma$（$\alpha = 30^\circ, \gamma = 10^\circ$ 和 $\alpha = 80^\circ, \gamma = 60^\circ$ 给出完全相同的旋转矩阵）；
2. 机械结构或控制算法在这个奇异姿态下**凭空损失了 1 个旋转自由度**，这就是著名的**万向锁（Gimbal Lock）**！

### 6.5 欧拉角 vs 固定角（Fixed Angles）

如果每一步旋转不是绕“运动中的新轴”，而是绕**始终不动的固定参考坐标系**的轴转（称为**固定角 Fixed Angles**，如航空中的 X-Y-Z Roll-Pitch-Yaw），每一步要**左乘**。于是出现一个极其优美的等价关系：

$$
\underbrace{R_{Z}(\alpha)\,R_{Y}(\beta)\,R_{X}(\gamma)}_{\text{绕运动坐标系：先 } Z \text{ 再 } Y \text{ 再 } X \text{（右乘）}}
\;=\;
\underbrace{R_{Z}(\alpha)\,R_{Y}(\beta)\,R_{X}(\gamma)}_{\text{绕固定坐标系：先 } X \text{ 再 } Y \text{ 再 } Z \text{（左乘）}}
$$

**结论**：**按 Z-Y-X 顺序绕运动轴转 $(\alpha, \beta, \gamma)$，与按相反顺序 X-Y-Z 绕固定轴转 $(\gamma, \beta, \alpha)$，得到完全一模一样的最终姿态！**

---

## 7. 为什么必须升维到 $4\times 4$ 齐次变换矩阵？

### 7.1 代数上的“割裂困境”（Part 1 Slide 33 & Part 2 Slide 3）

学到这里，我们已经同时掌握了平移和旋转，但一到实战马上遇到一个极其难受的麻烦：

| 运动类型 | 数学表示 | 运算法则 |
|---|---|---|
| **平移（Translation）** | $3\times 1$ 向量 $d \in \mathbb{R}^3$ | **向量加法**（$p + d$） |
| **旋转（Rotation）** | $3\times 3$ 矩阵 $R \in SO(3)$ | **矩阵乘法**（$R\,p$） |

如果你的机械臂有 6 个关节，每过一个关节都要“先乘一次 $R$，再加一次 $p$”，连写 6 层就会变成灾难性的套娃公式：

$$
{}^{0}r = {}^{0}R_{1}\Big({}^{1}R_{2}\big({}^{2}R_{3}\,{}^{3}r + {}^{2}p_{3}\big) + {}^{1}p_{2}\Big) + {}^{0}p_{1}
$$

算 6 级就已经眼花缭乱了！我们迫切需要**把平移和旋转统一成同一种运算**。
- 向量加法显然不可能表示旋转（加法满足交换律，旋转不满足）。
- 那反过来问：**能不能用矩阵乘法来表示平移？**

在三维空间里，直接找一个 $3\times 3$ 矩阵 $M$ 满足 $M p = p + d$ 是**绝对不可能**的！因为任何线性映射 $M\cdot \mathbf{0} = \mathbf{0}$ 必然把原点锁死在原点，而平移恰恰是要把原点搬走！

### 7.2 绝妙的破局：多加一维“1”（Part 2 Slides 4–6）

数学家和工程师想出了一个天才办法——**升维！**给每个三维点向量 $p \in \mathbb{R}^3$ 屁股后面强行补一个数字 `1`，变成四维的**齐次表示（Homogeneous Representation）**：

$$
p_h = \begin{bmatrix} p_x \\ p_y \\ p_z \\ 1 \end{bmatrix} \in \mathbb{R}^4
$$

奇迹瞬间发生！现在构造一个 $4\times 4$ 矩阵 $D$，把平移向量 $d$ 放进第 4 列，乘上去看看：

$$
D\,p_h =
\begin{bmatrix}
1 & 0 & 0 & d_x \\
0 & 1 & 0 & d_y \\
0 & 0 & 1 & d_z \\
0 & 0 & 0 & 1
\end{bmatrix}
\begin{bmatrix} p_x \\ p_y \\ p_z \\ 1 \end{bmatrix}
=
\begin{bmatrix}
1\cdot p_x + 0 + 0 + d_x\cdot 1 \\
0 + 1\cdot p_y + 0 + d_y\cdot 1 \\
0 + 0 + 1\cdot p_z + d_z\cdot 1 \\
0 + 0 + 0 + 1\cdot 1
\end{bmatrix}
=
\begin{bmatrix} p_x + d_x \\ p_y + d_y \\ p_z + d_z \\ 1 \end{bmatrix}
$$

**平移成功变成了矩阵乘法！**

再把 $3\times 3$ 旋转矩阵也“补边”升维成 $4\times 4$ 矩阵 $\mathcal{R}$：

$$
\mathcal{R}\,p_h =
\begin{bmatrix}
R_{3\times 3} & \mathbf{0}_{3\times 1} \\
\mathbf{0}_{1\times 3} & 1
\end{bmatrix}
\begin{bmatrix} p \\ 1 \end{bmatrix}
=
\begin{bmatrix} R_{3\times 3}\,p \\ 1 \end{bmatrix}
$$

> [!tip] 零基础追问：最后那个 `1` 和底行 `[0, 0, 0, 1]` 到底有什么深意？
> 在射影几何（Projective Geometry）中，第 4 个分量像是一个“身份开关”：
> - 末尾为 **`1`**（$[p_x, p_y, p_z, 1]^\top$）：表示空间中的一个**点（Point）**——既会受旋转影响，也会受平移影响；
> - 末尾为 **`0`**（$[v_x, v_y, v_z, 0]^\top$）：表示一个**纯方向向量/自由向量（Vector，如速度、力、坐标轴方向）**——乘上齐次矩阵后，平移项 $d\cdot 0 = 0$ 自动消失，只旋转不平移，完美符合“方向向量平移不变”的物理事实！
> - 底行永远固定为 $[0, 0, 0, 1]$：保证点变换后还是点（末尾仍是 1），向量变换后还是向量（末尾仍是 0），不会发生透视畸变。

---

## 8. 齐次变换矩阵 $SE(3)$：构造、链式连乘与求逆

### 8.1 零基础前置速补：分块矩阵乘法

> [!info]- 🔧 前置知识速补：把 $4\times 4$ 矩阵当成 $2\times 2$ 来算（分块矩阵乘法）
> 只要维度匹配，大矩阵可以切成几小块，完全像 $2\times 2$ 矩阵一样“行乘列”：
>
> $$
> \begin{bmatrix} A & B \\ C & D \end{bmatrix}
> \begin{bmatrix} E & F \\ G & H \end{bmatrix}
> =
> \begin{bmatrix} AE + BG & AF + BH \\ CE + DG & CF + DH \end{bmatrix}
> $$
>
> 算 $4\times 4$ 齐次变换矩阵时，千万不要傻傻地做 64 次标量乘法！把它们切成左上 $3\times 3$、右上 $3\times 1$、左下 $1\times 3$（全零）、右下 $1\times 1$（数字 1）四块，瞬间降维打击！

### 8.2 齐次变换矩阵的严格定义与 $SE(3)$（Part 1 Slides 34–35 & Part 2 Slide 6）

设坐标系 $\{i\}$ 相对 $\{j\}$ 的原点位置为 ${}^{j}p_{i}$、姿态为 ${}^{j}R_{i}$。对 $\{i\}$ 中任意一点 ${}^{i}r$，先旋转对齐方向、再平移对齐原点，得到基本坐标变换公式：

$$
{}^{j}r = {}^{j}R_{i}\,{}^{i}r + {}^{j}p_{i}
$$

用分块矩阵写成 $4\times 4$ 增广形式：

$$
\begin{bmatrix} {}^{j}r \\ 1 \end{bmatrix}
=
\underbrace{\begin{bmatrix} {}^{j}R_{i} & {}^{j}p_{i} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}}_{{}^{j}T_{i}}
\begin{bmatrix} {}^{i}r \\ 1 \end{bmatrix}
$$

同时，把纯平移矩阵 $D$ 与纯旋转矩阵 $\mathcal{R}$ 相乘（先旋转、后平移）：

$$
T = D\,\mathcal{R} =
\begin{bmatrix} I_3 & d \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
\begin{bmatrix} R & \mathbf{0} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
=
\begin{bmatrix} R & d \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
$$

> [!important] 特殊欧氏群（Special Euclidean Group, $SE(3)$）
> 所有形如 $T = \begin{bmatrix} R & p \\ \mathbf{0}^{\top} & 1 \end{bmatrix}$（其中 $R \in SO(3)$，$p \in \mathbb{R}^3$）的 $4\times 4$ **齐次变换矩阵（Homogeneous Transformation Matrix）**构成的集合，称为三维**特殊欧氏群 $SE(3)$**：
>
> $$
> SE(3) = \left\{ \begin{bmatrix} R & p \\ \mathbf{0}^{\top} & 1 \end{bmatrix} \;\middle|\; R \in SO(3),\ p \in \mathbb{R}^3 \right\}
> $$
>
> **冗余度与自由度**：$4\times 4$ 共 16 个数 $\xrightarrow{\text{底行固定}}$ 12 个可变数 $\xrightarrow{R\text{ 有 }6\text{ 个正交约束}}$ **刚好 6 个自由度**（3 旋转 + 3 平移）。我们用“多写几个数的冗余”，换来了“全宇宙统一的矩阵乘法”！

**常用基本齐次算子简写（Part 2 Slide 7）**：

$$
\mathrm{Rot}(\hat{z}, \theta) = \begin{bmatrix} c\theta & -s\theta & 0 & 0 \\ s\theta & c\theta & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}, \qquad
\mathrm{Trans}(\hat{x}, d) = \begin{bmatrix} 1 & 0 & 0 & d \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

### 8.3 链式复合：正向运动学的终极公式（Part 1 Slide 36 & Part 2 Slide 10）

齐次变换矩阵的复合直接满足**下标消去律**：

$$
{}^{k}T_{i} = {}^{k}T_{j}\,{}^{j}T_{i}
= \begin{bmatrix} {}^{k}R_{j} & {}^{k}p_{j} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
\begin{bmatrix} {}^{j}R_{i} & {}^{j}p_{i} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
= \begin{bmatrix} {}^{k}R_{j}\,{}^{j}R_{i} & {}^{k}R_{j}\,{}^{j}p_{i} + {}^{k}p_{j} \\ \mathbf{0}^{\top} & 1 \end{bmatrix}
$$

因此，对于一条 $n$ 自由度串联机械臂（例如常见的 6 轴机械臂 $n=6$），**整个正向运动学被彻底简化为一条优雅的矩阵连乘链**：

$$
\boxed{\; {}^{0}T_{n} = {}^{0}T_{1}\,{}^{1}T_{2}\,{}^{2}T_{3}\cdots {}^{n-1}T_{n} \;}
$$

### 8.4 齐次变换矩阵求逆：为什么右上角是 $-R^\top p$ 而不是 $-p$？（Part 2 Slides 8–9）

${}^{j}T_{i}$ 把向量从 $\{i\}$ 映射到 $\{j\}$，它的逆矩阵 ${}^{i}T_{j} = \left({}^{j}T_{i}\right)^{-1}$ 则“撤销”该变换，把向量从 $\{j\}$ 映射回 $\{i\}$。

#### 严格推导（上三角分块矩阵求逆法）

对任意可逆的分块上三角矩阵 $U = \begin{bmatrix} A & C \\ 0 & B \end{bmatrix}$，其逆矩阵必有公式：

$$
U^{-1} = \begin{bmatrix} A^{-1} & -A^{-1} C B^{-1} \\ 0 & B^{-1} \end{bmatrix}
$$

*一行验证*：
$$
\begin{bmatrix} A & C \\ 0 & B \end{bmatrix}
\begin{bmatrix} A^{-1} & -A^{-1} C B^{-1} \\ 0 & B^{-1} \end{bmatrix}
= \begin{bmatrix} A A^{-1} & -A A^{-1} C B^{-1} + C B^{-1} \\ 0 & B B^{-1} \end{bmatrix}
= \begin{bmatrix} I & 0 \\ 0 & I \end{bmatrix} \quad \checkmark
$$

现在令 $A = R$、$C = p$、$B = 1$，并利用旋转矩阵正交性质 $R^{-1} = R^{\top}$，立刻得出：

$$
\boxed{\; {}^{i}T_{j} = \left({}^{j}T_{i}\right)^{-1} = \begin{bmatrix} R^{\top} & -R^{\top} p \\ \mathbf{0}^{\top} & 1 \end{bmatrix} \;}
$$

#### 物理直觉：为什么不能只写 $-p$？

想象一个导航场景：
- 站在世界坐标系 $\{0\}$ 里（面向正北），你先走到东边 3 米、北边 2 米的地方（$p = [3, 2, 0]^\top$），然后向左转了 $90^\circ$（$R = R_Z(90^\circ)$，现在你面向正西，建立坐标系 $\{1\}$）。
- 现在问：**站在你现在的视角 $\{1\}$ 里，原来的起点 $\{0\}$ 在你的什么方向？**
- 如果你傻傻地写 $-p = [-3, -2, 0]^\top$，那是以**旧坐标系 $\{0\}$ 的方向**说的“向西 3 米、向南 2 米”。
- 但你自己已经左转 $90^\circ$ 了！在你的新视角 $\{1\}$（前方是西、左方是南、右方是北）里，起点在你**斜后方——前进 $-2$ 米、向左 $+3$ 米**！这个“把位移向量 $-p$ 换算到新朝向里”的操作，正是左乘 $R^\top$！

> [!example] 数值手算验证：一秒体会 $-R^\top p$
> 取上述场景：$R = R_Z(90^\circ) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$，$p = \begin{bmatrix} 3 \\ 2 \\ 0 \end{bmatrix}$。
> 1. 先求转置：$R^\top = \begin{bmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$；
> 2. 再算 $-R^\top p$：
>    $$
>    -R^\top p = -\begin{bmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 3 \\ 2 \\ 0 \end{bmatrix}
>    = -\begin{bmatrix} 2 \\ -3 \\ 0 \end{bmatrix} = \begin{bmatrix} -2 \\ 3 \\ 0 \end{bmatrix}
>    $$
> 3. **考场秒检**：求逆前后平移向量的长度绝对不能变！验证 $\sqrt{3^2 + 2^2} = \sqrt{13}$，$\sqrt{(-2)^2 + 3^2} = \sqrt{13}$ $\checkmark$；再验证 $R(-R^\top p) + p = \begin{bmatrix} -3 \\ -2 \\ 0 \end{bmatrix} + \begin{bmatrix} 3 \\ 2 \\ 0 \end{bmatrix} = \mathbf{0}$ $\checkmark$！

---

## 9. 固定坐标系左乘 vs 运动坐标系右乘（全讲最易错！）

这是整个机器人运动学中**90% 的初学者第一次做题必错**的核心关口，也是课件 Part 2 第 11–13 页专门用三页动画精讲的重难点！

### 9.1 课件原例：同一目标位姿的两种抵达路径（Part 2 Slides 11–13）

假设坐标系 $\{1\}$ 相对 $\{0\}$ 既发生了平移 $d$、又发生了旋转 $R$（图见 Part 2 Slide 11）。我们如何一步步把 $\{0\}$ 变成 $\{1\}$，从而写出 ${}^{0}T_{1}$？

有两种完全合法、但**逻辑方向正好相反**的构建方法：

#### 路径 A：绕固定坐标系 $\longrightarrow$ 左乘（Premultiply, Part 2 Slide 12）
> 对应第 3/5 节的**含义三（运动算子）**：始终站在最初不动的参考系 $\{0\}$ 里发号施令！
1. **Step 1**：在 $\{0\}$ 中原地旋转 $\{0\}$，得到中间坐标系 $\{0'\}$ $\Longrightarrow R$；
2. **Step 2**：沿着**固定坐标系 $\{0\}$** 里的向量 $d$ 平移 $\{0'\}$，到达 $\{1\}$ $\Longrightarrow$ 把平移矩阵 $D$ **乘在左边**，得到：
   $$
   {}^{0}T_{1} = D\,R = \begin{bmatrix} R & d \\ \mathbf{0}^\top & 1 \end{bmatrix}
   $$

#### 路径 B：绕运动坐标系 $\longrightarrow$ 右乘（Postmultiply, Part 2 Slide 13）
> 对应第 3/5 节的**含义二（切换坐标系）**：每走一步就住进新坐标系里，下一步全按新坐标系的朝向来！
1. **Step 1**：在 $\{0\}$ 中沿向量 $d$ 平移 $\{0\}$，建立中间坐标系 $\{0'\}$ $\Longrightarrow {}^{0}D_{0'}$；
2. **Step 2**：站在**刚刚建立的新坐标系 $\{0'\}$** 中，绕 $\{0'\}$ 自己的轴旋转得到 $\{1\}$ $\Longrightarrow$ 把旋转矩阵 ${}^{0'}R_{1}$ **乘在右边**，得到：
   $$
   {}^{0}T_{1} = {}^{0}D_{0'}\,{}^{0'}R_{1} = \begin{bmatrix} R & d \\ \mathbf{0}^\top & 1 \end{bmatrix}
   $$

> [!important] 黄金铁律（一句话印进脑子里！）
> 每新增一步刚体变换 $M$，到底乘在已有总变换 $T$ 的**左边**还是**右边**，只看一句话：
> - **绕/沿 固定参考坐标系（World / Fixed Frame）** $\longrightarrow$ **左乘（Premultiply）**：$T_{\text{new}} = M \cdot T$；
> - **绕/沿 当前运动坐标系（Current / Moving Frame）** $\longrightarrow$ **右乘（Postmultiply）**：$T_{\text{new}} = T \cdot M$。

```mermaid
flowchart TD
    Start["新增一个基本变换 M（旋转或平移）"] --> Q{"这个变换的参考轴是谁？"}
    Q -->|"初始固定坐标系（世界系 / 基座系）"| L["左乘 Premultiply：T_new = M · T"]
    Q -->|"当前正在跟着动的坐标系（自身系 / 局部系）"| R["右乘 Postmultiply：T_new = T · M"]
    L --> L_note["书写顺序与时间顺序【相反】（后发生的写在最左）"]
    R --> R_note["书写顺序与时间顺序【一致】（按发生顺序从左向右排）"]
```

### 9.2 为什么左乘和右乘本质不同？一道手算对比题彻底秒懂！

> [!example] 对比实操：先绕 $z$ 转 $90^\circ$，再沿 $x$ 平移 $2$ 米！
> 初始时刻机器人站在原点 $\{0\}$（$\hat{x}_0$ 朝东，$\hat{y}_0$ 朝北，$\hat{z}_0$ 朝天）。
> - **动作 1**：绕 $\hat{z}_0$ 逆时针旋转 $90^\circ$，$M_1 = \mathrm{Rot}(\hat{z}, 90^\circ)$。此时机器人面朝正北（它的新 $\hat{x}_1$ 指向世界正北 $\hat{y}_0$）。
> - **动作 2**：沿 $x$ 轴前进 $2$ 米，$M_2 = \mathrm{Trans}(\hat{x}, 2)$。
>
> **情况一：动作 2 是沿“机器人自己的当前 $\hat{x}_1$ 轴”（运动坐标系 $\to$ 右乘）**
>
> $$
> T_{\text{moving}} = M_1 M_2
> = \begin{bmatrix} 0 & -1 & 0 & 0 \\ 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
> \begin{bmatrix} 1 & 0 & 0 & 2 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
> = \begin{bmatrix} 0 & -1 & 0 & \mathbf{0} \\ 1 & 0 & 0 & \mathbf{2} \\ 0 & 0 & 1 & \mathbf{0} \\ 0 & 0 & 0 & 1 \end{bmatrix}
> $$
>
> **物理核对**：机器人先向左转 $90^\circ$ 面朝正北，再朝自己正前方走 2 米 $\Longrightarrow$ 终点在正北 $(0, 2, 0)$！第 4 列完美吻合 $\checkmark$！
>
> **情况二：动作 2 是沿“世界固定系 $\hat{x}_0$ 轴”（固定坐标系 $\to$ 左乘）**
>
> $$
> T_{\text{fixed}} = M_2 M_1
> = \begin{bmatrix} 1 & 0 & 0 & 2 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
> \begin{bmatrix} 0 & -1 & 0 & 0 \\ 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
> = \begin{bmatrix} 0 & -1 & 0 & \mathbf{2} \\ 1 & 0 & 0 & \mathbf{0} \\ 0 & 0 & 1 & \mathbf{0} \\ 0 & 0 & 0 & 1 \end{bmatrix}
> $$
>
> **物理核对**：机器人先原地左转 $90^\circ$，然后一阵大风把它沿着世界正东方向（$\hat{x}_0$）吹了 2 米 $\Longrightarrow$ 终点在正东 $(2, 0, 0)$！第 4 列完美吻合 $\checkmark$！

| 维度 | 固定坐标系（Fixed Frame） | 运动坐标系（Moving Frame） |
|---|---|---|
| 新动作的参考基准 | 始终是最初不动的 $\{0\}$ | 刚刚变换完的当前坐标系 |
| 矩阵乘法方向 | **左乘（Premultiply）** | **右乘（Postmultiply）** |
| 书写顺序 vs 时间顺序 | **相反**（最先发生的在最右） | **一致**（最先发生的在最左） |
| 对应前文三重含义 | 含义三（运动算子） | 含义二（坐标映射） |
| 典型应用 | 固定角（Fixed Angles）、世界系平移 | 欧拉角、**D-H 参数连乘** |

---

## 10. D-H 参数法：两条约束如何把 6 参数降成 4 参数

### 10.1 问题背景：为什么要发明 D-H 参数法？（Part 2 Slides 16–20）

前面我们知道，只要在每根连杆上贴一个坐标系，正向运动学就是连乘 ${}^{0}T_{n} = {}^{0}T_{1}\,{}^{1}T_{2}\cdots{}^{n-1}T_{n}$。
但如果你**随心所欲**地乱贴坐标系，会面临两个大麻烦：
1. **参数太多**：任意两个三维坐标系之间的齐次变换矩阵需要 **6 个自由度**（3 个位置 + 3 个旋转），6 轴机械臂要填 $6 \times 6 = 36$ 个参数！
2. **毫无标准**：张三贴的坐标系和李四贴的完全不同，写出来的矩阵没法复用，也极难写进通用工业机器人控制器。

1955 年，**Jacques Denavit** 和 **Richard S. Hartenberg** 发表经典论文 *"A Kinematic Notation for Lower-Pair Mechanisms Based on Matrices"*（Trans. ASME J. Appl. Mech., 1955），提出了一套全球机器人界沿用至今的标准建系规范——**D-H 参数法（Denavit–Hartenberg Convention）**。

### 10.2 两条核心几何约束：6 参数如何精准消掉 2 个？（Part 2 Slides 22–23）

D-H 方法的天才之处在于：**它不让你乱贴坐标系 $\{i\}$，而是强迫相邻坐标系 $\{i-1\}$ 和 $\{i\}$ 必须满足两条铁律**：

> [!important] D-H 两条基本约束（DH Assumptions / Constraints）
> - **（DH1）垂直约束**：$\hat{x}_{i}$ 轴必须**垂直于** $\hat{z}_{i-1}$ 轴（$\hat{x}_i \perp \hat{z}_{i-1}$）；
> - **（DH2）相交约束**：$\hat{x}_{i}$ 轴必须**与 $\hat{z}_{i-1}$ 轴相交**（$\hat{x}_i$ intersects $\hat{z}_{i-1}$）。

**为什么这两条约束刚好把 6 参数降成 4 参数？**
本来把 $\{i-1\}$ 移动到 $\{i\}$ 需要 6 步自由运动（沿 $x, y, z$ 平移 + 绕 $x, y, z$ 旋转）：
1. 因为（DH1）要求 $\hat{x}_i \perp \hat{z}_{i-1}$：消除了 **1 个旋转自由度**（不再需要绕 $y$ 轴转，只需要先绕 $z_{i-1}$ 转、再绕 $x_i$ 转）；
2. 因为（DH2）要求 $\hat{x}_i$ 与 $\hat{z}_{i-1}$ 相交：消除了 **1 个平移自由度**（不需要沿 $y$ 轴平移，只需沿 $z_{i-1}$ 移到交点、再沿 $x_i$ 移到新原点 $O_i$）。

$$
6\text{ 个一般刚体参数} - 1\text{（DH1 垂直）} - 1\text{（DH2 相交）} = \mathbf{4\text{ 个 D-H 参数}} \;(a_i,\ \alpha_i,\ d_i,\ \theta_i)
$$

> [!important] D-H 核心定理（Part 2 Slide 23）
> 只要坐标系满足（DH1）和（DH2），那么必然存在**唯一**的四个实数 $(a_i, \alpha_i, d_i, \theta_i)$，使得相邻连杆的齐次变换矩阵可以分解为以下四步绕**当前运动坐标系**的基本变换（因此依次**右乘**）：
>
> $$
> \boxed{\; {}^{i-1}T_{i} = \mathrm{Rot}(\hat{z}, \theta_i)\;\mathrm{Trans}(\hat{z}, d_i)\;\mathrm{Trans}(\hat{x}, a_i)\;\mathrm{Rot}(\hat{x}, \alpha_i) \;}
> $$

### 10.3 四个 D-H 参数的几何意义与速记口诀（Part 2 Slide 24）

想象空间里有两根相邻关节的轴线 $\hat{z}_{i-1}$ 和 $\hat{z}_{i}$。在三维几何里，连接两根异面直线的最短垂直线段叫做**公垂线（Common Normal）**——在 D-H 建系中，$\hat{x}_i$ 正是沿着这条公垂线！

把 $\{i-1\}$ 搬到 $\{i\}$ 的四步动作（全部沿/绕当前运动轴）：
1. **绕旧轴 $\hat{z}_{i-1}$ 旋转 $\theta_i$**：把旧 $\hat{x}_{i-1}$ 转到与公垂线 $\hat{x}_i$ 平行；
2. **沿旧轴 $\hat{z}_{i-1}$ 平移 $d_i$**：把原点 $O_{i-1}$ 滑到 $\hat{z}_{i-1}$ 与公垂线的交点处；
3. **沿公垂线 $\hat{x}_i$ 平移 $a_i$**：跨过公垂线，把原点精准送到新原点 $O_i$；
4. **绕公垂线 $\hat{x}_i$ 旋转 $\alpha_i$**：把旧 $\hat{z}_{i-1}$ 扭转到与新 $\hat{z}_i$ 重合！

| 参数名称 | 符号 | 几何定义（方向均按右手定则） | 属性归类 | 变化规律 |
|---|---|---|---|---|
| **连杆长度（Link Length）** | $a_i$（亦作 $r_i$） | 沿 $\hat{x}_i$（公垂线）从 $\hat{z}_{i-1}$ 到 $\hat{z}_i$ 的距离 | 连杆自身几何尺寸 | **恒为常数**（出厂机加工定死） |
| **连杆扭角（Link Twist）** | $\alpha_i$ | 绕 $\hat{x}_i$（公垂线）从旧 $\hat{z}_{i-1}$ 转到新 $\hat{z}_i$ 的夹角 | 连杆自身几何扭曲 | **恒为常数**（出厂机加工定死） |
| **连杆偏移（Link Offset）** | $d_i$ | 沿旧 $\hat{z}_{i-1}$ 从 $O_{i-1}$ 到公垂线（$\hat{x}_i$）的距离 | 关节相对位置 | **移动关节（P）时为变量**；旋转关节时为常数 |
| **关节角（Joint Angle）** | $\theta_i$ | 绕旧 $\hat{z}_{i-1}$ 从旧 $\hat{x}_{i-1}$ 转到新 $\hat{x}_i$ 的夹角 | 关节相对转角 | **旋转关节（R）时为变量**；移动关节时为常数 |

> [!tip] 四参数防混口诀
> - **字母长相分家**：拉丁字母 $a, d$ 是**长度（平移）**，希腊字母 $\alpha, \theta$ 是**角度（旋转）**！千万别把 $a$ 和 $\alpha$ 写反！
> - **动静分家**：**$z$ 轴上的两位 $(\theta_i, d_i)$ 管关节运动**（每行必有一位打 `*` 当变量）；**$x$ 轴上的两位 $(a_i, \alpha_i)$ 管连杆加工形状**（永远是死常数）！
> - **四步口诀**：**先 $z$ 后 $x$（转 $z$、移 $z$、移 $x$、转 $x$）**——注意同轴的 $\mathrm{Rot}_z$ 和 $\mathrm{Trans}_z$ 可以交换，同轴的 $\mathrm{Trans}_x$ 和 $\mathrm{Rot}_x$ 也可以交换，但 **$z$ 组必须在左、$x$ 组必须在右**，绝对不能互换！

### 10.4 一步不跳手推标准 D-H 变换矩阵 ${}^{i-1}T_i$（Part 2 Slide 25）

写出四个 $4\times 4$ 基本矩阵（简写 $c_\theta=\cos\theta_i, s_\theta=\sin\theta_i, c_\alpha=\cos\alpha_i, s_\alpha=\sin\alpha_i$）：

$$
R_{z,\theta} = \begin{bmatrix} c_\theta & -s_\theta & 0 & 0 \\ s_\theta & c_\theta & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}, \quad
T_{z,d} = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & d \\ 0 & 0 & 0 & 1 \end{bmatrix}, \quad
T_{x,a} = \begin{bmatrix} 1 & 0 & 0 & a \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}, \quad
R_{x,\alpha} = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & c_\alpha & -s_\alpha & 0 \\ 0 & s_\alpha & c_\alpha & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**Step 1：合并绕/沿 $z$ 轴的两步 $R_{z,\theta}\,T_{z,d}$**

$$
R_{z,\theta}\,T_{z,d} =
\begin{bmatrix} c_\theta & -s_\theta & 0 & 0 \\ s_\theta & c_\theta & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & d \\ 0 & 0 & 0 & 1 \end{bmatrix}
=
\begin{bmatrix} c_\theta & -s_\theta & 0 & 0 \\ s_\theta & c_\theta & 0 & 0 \\ 0 & 0 & 1 & d \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**Step 2：右乘沿新 $x$ 轴的平移 $T_{x,a}$**（因为是沿已经转了 $\theta$ 的新 $x$ 轴走 $a$，平移量自然投影成 $a c_\theta$ 和 $a s_\theta$！）

$$
(R_{z,\theta}\,T_{z,d})\,T_{x,a} =
\begin{bmatrix} c_\theta & -s_\theta & 0 & 0 \\ s_\theta & c_\theta & 0 & 0 \\ 0 & 0 & 1 & d \\ 0 & 0 & 0 & 1 \end{bmatrix}
\begin{bmatrix} 1 & 0 & 0 & a \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
=
\begin{bmatrix} c_\theta & -s_\theta & 0 & a c_\theta \\ s_\theta & c_\theta & 0 & a s_\theta \\ 0 & 0 & 1 & d \\ 0 & 0 & 0 & 1 \end{bmatrix}
$$

**Step 3：右乘绕新 $x$ 轴的旋转 $R_{x,\alpha}$**（原地绕新 $x$ 轴转不动原点，所以第 4 列原封不动，第 1 列也不动，只改第 2、3 列！）

$$
\boxed{\;
{}^{i-1}T_{i} =
\begin{bmatrix}
c_{\theta_i} & -s_{\theta_i} c_{\alpha_i} & s_{\theta_i} s_{\alpha_i} & a_i c_{\theta_i} \\
s_{\theta_i} & c_{\theta_i} c_{\alpha_i} & -c_{\theta_i} s_{\alpha_i} & a_i s_{\theta_i} \\
0 & s_{\alpha_i} & c_{\alpha_i} & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
\;}
$$

> [!tip] 考场 5 秒核对 D-H 矩阵的五大自检点
> 1. **底行必为** $[0, 0, 0, 1]$；
> 2. **第 1 列必为** $[c_\theta, s_\theta, 0, 0]^\top$——第 3 行严格为 `0`！这正对应了约束（DH1）：$\hat{x}_i \perp \hat{z}_{i-1}$（$\hat{x}_i$ 在 $\hat{z}_{i-1}$ 上投影必为 0）；
> 3. **第 4 列必为** $[a c_\theta, a s_\theta, d, 1]^\top$——这就是新原点 $O_i$ 在旧系 $\{i-1\}$ 中的坐标，直接拿去和机械臂图纸比对！
> 4. **令 $\theta=0, \alpha=0$**：退化为纯平移 $\mathrm{Trans}(a, 0, d)$；
> 5. **令 $\alpha=0, d=0$**：退化为平面二维连杆旋转加偏移（马上在 2R 机械臂例题里用到！）。

---

## 11. D-H 建系 6 步实操手册与三大特殊轴线情况

拿到一张陌生的机械臂结构图，怎么从零开始把所有坐标系画出来、填出 D-H 表？严格照抄课件 Part 2 第 29–40 页的 **6 步标准流水线**！

```mermaid
flowchart TD
    S1["Step 1：画全所有 z 轴（z_i 沿关节 i+1 的运动轴）"] --> S2["Step 2：定基坐标系 {0}（O_0 放在 z_0 上，配右手 x_0, y_0）"]
    S2 --> S3{"Step 3：逐个构建 {1} 到 {n-1}，看 z_{i-1} 与 z_i 的关系"}
    S3 -->|"Case 1：异面 Skew"| C1["O_i = 公垂线与 z_i 交点；x_i 沿公垂线由 z_{i-1} 指向 z_i"]
    S3 -->|"Case 2：平行 Parallel"| C2["公垂线不唯一：选过 O_{i-1} 的垂线，令 d_i = 0；α_i = 0"]
    S3 -->|"Case 3：相交 Intersect"| C3["O_i = 两轴交点（a_i = 0）；x_i = ±(z_{i-1} × z_i)"]
    C1 --> Y["y_i = z_i × x_i（右手定则补全）"]
    C2 --> Y
    C3 --> Y
    Y --> S4["Step 4：定末端坐标系 {n}（z_n 沿工具接近方向，x_n 垂直 z_{n-1}）"]
    S4 --> S5["Step 5：逐行填 D-H 参数表（每行仅 1 个变量标 *）"]
    S5 --> S6["Step 6：代入公式写出各 i-1T_i 并连乘得 0T_n"]
```

### 逐步骤细则（重点攻克 Step 3 的三大情况！）

- **Step 1 — 标出所有 $\hat{z}$ 轴（Part 2 Slides 29–30）**
  - **铁律**：$\hat{z}_i$ 指向**关节 $i+1$** 的驱动轴线！（注意编号差 1：$\hat{z}_0$ 是关节 1 的轴，$\hat{z}_1$ 是关节 2 的轴……$\hat{z}_{n-1}$ 是关节 $n$ 的轴。）
  - 旋转关节：$\hat{z}_i$ 沿旋转中心轴；移动关节：$\hat{z}_i$ 沿直线滑动方向。
  - *此时还不需要确定原点在哪儿，只管把每个关节的轴线画出来！*

- **Step 2 — 建立基坐标系 $\{0\}$（Part 2 Slide 31）**
  - 把原点 $O_0$ 放在 $\hat{z}_0$ 轴上的任意方便位置（通常就在底座中心或与后续轴线的交点处，尽量多凑出几个 0）。
  - 选一个顺手的 $\hat{x}_0 \perp \hat{z}_0$，再用右手定则定出 $\hat{y}_0 = \hat{z}_0 \times \hat{x}_0$。

- **Step 3 — 迭代建立中间坐标系 $\{1\}, \{2\}, \dots, \{n-1\}$（Part 2 Slides 32–35）**
  - 根据前一个轴 $\hat{z}_{i-1}$ 和当前轴 $\hat{z}_i$ 在三维空间里的三种几何关系分类处理：
    1. **Case 1：$\hat{z}_{i-1}$ 与 $\hat{z}_i$ 异面（Not Coplanar / Skew）**
       - 异面直线有**唯一**一条最短公垂线，长度即 $a_i$；
       - 原点 $O_i$ 放在公垂线与 $\hat{z}_i$ 的交点；
       - $\hat{x}_i$ 沿公垂线方向，从 $\hat{z}_{i-1}$ 指向 $\hat{z}_i$；
       - $\hat{y}_i = \hat{z}_i \times \hat{x}_i$。
    2. **Case 2：$\hat{z}_{i-1}$ 与 $\hat{z}_i$ 平行（Parallel）**
       - 两条平行线之间有**无数条**公垂线！此时 $\alpha_i = 0^\circ$（若反向平行则 $180^\circ$）；
       - 为了简化计算，通常**特意挑选穿过上一原点 $O_{i-1}$ 的那条公垂线**作为 $\hat{x}_i$，这样直接让 **$d_i = 0$**！原点 $O_i$ 在该垂线与 $\hat{z}_i$ 的交点上。
       - *特例（共线 Coaxial，$\hat{z}_{i-1}$ 与 $\hat{z}_i$ 重合）*：此时 $a_i = 0$ 且 $\alpha_i = 0$，只剩 $d_i$ 和 $\theta_i$。
    3. **Case 3：$\hat{z}_{i-1}$ 与 $\hat{z}_i$ 相交（Intersect）**
       - 两轴距离为 0，故公垂线退化为一个点，**$a_i = 0$**；
       - 原点 $O_i$ 就定在两轴的交点处；
       - $\hat{x}_i$ 垂直于两轴张成的平面，即取 $\hat{x}_i = \pm(\hat{z}_{i-1} \times \hat{z}_i)$（选正负号时尽量让它和 $\hat{x}_{i-1}$ 同向，这样能白嫖一个 $\theta_i = 0$！）。

> [!warning] 课件原片两处印刷小笔误提醒（对照 Part 2 Slides 33–34）
> 复习原版 PDF 时请注意这两处排版笔误，切勿被误导：
> 1. **Part 2 Slide 33（32/42，Case 1）**：底部文字写着 "$a_i$ angle from $z_{i-1}$ to $z_i$ measured about $x_i$" —— 这里应为连杆扭角 **$\alpha_i$**（$a_i$ 是公垂线长度，图中标注正确）。
> 2. **Part 2 Slide 34（33/42，Case 2）**：标题写着 "$z_{i-1}$ and $z_i$ are parallel ($a_i = 0$)" —— 两轴平行时应是扭角 **$\alpha_i = 0$**，而两轴间距 $a_i$ 通常不为 0（图中红色虚线清清楚楚标了非零的 $a_i$，底部也正确指出选过 $O_{i-1}$ 的公垂线可得 $d_i = 0$）。

- **Step 4 — 建立末端执行器坐标系 $\{n\}$（Part 2 Slide 38）**
  - 通常让 $\hat{z}_n$ 沿工具的接近方向（Approach Vector，常与 $\hat{z}_{n-1}$ 同向），$\hat{x}_n$ 满足垂直并相交于 $\hat{z}_{n-1}$（DH1 & DH2），再由右手定则补全 $\hat{y}_n$。

- **Step 5 — 填写 D-H 参数表**
  - 按 Link $i = 1, 2, \dots, n$ 逐行读出 $a_i, \alpha_i, d_i, \theta_i$，并用 `*` 标出每行唯一的关节变量。

- **Step 6 — 写出各相邻变换矩阵并连乘**
  - 代入标准 D-H 公式得 ${}^{0}T_{1}, {}^{1}T_{2}, \dots, {}^{n-1}T_{n}$，依次连乘得到 ${}^{0}T_{n}$，并用图纸做物理直觉检验！

---

## 12. 完整机械臂手算例题全解（2R 平面臂、RPP 圆柱臂与 SCARA 巩固）

> [!info]- 🔧 前置知识速补：本节必用的三角和角公式
> 手算机械臂矩阵连乘时，下面两个高中三角公式会出现一万次，务必滚瓜烂熟：
>
> $$
> \cos(\theta_1 + \theta_2) = \cos\theta_1\cos\theta_2 - \sin\theta_1\sin\theta_2 = c_1 c_2 - s_1 s_2 \equiv c_{12}
> $$
>
> $$
> \sin(\theta_1 + \theta_2) = \sin\theta_1\cos\theta_2 + \cos\theta_1\sin\theta_2 = s_1 c_2 + c_1 s_2 \equiv s_{12}
> $$

---

### 例题 1（热身）：平面二连杆肘部机械臂（Planar 2R Elbow Manipulator, Part 2 Slides 26–27）

**几何描述**：两根长度分别为 $a_1, a_2$ 的连杆在桌面（$xy$ 平面）内运动，两个旋转关节的轴线 $\hat{z}_0, \hat{z}_1, \hat{z}_2$ **全部垂直纸面向外**且互相平行。

#### 建系分析
- $\hat{z}_0, \hat{z}_1, \hat{z}_2$ 互相平行（Case 2），所以所有扭角 $\alpha_1 = \alpha_2 = 0$；
- 所有原点 $O_0, O_1, O_2$ 都在同一平面内，所以所有偏移 $d_1 = d_2 = 0$；
- $\hat{x}_1$ 沿连杆 1 从 $O_0$ 指向 $O_1$（公垂线长度 $a_1$），$\hat{x}_2$ 沿连杆 2 从 $O_1$ 指向末端 $O_2$（公垂线长度 $a_2$）；
- 关节 1 和 2 都是旋转关节，变量分别为 $\theta_1^*$ 和 $\theta_2^*$。

#### D-H 参数表

| Link $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | $a_1$ | $0$ | $0$ | $\theta_1^*$ |
| 2 | $a_2$ | $0$ | $0$ | $\theta_2^*$ |

#### 逐步矩阵计算

将 $\alpha_i = 0$（$c_\alpha = 1, s_\alpha = 0$）与 $d_i = 0$ 代入标准 D-H 矩阵，得到：

$$
{}^{0}T_{1} = A_1 =
\begin{bmatrix}
c_1 & -s_1 & 0 & a_1 c_1 \\
s_1 & c_1 & 0 & a_1 s_1 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}, \qquad
{}^{1}T_{2} = A_2 =
\begin{bmatrix}
c_2 & -s_2 & 0 & a_2 c_2 \\
s_2 & c_2 & 0 & a_2 s_2 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

现在计算连乘 ${}^{0}T_{2} = {}^{0}T_{1}\,{}^{1}T_{2}$（用分块乘法，快且零出错！）：
- **左上 $3\times 3$ 旋转块** ${}^{0}R_{2} = {}^{0}R_{1}\,{}^{1}R_{2}$：
  $$
  \begin{bmatrix} c_1 & -s_1 & 0 \\ s_1 & c_1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
  \begin{bmatrix} c_2 & -s_2 & 0 \\ s_2 & c_2 & 0 \\ 0 & 0 & 1 \end{bmatrix}
  = \begin{bmatrix} c_1 c_2 - s_1 s_2 & -(c_1 s_2 + s_1 c_2) & 0 \\ s_1 c_2 + c_1 s_2 & c_1 c_2 - s_1 s_2 & 0 \\ 0 & 0 & 1 \end{bmatrix}
  = \begin{bmatrix} c_{12} & -s_{12} & 0 \\ s_{12} & c_{12} & 0 \\ 0 & 0 & 1 \end{bmatrix}
  $$
- **右上 $3\times 1$ 位置块** ${}^{0}p_{2} = {}^{0}R_{1}\,{}^{1}p_{2} + {}^{0}p_{1}$：
  $$
  {}^{0}p_{2}
  = \begin{bmatrix} c_1 & -s_1 & 0 \\ s_1 & c_1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
  \begin{bmatrix} a_2 c_2 \\ a_2 s_2 \\ 0 \end{bmatrix}
  + \begin{bmatrix} a_1 c_1 \\ a_1 s_1 \\ 0 \end{bmatrix}
  = \begin{bmatrix} a_2 (c_1 c_2 - s_1 s_2) + a_1 c_1 \\ a_2 (s_1 c_2 + c_1 s_2) + a_1 s_1 \\ 0 \end{bmatrix}
  = \begin{bmatrix} a_1 c_1 + a_2 c_{12} \\ a_1 s_1 + a_2 s_{12} \\ 0 \end{bmatrix}
  $$

汇总得到最终正向运动学矩阵：

$$
\boxed{\;
{}^{0}T_{2} =
\begin{bmatrix}
c_{12} & -s_{12} & 0 & a_1 c_1 + a_2 c_{12} \\
s_{12} & c_{12} & 0 & a_1 s_1 + a_2 s_{12} \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
\;}
$$

**物理直觉核对**：
- 末端位置 $(x, y) = (a_1 \cos\theta_1 + a_2 \cos(\theta_1+\theta_2),\; a_1 \sin\theta_1 + a_2 \sin(\theta_1+\theta_2))$——与高中平面几何直接投影完全一致 $\checkmark$！
- 末端姿态角恰好是 $\theta_1 + \theta_2$ $\checkmark$！

---

### 例题 2（核心重头戏）：三连杆圆柱坐标机械臂（Three-link Cylindrical Manipulator, RPP, Part 2 Slides 28–43）

这是课件足足花了 **16 页篇幅**手把手演练的完整 3D 建系例题！构型为 **R-P-P**：
- **Joint 1（R）**：底座绕竖直立柱旋转（$\theta_1^*$）；
- **Joint 2（P）**：滑块沿竖直立柱上下升降（$d_2^*$）；
- **Joint 3（P）**：水平臂沿径向伸出/缩回（$d_3^*$）。

#### 手把手复现课件 6 步建系全过程

1. **Step 1（定全部 $\hat{z}$ 轴，Slide 30）**：
   - $\hat{z}_0$：沿 Joint 1 旋转轴，**竖直向上**；
   - $\hat{z}_1$：沿 Joint 2 升降轴，**竖直向上**（与 $\hat{z}_0$ **共线**！）；
   - $\hat{z}_2$：沿 Joint 3 水平伸缩轴，**水平向右**（与 $\hat{z}_1$ **垂直相交**！）。

2. **Step 2（定基坐标系 $\{0\}$，Slide 31）**：
   - 原点 $O_0$ 放在底座底面的 $\hat{z}_0$ 轴上；
   - 按右手定则：$\hat{x}_0$ 指向**纸面前下方（朝向读者）**，$\hat{y}_0$ 指向**右方**，$\hat{z}_0$ **竖直向上**（检查：$\hat{x}_0 \times \hat{y}_0 = \hat{z}_0$ $\checkmark$）。

3. **Step 3a（构建坐标系 $\{1\}$，Slide 36）**：
   - 考察 $\hat{z}_0$ 与 $\hat{z}_1$：两者**共线**（属于 Case 2 平行特例），故 $a_1 = 0$、$\alpha_1 = 0^\circ$；
   - 原点 $O_1$ 放在 Joint 2 滑块基准中心处，位于 $O_0$ 正上方固定高度 $d_1$ 处；
   - 令零位时 $\hat{x}_1 \parallel \hat{x}_0$（朝向读者），$\hat{y}_1 \parallel \hat{y}_0$（向右）。转动 Joint 1 时，绕 $\hat{z}_0$ 转过变量 $\theta_1^*$。

4. **Step 3b（构建坐标系 $\{2\}$，Slide 37——全题最关键一步！）**：
   - 考察 $\hat{z}_1$（竖直向上）与 $\hat{z}_2$（水平向右）：两者**垂直相交**（**Case 3**）！
   - 因此公垂线长度为 0 $\Longrightarrow$ **$a_2 = 0$**，原点 $O_2$ 就放在 $\hat{z}_1$ 与 $\hat{z}_2$ 的交点处（高度在 $O_1$ 正上方，距离为变量 $d_2^*$）；
   - 定 $\hat{x}_2$：必须同时垂直于 $\hat{z}_1$（向上）和 $\hat{z}_2$（向右），只有“朝向读者”或“背向读者”两个选择。为了白嫖 $\theta_2 = 0$，果断选 **$\hat{x}_2$ 朝向读者（与 $\hat{x}_1$ 同向）**！
   - 定 $\hat{y}_2$：用右手定则 $\hat{y}_2 = \hat{z}_2 \times \hat{x}_2$——四指先指向右（$\hat{z}_2$），再弯向读者（$\hat{x}_2$），此时大拇指**竖直向下**！所以 $\hat{y}_2$ 朝下！
   - **重中之重：为什么 $\alpha_2 = -90^\circ$ 而不是 $+90^\circ$？**
     - 严格按定义：$\alpha_2$ 是**绕 $\hat{x}_2$ 轴**，从**旧 $\hat{z}_1$（向上）**转到**新 $\hat{z}_2$（向右）**的角度！
     - 拿出右手，把**大拇指对准 $\hat{x}_2$（直指你的眼睛）**：此时四指弯曲的正方向是**逆时针**（从右指向向上）；
     - 而从 $\hat{z}_1$（向上）转到 $\hat{z}_2$（向右）是**顺时针**转 $90^\circ$！
     - 顺时针与右手正方向相反 $\Longrightarrow$ **$\alpha_2 = -90^\circ$**！

5. **Step 4（定末端坐标系 $\{3\}$，Slide 38）**：
   - 末端原点 $O_3$ 位于 $O_2$ 正右方距离 $d_3^*$ 处（沿 $\hat{z}_2$ 滑动）；
   - 保持各轴与 $\{2\}$ 完全平行：$\hat{z}_3$ 水平向右，$\hat{x}_3$ 朝向读者，$\hat{y}_3$ 竖直向下。
   - 故 $a_3 = 0$、$\alpha_3 = 0^\circ$、$d_3 = d_3^*$、$\theta_3 = 0^\circ$。

#### Step 5：D-H 参数表（Part 2 Slide 39）

| Link $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | $0$ | $0^\circ$ | $d_1$ | $\theta_1^*$ |
| 2 | $0$ | $-90^\circ$ | $d_2^*$ | $0^\circ$ |
| 3 | $0$ | $0^\circ$ | $d_3^*$ | $0^\circ$ |

> 核对：Link 1 为旋转关节（$\theta_1^*$），Link 2、3 为移动关节（$d_2^*, d_3^*$），每行恰好 1 个变量 $\checkmark$！

#### Step 6：逐项写出矩阵并连乘（Part 2 Slides 40–43）

1. **Link 1**（$a_1=0, \alpha_1=0^\circ, d_1, \theta_1^*$）：
   $$
   {}^{0}T_{1} =
   \begin{bmatrix}
   c_1 & -s_1 & 0 & 0 \\
   s_1 & c_1 & 0 & 0 \\
   0 & 0 & 1 & d_1 \\
   0 & 0 & 0 & 1
   \end{bmatrix}
   $$
2. **Link 2**（$a_2=0, \alpha_2=-90^\circ \Rightarrow c_{\alpha_2}=0, s_{\alpha_2}=-1,\ d_2^*, \theta_2=0^\circ \Rightarrow c_{\theta_2}=1, s_{\theta_2}=0$）：
   代入标准 D-H 矩阵逐项验算：
   - $(2,3)$ 项 $= -c_{\theta_2} s_{\alpha_2} = -(1)(-1) = +1$；
   - $(3,2)$ 项 $= s_{\alpha_2} = -1$。
   $$
   {}^{1}T_{2} =
   \begin{bmatrix}
   1 & 0 & 0 & 0 \\
   0 & 0 & 1 & 0 \\
   0 & -1 & 0 & d_2 \\
   0 & 0 & 0 & 1
   \end{bmatrix}
   $$
   *快速核对 $\{2\}$ 的轴在 $\{1\}$ 里的方向*：第 1 列 $[1,0,0]^\top$（$\hat{x}_2=\hat{x}_1$），第 2 列 $[0,0,-1]^\top$（$\hat{y}_2=-\hat{z}_1$ 向下），第 3 列 $[0,1,0]^\top$（$\hat{z}_2=+\hat{y}_1$ 向右），完美符合画图结果 $\checkmark$！
3. **Link 3**（$a_3=0, \alpha_3=0^\circ, d_3^*, \theta_3=0^\circ$）：纯平移！
   $$
   {}^{2}T_{3} =
   \begin{bmatrix}
   1 & 0 & 0 & 0 \\
   0 & 1 & 0 & 0 \\
   0 & 0 & 1 & d_3 \\
   0 & 0 & 0 & 1
   \end{bmatrix}
   $$

4. **连乘第一步：计算 ${}^{0}T_{2} = {}^{0}T_{1}\,{}^{1}T_{2}$**
   - 旋转块：
     $$
     {}^{0}R_{2} =
     \begin{bmatrix} c_1 & -s_1 & 0 \\ s_1 & c_1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
     \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & 1 \\ 0 & -1 & 0 \end{bmatrix}
     = \begin{bmatrix} c_1 & 0 & -s_1 \\ s_1 & 0 & c_1 \\ 0 & -1 & 0 \end{bmatrix}
     $$
   - 位置块：
     $$
     {}^{0}p_{2} =
     \begin{bmatrix} c_1 & -s_1 & 0 \\ s_1 & c_1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
     \begin{bmatrix} 0 \\ 0 \\ d_2 \end{bmatrix}
     + \begin{bmatrix} 0 \\ 0 \\ d_1 \end{bmatrix}
     = \begin{bmatrix} 0 \\ 0 \\ d_1 + d_2 \end{bmatrix}
     $$

5. **连乘第二步：计算 ${}^{0}T_{3} = {}^{0}T_{2}\,{}^{2}T_{3}$**
   因为 ${}^{2}R_{3} = I_3$，旋转块不变，只需算位置块：
   $$
   {}^{0}p_{3} = {}^{0}R_{2}\,{}^{2}p_{3} + {}^{0}p_{2}
   = \begin{bmatrix} c_1 & 0 & -s_1 \\ s_1 & 0 & c_1 \\ 0 & -1 & 0 \end{bmatrix}
   \begin{bmatrix} 0 \\ 0 \\ d_3 \end{bmatrix}
   + \begin{bmatrix} 0 \\ 0 \\ d_1 + d_2 \end{bmatrix}
   = \begin{bmatrix} -s_1 d_3 \\ c_1 d_3 \\ d_1 + d_2 \end{bmatrix}
   $$

   得到最终结果：

   $$
   \boxed{\;
   {}^{0}T_{3} =
   \begin{bmatrix}
   c_1 & 0 & -s_1 & -s_1 d_3 \\
   s_1 & 0 & c_1 & c_1 d_3 \\
   0 & -1 & 0 & d_1 + d_2 \\
   0 & 0 & 0 & 1
   \end{bmatrix}
   \;}
   $$

#### 物理直觉验算（“算出来的矩阵像不像这台机器人？”）
- 令 $\theta_1 = 0^\circ$：此时 $c_1 = 1, s_1 = 0$，第 4 列位置为 $(0,\; d_3,\; d_1 + d_2)$——水平臂正好沿着初始 $+\hat{y}_0$（正右方）伸出 $d_3$，高度是 $d_1 + d_2$！
- 令 $\theta_1 = 90^\circ$：底座逆时针转 $90^\circ$，原本朝右（$+\hat{y}_0$）的手臂应该转到 $-\hat{x}_0$（背向读者）方向！代入 $c_1 = 0, s_1 = 1$，第 4 列变成 $(-d_3,\; 0,\; d_1 + d_2)$，与真实物理世界分毫不差 $\checkmark$！

---

### 例题 3（进阶巩固）：SCARA 机械臂（RRP，三轴竖直平行，呼应 Part 1 Slide 15）

对照 Part 1 Slide 15 的 SCARA 构型（两段水平连杆长度 $a_1, a_2$，三个关节轴 $\hat{z}_0, \hat{z}_1, \hat{z}_2$ 全部竖直平行：若取 $\hat{z}_0, \hat{z}_1$ 竖直向上、末端升降轴 $\hat{z}_2$ 竖直向下，以便 $+d_3$ 表示向下压装零件）：

| Link $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | $a_1$ | $0^\circ$ | $d_1$ | $\theta_1^*$ |
| 2 | $a_2$ | $180^\circ$ | $0$ | $\theta_2^*$ |
| 3 | $0$ | $0^\circ$ | $d_3^*$ | $0^\circ$ |

- 因为 $\alpha_2 = 180^\circ$（$\cos 180^\circ = -1, \sin 180^\circ = 0$），${}^{1}T_{2}$ 把 $z$ 轴翻转朝下，于是连乘得到：

$$
{}^{0}T_{3} =
\begin{bmatrix}
c_{12} & s_{12} & 0 & a_1 c_1 + a_2 c_{12} \\
s_{12} & -c_{12} & 0 & a_1 s_1 + a_2 s_{12} \\
0 & 0 & -1 & d_1 - d_3 \\
0 & 0 & 0 & 1
\end{bmatrix}
$$

**看第 4 列**：水平面坐标 $(a_1 c_1 + a_2 c_{12},\; a_1 s_1 + a_2 s_{12})$ 与平面 2R 完全一样，竖直高度为 $d_1 - d_3$（$d_3$ 越大，压装头越往下探！）——哪怕没有死背，看一眼第 4 列就能确信 100% 算对！

---

## 13. 必背公式速查表与考场避坑指南

### 13.1 必背核心公式速查表

| 编号 | 公式名称 | 数学表达式 | 适用场景 / 备注 |
|---|---|---|---|
| 1 | 坐标变换基本式 | ${}^{j}r = {}^{j}R_{i}\,{}^{i}r + {}^{j}p_{i}$ | 先旋转对齐方向，再加原点偏移 |
| 2 | 旋转矩阵定义 | ${}^{j}R_{i} = \big[\;{}^{j}\hat{x}_i \ \mid\ {}^{j}\hat{y}_i \ \mid\ {}^{j}\hat{z}_i\;\big] \in SO(3)$ | 列向量是 $\{i\}$ 的轴在 $\{j\}$ 中的表达 |
| 3 | 旋转矩阵性质 | $R^\top = R^{-1},\quad \det(R) = +1$ | 逆旋转直接转置，绝不手算求逆 |
| 4 | Z-Y-X 欧拉角 | ${}^{j}R_{i} = R_Z(\alpha) R_Y(\beta) R_X(\gamma)$ | 绕运动轴右乘；$\beta = \pm 90^\circ$ 发生万向锁 |
| 5 | 齐次变换矩阵 | ${}^{j}T_{i} = \begin{bmatrix} {}^{j}R_{i} & {}^{j}p_{i} \\ \mathbf{0}^\top & 1 \end{bmatrix} \in SE(3)$ | 统一平移与旋转为 $4\times 4$ 矩阵乘法 |
| 6 | 齐次矩阵求逆 | $\left({}^{j}T_{i}\right)^{-1} = {}^{i}T_{j} = \begin{bmatrix} R^\top & -R^\top p \\ \mathbf{0}^\top & 1 \end{bmatrix}$ | 右上角是 $-R^\top p$，不是 $-p$！ |
| 7 | 正向运动学链 | ${}^{0}T_{n} = {}^{0}T_{1}\,{}^{1}T_{2}\cdots{}^{n-1}T_{n}$ | 相邻上下标消去律 |
| 8 | D-H 四步分解 | ${}^{i-1}T_{i} = R_{z,\theta_i}\,T_{z,d_i}\,T_{x,a_i}\,R_{x,\alpha_i}$ | 先 $z$ 组后 $x$ 组，依次右乘 |
| 9 | 标准 D-H 矩阵 | $\begin{bmatrix} c_\theta & -s_\theta c_\alpha & s_\theta s_\alpha & a c_\theta \\ s_\theta & c_\theta c_\alpha & -c_\theta s_\alpha & a s_\theta \\ 0 & s_\alpha & c_\alpha & d \\ 0 & 0 & 0 & 1 \end{bmatrix}$ | 考场必背核心矩阵 |

### 13.2 考场与工程高频踩坑避雷表

| 场景 | 正确操作 | 90% 新手会踩的坑 | 考场 3 秒自检口诀 |
|---|---|---|---|
| 写旋转矩阵 ${}^{j}R_{i}$ | 把 $\{i\}$ 的轴写成**列向量** | 写成行向量（错写成了 ${}^{i}R_{j}$） | **“目标轴，竖着排”** |
| 写 $R_Y(\theta)$ | $-\sin\theta$ 在**左下角** $(3,1)$ | 照搬 $R_Z, R_X$ 把负号放右上角 | **“X、Z 右上负，唯独 Y 左下负”** |
| 齐次矩阵求逆 $T^{-1}$ | 右上角写 $-R^\top p$ | 直接写 $-p$ | 查模长：$\lVert p \rVert = \lVert -R^\top p \rVert$ |
| 多步变换相乘顺序 | 固定系**左乘**，运动系**右乘** | 无论什么题都盲目从左往右乘 | **“固左动右”** |
| 矩阵连乘检查 | ${}^{k}T_{j}\,{}^{j}T_{i} = {}^{k}T_{i}$ | 乘法顺序写反导致内标不匹配 | **“内标相同才能消”** |
| 填 D-H 参数表 | 每行 $\{\theta_i, d_i\}$ **仅 1 个变量** | 一行标出两个 `*` 或全常数 | R 关节标 $\theta^*$，P 关节标 $d^*$ |
| 区分 $a_i$ 与 $\alpha_i$ | $a_i$ 是长度，$\alpha_i$ 是扭角 | 写反符号或把两轴平行记成 $a_i=0$ | **拉丁长度、希腊角度；平行 $\alpha=0$，相交 $a=0$** |
| 检验最终 ${}^{0}T_{n}$ | 代入 $\theta_i=0$ 或 $90^\circ$ 比对图纸 | 算完直接交卷不验算 | **查第 4 列位置是否符合机械臂物理常识** |

---

## 14. 零基础自测思考题（含折叠详解）

### 第 1 题：理解上下标与旋转矩阵求逆
已知坐标系 $\{1\}$ 是由坐标系 $\{0\}$ 绕 $\hat{z}_0$ 轴逆时针旋转 $90^\circ$ 得到的。现在空间中有一个点 $P$，在**基坐标系 $\{0\}$** 中的坐标是 ${}^{0}p = [2, 0, 0]^\top$。请问：该点在**坐标系 $\{1\}$** 中的坐标 ${}^{1}p$ 是多少？请同时用矩阵计算和画图直觉验证。

> [!faq]- 点击查看详解
> - **矩阵计算**：
>   先写 ${}^{0}R_{1} = R_Z(90^\circ) = \begin{bmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix}$。
>   注意题目给了 ${}^{0}p$、要求 ${}^{1}p$，需要用 ${}^{1}R_{0} = \left({}^{0}R_{1}\right)^\top$：
>   $$
>   {}^{1}p = {}^{1}R_{0}\,{}^{0}p = \begin{bmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 2 \\ 0 \\ 0 \end{bmatrix} = \begin{bmatrix} 0 \\ -2 \\ 0 \end{bmatrix}
>   $$
> - **画图直觉验证**：$\{0\}$ 的 $\hat{x}_0$ 朝东，点 $P$ 在正东 2 米处。$\{1\}$ 逆时针转 $90^\circ$ 后，$\hat{x}_1$ 朝北、$\hat{y}_1$ 朝西，于是正东方向正好是 $-\hat{y}_1$ 方向！所以点 $P$ 在 $\{1\}$ 里位于 $(0, -2, 0)$ $\checkmark$！

---

### 第 2 题：齐次变换矩阵的“左乘 vs 右乘”实战
一个移动机器人初始与世界系 $\{0\}$ 重合。它依次执行两步动作：① 沿当前 $x$ 轴前进 $3$ 米；② 绕当前 $z$ 轴逆时针旋转 $90^\circ$。
1. 请写出最终齐次变换矩阵 ${}^{0}T_{1}$；
2. 如果把两步动作改成“① 先沿世界 $x_0$ 轴前进 $3$ 米，② 再绕**世界原点 $z_0$ 轴**逆时针旋转 $90^\circ$”，最终矩阵又是什么？两种情况下机器人最终停在哪里？

> [!faq]- 点击查看详解
> 1. **动作均绕/沿当前运动系（右乘）**：
>    $$
>    T_1 = \mathrm{Trans}(\hat{x}, 3)\,\mathrm{Rot}(\hat{z}, 90^\circ)
>    = \begin{bmatrix} 1 & 0 & 0 & 3 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    \begin{bmatrix} 0 & -1 & 0 & 0 \\ 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    = \begin{bmatrix} 0 & -1 & 0 & 3 \\ 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    $$
>    机器人先走到 $(3, 0, 0)$，然后原地左转 $90^\circ$，停在 **$(3, 0, 0)$**。
> 2. **动作均绕/沿世界固定系（左乘）**：后发生的 $\mathrm{Rot}(\hat{z}, 90^\circ)$ 乘在左边！
>    $$
>    T_2 = \mathrm{Rot}(\hat{z}, 90^\circ)\,\mathrm{Trans}(\hat{x}, 3)
>    = \begin{bmatrix} 0 & -1 & 0 & 0 \\ 1 & 0 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    \begin{bmatrix} 1 & 0 & 0 & 3 \\ 0 & 1 & 0 & 0 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    = \begin{bmatrix} 0 & -1 & 0 & 0 \\ 1 & 0 & 0 & 3 \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}
>    $$
>    机器人先走到 $(3, 0, 0)$，然后像绕圆规一样**绕世界原点**逆时针甩过 $90^\circ$，最终停在 **$(0, 3, 0)$**！

---

### 第 3 题：为什么齐次变换矩阵不用 $3\times 3$？最后一行为什么必须是 $[0, 0, 0, 1]$？
如果有人说“既然三维平移只有 3 个数，旋转是 $3\times 3$ 矩阵，为什么非要扩成 $4\times 4$ 矩阵，不能用 $3\times 3$ 矩阵表示平移吗？”请用一句话从线性代数角度反驳他，并解释 $[v_x, v_y, v_z, 0]^\top$ 和 $[p_x, p_y, p_z, 1]^\top$ 的区别。

> [!faq]- 点击查看详解
> - **反驳**：任何 $3\times 3$ 矩阵乘以零向量 $\mathbf{0}$ 结果必为 $\mathbf{0}$，意味着线性映射永远固定原点不动；而平移的核心功能恰恰是把原点移动到 $d \neq \mathbf{0}$，因此**不可能**用 $3\times 3$ 矩阵乘法表示平移（平移是仿射变换 Affine Transformation，不是线性变换）。
> - **末位 1 vs 0 的区别**：末尾是 `1` 表示**空间点**，乘上 $T$ 后得到 $R p + d$（既旋转又平移）；末尾是 `0` 表示**纯方向向量**（如速度、法向量），乘上 $T$ 后得到 $R v + 0\cdot d = R v$（只随坐标系旋转，不受原点平移影响）。底行 $[0,0,0,1]$ 确保这种物理类型在任意次复合变换下保持不变。

---

### 第 4 题：D-H 两条约束与参数表纠错
某同学在给一个 3-DOF 机械臂写 D-H 参数表时，写出了如下表格，请问他至少犯了 **2 处** 明显错误，你能一眼揪出来吗？

| Link $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|---|---|---|---|---|
| 1 | $l_1^*$ | $0^\circ$ | $d_1$ | $\theta_1^*$ |
| 2 | $l_2$ | $-90^\circ$ | $d_2^*$ | $\theta_2^*$ |
| 3 | $0$ | $0^\circ$ | $0$ | $0^\circ$ |

> [!faq]- 点击查看详解
> 至少有 **3 处硬伤**：
> 1. **Link 1 的 $a_1 = l_1^*$ 标了变量星号**：$a_i$ 是连杆机加工长度，属于连杆固有几何常数，**绝对不可能是关节变量**！
> 2. **Link 2 同时标了 $d_2^*$ 和 $\theta_2^*$ 两个变量**：标准 D-H 参数针对 1-DOF 关节（R 或 P），每一行 $\{\theta_i, d_i\}$ **有且只能有一个变量**！（若是 2-DOF 圆柱关节，必须拆成一行 R + 一行 P 来写。）
> 3. **Link 3 整行没有关节变量**：如果这是第 3 个驱动关节对应的连杆，那么 $d_3$ 或 $\theta_3$ 必有一个是变量；否则它只是固定工具偏移，不提供第 3 个自由度。

---

### 第 5 题：万向锁（Gimbal Lock）与四元数预告
为什么在 Z-Y-X 欧拉角中，当俯仰角 $\beta = -90^\circ$ 时也会发生万向锁？此时旋转矩阵只依赖于 $\alpha$ 和 $\gamma$ 的“和”还是“差”？

> [!faq]- 点击查看详解
> 将 $\beta = -90^\circ$（$c_\beta = 0, s_\beta = -1$）代入第 6.2 节的 Z-Y-X 旋转矩阵：
>
> $$
> {}^{j}R_{i}\Big|_{\beta=-90^\circ}
> = \begin{bmatrix}
> 0 & -c_\alpha s_\gamma - s_\alpha c_\gamma & -c_\alpha c_\gamma + s_\alpha s_\gamma \\
> 0 & -s_\alpha s_\gamma + c_\alpha c_\gamma & -s_\alpha c_\gamma - c_\alpha s_\gamma \\
> 1 & 0 & 0
> \end{bmatrix}
> = \begin{bmatrix}
> 0 & -\sin(\alpha + \gamma) & -\cos(\alpha + \gamma) \\
> 0 & \cos(\alpha + \gamma) & -\sin(\alpha + \gamma) \\
> 1 & 0 & 0
> \end{bmatrix}
> $$
>
> 可见此时整个矩阵**只依赖于和 $(\alpha + \gamma)$**（与 $\beta=+90^\circ$ 时依赖差 $(\alpha-\gamma)$ 恰好对称），同样丢失了 1 个旋转自由度！正是为了彻底规避万向锁，实际机器人控制与仿真引擎内部通常改用**四元数（Quaternions）**或直接使用旋转矩阵 $SO(3)$。

---

## 15. 中英双语核心术语表（Glossary）

| English Term | 中文术语 | 一句话大白话解释 |
|---|---|---|
| Kinematics | 运动学 | 只研究“怎么动、去哪儿、朝哪儿”，不管背后用了多大力气 |
| Dynamics | 动力学 | 把质量、惯性、力与力矩算进来，研究“多大劲儿产生多大加速度” |
| Forward Kinematics (FK) | 正向运动学 | 已知每个关节转角/伸缩量，唯一算出末端手爪的位置和朝向 |
| Inverse Kinematics (IK) | 逆向运动学 | 已知目标抓取点位姿，反推每个关节该怎么弯（常有多解或无解） |
| Kinematic Chain | 运动链 | 由刚性连杆通过关节首尾相连组成的机构链条 |
| Serial Manipulator | 串联机械臂 | 单条开环链条从底座串到末端（如 KUKA 六轴臂、达芬奇手术机器人） |
| Parallel Manipulator | 并联机械臂 | 多条独立支链共同支撑同一末端平台（如 Stewart 平台、Delta 分拣机） |
| Link | 连杆 | 运动链中假设绝不变形的刚性构件（$n$ 关节对应 $n+1$ 连杆，Link 0 为基座） |
| Joint | 关节 | 连接相邻两根连杆、允许相对运动的机械约束 |
| End-Effector | 末端执行器 | 装在机械臂最末端直接干活的工具（夹爪、吸盘、焊枪、手术刀等） |
| Revolute Joint (R) | 旋转关节 | 类似门合页的 1 自由度关节，关节变量为转角 $\theta_i$ |
| Prismatic Joint (P) | 移动关节 | 类似抽屉滑轨的 1 自由度关节，关节变量为伸缩位移 $d_i$ |
| Degree of Freedom (DOF) | 自由度 | 完全确定机构或刚体位形所需的最小独立参数个数（三维刚体为 6 DOF） |
| Joint Variable | 关节变量 | 描述 1-DOF 关节状态的单个数值 $q_i$（旋转为 $\theta_i$，移动为 $d_i$） |
| Cartesian / Articulated / Spherical / SCARA | 直角坐标 / 关节型 / 球坐标 / SCARA 机械臂 | 四大经典定位构型：PPP、RRR、RRP（Stanford 臂）、RRP（三轴平行装配臂） |
| Pose | 位姿 | 刚体在空间中的“位置 + 姿态”统称，三维空间至少需 6 个参数 |
| Coordinate Frame | 坐标系 | 固连在刚体上的原点与三根正交单位轴，用来量化相对位姿 |
| Position Vector | 位置向量 | 描述某原点相对参考系位置的 $3\times 1$ 向量 ${}^{j}p_i$ |
| Rotation Matrix | 旋转矩阵 | 列向量为目标系基轴在参考系中坐标的 $3\times 3$ 正交矩阵 ${}^{j}R_i$ |
| Special Orthogonal Group ($SO(3)$) | 特殊正交群 | 所有满足 $R^\top R = I$ 且 $\det(R)=+1$ 的三维真实旋转矩阵集合 |
| Euler Angles | 欧拉角 | 依次绕“当前运动坐标系”坐标轴旋转的三个角度（如 Z-Y-X） |
| Fixed Angles | 固定角 | 依次绕“初始固定坐标系”坐标轴旋转的三个角度（如 Roll-Pitch-Yaw） |
| Gimbal Lock | 万向锁 | 欧拉角在特定角度（如 $\beta=\pm 90^\circ$）时两根转轴重合、丢失 1 个自由度的奇异现象 |
| Homogeneous Transformation Matrix | 齐次变换矩阵 | 升维至 $4\times 4$、把旋转与平移统一成矩阵乘法的变换矩阵 ${}^{j}T_i$ |
| Special Euclidean Group ($SE(3)$) | 特殊欧氏群 | 所有三维刚体齐次变换矩阵组成的集合，具备 6 个自由度 |
| Premultiply / Postmultiply | 左乘 / 右乘 | 绕固定系变换用左乘，绕运动系变换用右乘 |
| Denavit–Hartenberg (D-H) Convention | D-H 参数法 | 用两条几何约束将相邻连杆变换从 6 参数压缩为 4 参数的标准化建系法 |
| Common Normal | 公垂线 | 空间两相邻关节轴 $\hat{z}_{i-1}$ 与 $\hat{z}_i$ 之间的最短垂线段（即 $\hat{x}_i$ 方向） |
| Link Length ($a_i$) / Link Twist ($\alpha_i$) | 连杆长度 / 连杆扭角 | 描述连杆固有加工形状的两个常数（沿/绕公垂线 $\hat{x}_i$） |
| Link Offset ($d_i$) / Joint Angle ($\theta_i$) | 连杆偏移 / 关节角 | 描述相邻连杆在关节轴 $\hat{z}_{i-1}$ 上相对运动的两个参数（其一为关节变量） |

---
*下一讲预告：[Lecture 6 — 逆向运动学（解析解、雅可比矩阵与数值迭代求逆）](/posts/air5023/06-inverse-kinematics/)*
