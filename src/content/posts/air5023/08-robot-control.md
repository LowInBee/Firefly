---
title: "Lecture 8 — 机器人控制：从 PID 到基于模型的计算力矩控制"
published: 2026-09-09
description: "视觉伺服、二阶系统三种阻尼响应、PID 控制、控制律划分、计算力矩控制与李雅普诺夫稳定性。"
tags: ["robotics","control-theory","pid","computed-torque","visual-servoing","lyapunov-stability","CUHKSZ"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 8
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/) | 下一讲：[Lecture 9 能观性与观测器](/posts/air5023/09-observers/)

---

# Lecture 8：机器人控制（Robot Control）—— 从 PID 到基于模型的计算力矩控制

> [!abstract] 本讲导航与核心主线
> 前几讲我们学会了描述机器人的“几何位置”（运动学）、“速度映射”（雅可比矩阵）以及“力与运动的关系”（[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)）。但知道了物理规律，机器人还不会自己动起来——**怎么给电机下达精确的力矩或速度指令，让机器人顶住重力、摩擦和外界干扰，乖乖听话地到达目标位置或走完指定轨迹？** 这就是本讲的主题：**机器人控制（Robot Control）**。
>
> **全讲底层逻辑只有一条**：
> 1. 先用微分方程描述机器人（**建模**）；
> 2. 写下我们希望“误差”如何归零的理想方程（**设计期望误差动力学**）；
> 3. 反解出电机应该输出多大的力/速度（**设计控制律**）；
> 4. 用数学（极点位置或能量耗散）证明系统绝对不会发散失控（**稳定性分析**）。
>
> 读完本讲，哪怕你从未学过《自动控制原理》和《常微分方程》，也能从零彻底掌握：**视觉伺服、二阶系统三种阻尼、PD/PID 物理本质与调参、控制律划分、轨迹跟踪与抗扰、机械臂计算力矩控制、以及李雅普诺夫能量稳定性证明**。

---

## 1. 什么是控制？—— 规划 vs 控制与控制理论全景地图

### 1.1 规划（Planning）与控制（Control）的区别

> [!tip] 💡 生活化直觉：导航 App vs 司机的手脚
> 想象你开车从深圳北站去香港中文大学（深圳）：
> - **规划（Planning）** 就像高德地图：它告诉你“应该走哪条路、在哪个路口拐弯、全程保持 60 km/h”。它只负责产出**目标指令（Reference / Command）**。
> - **控制（Control）** 就像你的眼睛、大脑和踩在油门/刹车上的脚：哪怕突然刮起大风、路面变成上坡、车里多坐了两个胖子，你也会盯着速度表和车道线，不断微调油门深度和方向盘角度，**把规划好的路线在物理世界里真正执行出来**。

在机器人学中，**控制任务（Control Tasks）** 是让机器人产生期望的物理行为，包括：
- 期望的位置（Desired Location）与姿态（Desired Orientation）；
- 期望的速度（Desired Velocity）与加速度（Desired Acceleration）；
- 期望的运动轨迹（Desired Trajectory）；
- 期望的接触力（Desired Force），例如机械臂擦玻璃、打磨零件时需要恒定按压力。

| 对比维度 | **规划（Planning）** | **控制（Control）** |
|---|---|---|
| 核心问题 | 机器人**应该做什么**？（What） | **怎么让它真正做到**？（How） |
| 输出结果 | 期望指令 / 参考轨迹（如 $x_d(t), \dot{x}_d(t), \ddot{x}_d(t)$） | 执行器物理信号（电机电流、力矩 $\tau$、速度指令 $v_c$） |
| 典型例子 | “2 秒内把末端从 A 点平滑移到 B 点” | “此刻给 6 个关节分别施加 $[12, -5, 3, \dots]^\top\text{ N}\cdot\text{m}$ 的力矩” |
| 失败原因 | 规划的路线撞墙了，或者超出关节限位 | 物理世界有摩擦、载重变化、风扰，机器人没按指令走 |

> [!important] 关键认知：为什么机器人不能只靠“算好几何角度”就完事？
> 如果世界是完美的，我们在前面讲完逆运动学和动力学就能直接让机器人工作。但真实世界里充满了**未建模摩擦（Unmodelled Friction）**、**负载变化（Payload Variation）**、**齿轮背隙（Gear Backlash）**和**外界碰撞干扰**。控制器并不关心目标合不合理，它的全部使命就是：**盯着实际值和目标值的差距，拼命把差距压成零**。

---

### 1.2 控制理论的两大课题与“机器人控制”的定位

根据课件 Part 1 第 5–6 页，**机器人控制（Robot Control）** 是更宏大的 **控制理论（Control Theory）** 学科中的一个核心应用子集（即 $\text{Robot Control} \subset \text{Control Theory}$）。整个控制理论研究围绕**两大课题**展开：

```mermaid
flowchart TD
    Root["控制系统研究的两大课题"] --> A["控制系统的分析 (Analysis)"]
    Root --> S["控制系统的综合 / 设计 (Synthesis & Design)"]

    A --> A1["状态空间描述 (State-Space)"]
    A1 --> A2["系统响应分析 (Response Analysis)"]
    A2 --> A3["系统结构分析 (Structural Analysis)"]
    A3 --> A4["能控性 (Controllability)"]
    A3 --> A5["能观性 (Observability) -> 见 Lecture 9"]
    A3 --> A6["稳定性 (Stability) -> 见本讲第 9 节"]

    S --> S1["控制系统的设计"]
    S1 --> S2["核心灵魂：反馈的思想 (Feedback)"]
    S2 --> S3["状态反馈 (State Feedback)"]
    S2 --> S4["输出反馈 (Output Feedback)"]
    S2 --> S5["动态补偿 (Dynamic Compensation)"]
    S2 --> S6["观测器设计 (Observer Design) -> 见 Lecture 9"]
    S2 --> S7["解耦设计 (Decoupling) -> 见本讲第 8 节"]
```

- **系统分析（Analysis）**：给你一个现成的系统，问它“性格怎么样？”——稳不稳定？能不能被控制到任意状态（**能控性（Controllability）**）？只看传感器能不能猜出内部全部状态（**能观性（Observability）**，下一讲 [Lecture 9](/posts/air5023/09-observers/) 的主角）？
- **系统综合/设计（Synthesis / Design）**：反过来，给你性能指标，让你“造一个控制器”去改造它——核心武器就是**反馈（Feedback）**，衍生出状态反馈、输出反馈、观测器设计和多关节解耦设计。

---

### 1.3 控制理论的数学工具与两大流派

课件 Part 1 第 7–8 页总结了控制理论最常用的五大数学工具及分类方式：

| 数学工具 | 英文术语 | 核心用途 |
|---|---|---|
| **矩阵** | Matrix | 描述多关节、多变量的状态空间模型 |
| **微分方程** | Differential Equations | 描述物理系统随时间演化的动力学规律（**本讲主角**） |
| **拉普拉斯变换** | Laplace Transform | 把微积分方程变成代数方程，做频域/传递函数分析 |
| **Z 变换** | Z-Transform | 计算机按固定采样周期控制的离散时间（数字）系统（拓展阅读） |
| **线性矩阵不等式** | Linear Matrix Inequality (LMI) | 现代鲁棒控制、最优控制的高阶工具（拓展阅读） |

按分析视角和模型特性，控制理论又有两组经典二分法：

1. **古典控制理论（Classical Control Theory） vs 现代控制理论（Modern Control Theory）**：
   - **古典控制**主要在**（复）频域（Complex Frequency Domain）**工作，靠拉普拉斯变换和传递函数分析单输入单输出（SISO）系统（如 PID、波特图、根轨迹）；
   - **现代控制**主要在**时域（Time Domain）**工作，靠矩阵、状态空间和微分方程处理多输入多输出（MIMO）系统（如机械臂多关节耦合、观测器、LQR、李雅普诺夫法）。
2. **线性控制系统（Linear Control System） vs 非线性控制系统（Non-Linear Control System）**：
   - 如果系统的数学模型可以写成**线性微分方程**（未知函数 $x$ 及其导数 $\dot{x}, \ddot{x}$ 都是一次幂，没有 $\sin x$、$x^2$、$x\dot{x}$ 这类乘积或非线性函数），就是**线性系统**；否则是**非线性系统**。
   - 真实机器人（例如出现 $\cos\theta_2, \sin\theta_2, \dot{\theta}_1\dot{\theta}_2$ 的机械臂）几乎都是非线性的！工程上通常采用两种策略：**局部线性化（Linearization）**（在某个工作点附近做泰勒一阶展开近似），或者直接用本讲第 8 节的**反馈线性化 / 计算力矩控制**把非线性项精准抵消掉。

---

### 1.4 开环控制 vs 闭环反馈控制

> [!tip] 💡 生活化直觉：烤面包机 vs 恒温热水器
> - **开环控制（Open-Loop Control）** 像老式定时烤面包机：你设定加热 2 分钟，它不管面包是刚从冰箱拿出来的还是已经烤焦了，傻傻地加热完 2 分钟就弹出——**没有眼睛看结果**。
> - **闭环反馈控制（Closed-Loop Feedback Control）** 像你洗澡调水温：手伸到水里摸一下（**传感器测量**），觉得烫了就往冷水方向拧一点，觉得凉了就往热水方向拧一点，直到水温刚刚好——**把实际输出拉回来和目标做比较**。

下面是课件 Part 1 第 9 页标准框图的复现：

```mermaid
flowchart LR
    subgraph OL["开环控制 Open-Loop Control (无反馈)"]
        direction LR
        I1["输入指令 Input"] --> C1["控制器 Controller"]
        C1 -- "驱动信号 Actuating Signal" --> P1["被控对象 Plant"]
        P1 --> O1["实际输出 Output"]
    end

    subgraph CL["闭环反馈控制 Closed-Loop Control (有反馈)"]
        direction LR
        I2["目标输入 Input"] --> Sum(("⊕ 比较点"))
        Sum -- "误差 Error = 目标 - 实际" --> C2["控制器 Controller"]
        C2 -- "驱动信号 Actuating Signal" --> P2["被控对象 Plant"]
        P2 --> O2["实际输出 Output"]
        O2 --> FB["反馈传感器 Feedback"]
        FB -- "负反馈 (-)" --> Sum
    end
```

| 特性对比 | **开环控制（Open-Loop）** | **闭环反馈控制（Closed-Loop）** |
|---|---|---|
| 是否有传感器反馈 | 无 | 有（如编码器、IMU、相机） |
| 抗外界干扰能力 | 极差（误差越积越大） | 强（能自动发现偏差并纠偏） |
| 对模型精度依赖 | 极高（参数算错就彻底跑偏） | 较低（靠反馈能容忍一定模型误差） |
| 成本与复杂度 | 便宜、结构简单、无稳定性风险 | 贵、需传感器、增益调太大可能**发散振荡** |
| 典型例子 | 不带编码器的步进电机、老式洗衣机定时甩干 | 带编码器的伺服电机、空调恒温、无人机悬停 |

---

### 1.5 控制的数学本质：四步闭环心法

课件 Part 1 第 10 页用四句话点破了整个控制学科的**数学本质（The Mathematical Nature of Control）**：

1. **建模（Modelling）**：先用微分方程把物理系统的动力学规律写出来（这就是 [Lecture 7](/posts/air5023/07-dynamics/) 干的事）；
2. **设计控制器（Design Controller）**：往方程里塞进一个我们可控的输入项（力、力矩或速度），去**改写**原系统的微分方程；
3. **让误差按期望收敛（Error Convergence）**：精心挑选这个控制输入，让“误差 $e(t)$”满足一个我们喜欢的、会自动归零的微分方程；
4. **实现期望行为（Desired Behavior）**：只要误差 $e(t) \to 0$，机器人的真实状态就必然乖乖贴合我们的期望目标！

> [!important] 一句话背诵全讲核心
> **控制不是去“命令”物理世界，而是通过反馈改写系统的微分方程，让“误差”像滑滑梯一样自动滑向 0。**

---

## 2. 入门案例：视觉伺服控制（Visual Servo Control）

在进入经典的弹簧-阻尼和 PID 之前，课件先用机器人领域最酷的应用之一——**视觉伺服控制（Visual Servo Control / Visual Servoing）**——带你把上面“四步心法”完整演练一遍！

### 2.1 直觉与系统闭环框图

> [!tip] 💡 生活化直觉：伸手抓桌上的水杯
> 你的眼睛看着杯子，同时看着自己的手。只要眼睛看到“手在杯子左边 10 厘米”，大脑就命令手臂往右移；移到只剩 2 厘米时，大脑就放慢速度轻轻凑上去；当手和杯子重合（误差为 0），手臂停下。**把眼睛换成摄像头，把大脑换成特征空间控制律，把手臂换成 6 自由度机械臂，这就是视觉伺服！**

对应课件 Part 1 第 12 页的“眼在手上（Eye-in-Hand）”视觉伺服系统框图如下：

```mermaid
flowchart LR
    Fd["期望图像特征 f_d / s*"] --> Sum(("⊕"))
    Sum -- "特征误差 e" --> Law["特征空间控制律 Feature Space Control Law"]
    Law --> Amp["功率放大器 Power Amplifiers"]
    Amp --> Robot["机械臂与末端相机 Robot + Camera"]
    Robot -- "实时视频流 video" --> Ext["图像特征提取 Image Feature Extraction"]
    Ext -- "当前特征 f / s(t)" --> Sum
```

> [!note] 📚 课件推荐的三篇视觉伺服经典文献（均已上传 Blackboard，可用于课程 Term Project）
> 1. S. Hutchinson, G. Hager, and P. Corke, *"A Tutorial on Visual Servo Control,"* IEEE Trans. Robot. Autom., vol. 12, no. 5, pp. 651–670, 1996.
> 2. F. Chaumette and S. Hutchinson, *"Visual servo control. I. Basic approaches,"* IEEE Robot. Autom. Mag., vol. 13, no. 4, pp. 82–90, 2006.
> 3. F. Chaumette and S. Hutchinson, *"Visual servo control. II. Advanced approaches,"* IEEE Robot. Autom. Mag., vol. 14, no. 1, pp. 109–118, 2007.

---

### 2.2 数学建模：特征误差与交互矩阵

我们先把问题简化为最清晰的场景（Part 1 p.13）：
- 目标物体静止不动，期望的相机位姿固定（因此期望特征 $\mathbf{s}^*$ 是一个常向量，导数为 $\mathbf{0}$）；
- 摄像头刚性安装在 6 自由度（6-DOF）机械臂的末端执行器上。

1. **定义图像特征误差（Feature Error）**：
   设当前从相机画面提取出的图像特征向量为 $\mathbf{s}(t) \in \mathbb{R}^k$（例如目标四个角点的像素坐标、质心坐标、面积等），目标位置对应的期望特征为 $\mathbf{s}^* \in \mathbb{R}^k$，定义误差：

$$\mathbf{e}(t) = \mathbf{s}(t) - \mathbf{s}^*$$

2. **建立“相机运动”到“图像变化”的桥梁**：
   当相机以空间速度 $\mathbf{v}_c \in \mathbb{R}^6$（包含 3 个线速度 + 3 个角速度）运动时，画面上的特征点会跟着移动，其变化率 $\dot{\mathbf{s}}$ 与相机速度 $\mathbf{v}_c$ 满足线性映射关系：

$$\dot{\mathbf{s}} = \mathbf{L}\,\mathbf{v}_c$$

   这里的矩阵 $\mathbf{L} \in \mathbb{R}^{k \times 6}$ 叫做**特征雅可比矩阵（Feature Jacobian Matrix）**，在视觉伺服领域更常称为**交互矩阵（Interaction Matrix）**。它与 [Lecture 6 雅可比矩阵](/posts/air5023/06-inverse-kinematics/) 本质完全一样——只不过以前是从“关节速度映射到末端速度”，现在是从“相机空间速度映射到图像像素特征速度”。

3. **得到误差动力学模型**：
   因为目标静止（$\dot{\mathbf{s}}^* = \mathbf{0}$），所以 $\dot{\mathbf{e}}(t) = \dot{\mathbf{s}}(t) - \mathbf{0} = \dot{\mathbf{s}}(t)$，代入上式得：

$$\dot{\mathbf{e}} = \mathbf{L}\,\mathbf{v}_c$$

---

### 2.3 设计比例控制律 & 零基础手解 $\dot{\mathbf{e}} = -\lambda \mathbf{e}$

现在进入控制四步法的第 2、3 步：**我们希望误差 $\mathbf{e}(t)$ 怎么变小？**
最简单、最优雅的衰减方式，就是让每个误差分量彼此独立地按**指数规律衰减（Exponential Decoupled Decrease）**：

$$\dot{\mathbf{e}} = -\lambda \mathbf{e}, \qquad \lambda > 0$$

> [!info]- 🔧 前置知识速补：为什么 $\dot{e} = -\lambda e$ 就一定是指数归零？（课件 p.15 Memo 1 完整验证）
> 哪怕你没学过微分方程，也能 3 步推出来！
>
> **方法一：标量版（分离变量法）**
> 方程 $\frac{de}{dt} = -\lambda e$ 说的是：“$e$ 下降的速度正比于它当前的大小”（就像滚烫的咖啡降温，越烫降得越快）。把含 $e$ 的移到左边，含 $t$ 的移到右边：
>
> $$\frac{de}{e} = -\lambda\,dt$$
>
> 两边同时积分（回忆 $\int \frac{1}{e}de = \ln\lvert e \rvert$）：
>
> $$\ln\lvert e(t) \rvert = -\lambda t + C \;\Longrightarrow\; e(t) = e(0)\,e^{-\lambda t}$$
>
> **方法二：向量版（积分因子法，不需要除以向量！）**
> 对向量方程 $\dot{\mathbf{e}} + \lambda \mathbf{e} = \mathbf{0}$，两边同乘一个标量函数 $e^{\lambda t}$，利用乘法求导法则：
>
> $$\frac{d}{dt}\!\left(e^{\lambda t}\mathbf{e}(t)\right) = \lambda e^{\lambda t}\mathbf{e}(t) + e^{\lambda t}\dot{\mathbf{e}}(t) = e^{\lambda t}\!\left(\dot{\mathbf{e}}(t) + \lambda\mathbf{e}(t)\right) = \mathbf{0}$$
>
> 导数恒为 $\mathbf{0}$ 说明 $e^{\lambda t}\mathbf{e}(t)$ 是一个常向量，等于它在 $t=0$ 时的值 $e^0\mathbf{e}(0) = \mathbf{e}(0)$！两边同乘 $e^{-\lambda t}$ 即得：
>
> $$\mathbf{e}(t) = e^{-\lambda t}\,\mathbf{e}(0)$$
>
> **物理意义**：因为 $\lambda > 0$，当 $t \to \infty$ 时，$e^{-\lambda t} \to 0$，所以误差 $\mathbf{e}(t)$ 必定指数收敛到 $\mathbf{0}$！且 $\lambda$ 越大，收敛越快（经过 $t = 1/\lambda$ 秒，误差就衰减到原来的 $e^{-1} \approx 36.8\%$）。

把期望误差动力学 $\dot{\mathbf{e}} = -\lambda \mathbf{e}$ 与物理方程 $\dot{\mathbf{e}} = \mathbf{L}\mathbf{v}_c$ 画上等号：

$$\mathbf{L}\,\mathbf{v}_c = -\lambda \mathbf{e} \;\Longrightarrow\; \boxed{\mathbf{v}_c = -\lambda \mathbf{L}^{-1}\mathbf{e}}$$

这就得到了一个**比例控制律（Proportional Control Law）**：
- **合理性自检**：如果误差 $\mathbf{e} = \mathbf{0}$，算出的相机速度 $\mathbf{v}_c = \mathbf{0}$（到了目标就稳稳停住）；如果误差翻倍，给相机的纠偏速度也翻倍！

---

### 2.4 工程现实拆解（补全课件 Part 1 p.15 Memos）

理想公式 $\mathbf{v}_c = -\lambda \mathbf{L}^{-1}\mathbf{e}$ 很美，但课件第 15 页专门留下了 3 个极具含金量的思考备忘（Memos）：

1. **为什么现实中 $\mathbf{L}^{-1}$ 往往不存在，而要用摩尔-彭罗斯伪逆（Moore–Penrose Pseudo-Inverse）$\mathbf{L}^+$？**
   - $\mathbf{L}$ 的维度是 $k \times 6$（$k$ 个图像特征，6 个相机自由度）。只有当 $k=6$ 且满秩时方阵逆 $\mathbf{L}^{-1}$ 才存在！
   - 若特征太少（$k < 6$，欠定系统，解有无穷多），我们挑出相机速度范数最小（最省力）的解：

     $$\mathbf{L}^+ = \mathbf{L}^\top(\mathbf{L}\mathbf{L}^\top)^{-1} \qquad (k < 6)$$

   - 若特征很多（$k > 6$，超定系统，例如取了 4 个角点即 $k=8$ 个像素坐标，方程无精确解），我们取最小二乘最优解：

     $$\mathbf{L}^+ = (\mathbf{L}^\top\mathbf{L})^{-1}\mathbf{L}^\top \qquad (k > 6)$$

   - 于是实用控制律改写为：

     $$\mathbf{v}_c = -\lambda \mathbf{L}^+ \mathbf{e}$$

   - **防奇异技巧**：当 $\mathbf{L}$ 接近奇异（退化、失秩）时，$\mathbf{L}^+$ 会让速度指令爆炸，工程上改用与 Lecture 6 逆运动学完全相同的**阻尼最小二乘法（Damped Least Squares / Levenberg–Marquardt）**：$\mathbf{L}_\mu^+ = \mathbf{L}^\top(\mathbf{L}\mathbf{L}^\top + \mu^2 \mathbf{I})^{-1}$。

2. **如果不知道精确的 $\mathbf{L}$ 怎么办？（如何近似 $\mathbf{L}$ 和 $\mathbf{L}^+$）**
   - **解析法（Analytic）**：利用相机内参和物体 3D 模型（尤其是像素深度 $Z$）直接用公式算出 $\mathbf{L}$；若深度 $Z$ 难测，常直接用目标位置的固定矩阵 $\mathbf{L}^*$ 代替当前 $\mathbf{L}(t)$；
   - **离线标定/直接估计（Direct Estimation）**：让机械臂沿 6 个方向各微动一小步，记录画面特征怎么变，直接拟合出 $\mathbf{L}$；
   - **在线数值更新（Online Numerical Estimation，如 Broyden 更新）**：一边动一边根据上一步的实测特征变化 $\Delta \mathbf{s}$ 和速度 $\Delta \mathbf{v}_c$ 实时修正估计值 $\hat{\mathbf{L}}$：

     $$\hat{\mathbf{L}}_{k+1} = \hat{\mathbf{L}}_k + \beta\,\frac{(\Delta \mathbf{s} - \hat{\mathbf{L}}_k \Delta \mathbf{v}_c)\Delta \mathbf{v}_c^\top}{\Delta \mathbf{v}_c^\top \Delta \mathbf{v}_c}$$

---

## 3. 控制界的“氢原子”：标准二阶弹簧-阻尼系统与零基础 ODE 速成

在物理学里，学懂了“氢原子”就摸到了量子力学的大门；在控制理论里，学懂了**二阶弹簧-阻尼系统（Second-Order Mass-Spring-Damper System）**，你就看穿了 80% 机器人控制系统的脾气！

### 3.1 物理模型与受力拆解

想象水平面上有一个质量为 $m$ 的木块（对应 Part 1 p.17 示意图）：
- 右边用一根劲度系数为 $k$ 的弹簧连在墙上（坐标 $x=0$ 为弹簧自然原长位置，向右为正方向）；
- 底部与地面之间有粘性阻尼摩擦，摩擦系数为 $b$（速度越快，阻力越大，大小为 $b\dot{x}$）。

根据牛顿第二定律 $m\ddot{x} = \sum F$：
- 弹簧拉力总是想把木块拉回原点 $x=0$，方向与 $x$ 相反：$-kx$；
- 粘性阻尼力总是阻碍运动，方向与速度 $\dot{x}$ 相反：$-b\dot{x}$。

于是 $m\ddot{x} = -b\dot{x} - kx$，全部移到左边，就得到本讲最核心的**开环自由响应动力学模型**：

$$\boxed{m\ddot{x} + b\dot{x} + kx = 0}$$

| 方程项 | 物理含义 | 单位与特性 |
|---|---|---|
| $m\ddot{x}$ | **惯性项（Inertia）** | $m > 0$，质量越大越“笨重”，越难加速也越难刹住 |
| $b\dot{x}$ | **粘性阻尼/摩擦项（Viscous Damping / Friction）** | $b > 0$，像在水里划船，专门消耗能量、抑制晃动 |
| $kx$ | **弹性恢复项（Spring Stiffness）** | $k > 0$，弹簧越硬拉回原点的力越大，但也越容易来回弹 |

---

### 3.2 零基础前置速补：怎么手解 $m\ddot{x} + b\dot{x} + kx = 0$？

> [!info]- 🔧 前置知识速补：二阶常系数齐次线性微分方程 + 欧拉公式 + 为什么极点在左半平面就稳定？
> 课件 Part 2 第 2 页专门附了一张《Differential Equations Cheatsheet（微分方程速查表）》，里面最核心、机器人控制里天天用的就是**二阶常系数齐次线性 ODE**的解法！完全零基础只需记住 4 步套路：
>
> **第一步：为什么“猜”指数函数 $x(t) = e^{st}$？**
> 观察方程 $m\ddot{x} + b\dot{x} + kx = 0$：我们需要找一个函数 $x(t)$，它自己、它的一阶导数、它的二阶导数加权相加能互相抵消成 0！数学界只有一种函数求导之后“长得还和自己一模一样”——那就是指数函数 $e^{st}$：
> - $x(t) = e^{st}$
> - $\dot{x}(t) = s\,e^{st}$
> - $\ddot{x}(t) = s^2 e^{st}$
>
> **第二步：代入变成初中一元二次方程！**
> 把上面三个式子代入 $m\ddot{x} + b\dot{x} + kx = 0$：
>
> $$(ms^2 + bs + k)\,e^{st} = 0$$
>
> 因为 $e^{st}$ 永远不等于 $0$，所以括号里必须为 $0$！这就得到了**特征方程（Characteristic Equation）**：
>
> $$ms^2 + bs + k = 0$$
>
> 用初中求根公式算出两个根 $s_1, s_2$（在控制理论中，特征方程的根有一个响亮的名字，叫**极点（Poles）**）：
>
> $$s_{1,2} = \frac{-b \pm \sqrt{b^2 - 4mk}}{2m} = -\frac{b}{2m} \pm \frac{\sqrt{b^2 - 4mk}}{2m}$$
>
> **第三步：根据判别式 $\Delta = b^2 - 4mk$ 写出通解（3 种情况）**
> 1. **两个不相等的实根（$\Delta > 0$）**：通解是两者的线性叠加
>
>    $$x(t) = C_1 e^{s_1 t} + C_2 e^{s_2 t}$$
>
> 2. **两个相等的实重根（$\Delta = 0$，$s_1 = s_2 = s$）**：不能只写 $(C_1+C_2)e^{st}$（那就只剩一个常数了），数学上可以验证 $t e^{st}$ 是第二个线性无关的解（可用朗斯基行列式 Wronskian 验证）：
>
>    $$x(t) = (C_1 + C_2 t)e^{st}$$
>
> 3. **一对共轭复根（$\Delta < 0$，$s_{1,2} = \sigma \pm j\omega_d$，其中 $j = \sqrt{-1}$）**：
>    这里要用到数学界最美的公式——**欧拉公式（Euler's Formula）**：
>
>    $$e^{j\theta} = \cos\theta + j\sin\theta, \qquad e^{-j\theta} = \cos\theta - j\sin\theta$$
>
>    所以复指数解 $e^{(\sigma \pm j\omega_d)t} = e^{\sigma t} e^{\pm j\omega_d t} = e^{\sigma t}(\cos\omega_d t \pm j\sin\omega_d t)$。由于物理位移 $x(t)$ 必须是实数，取其实数线性组合就得到：
>
>    $$x(t) = e^{\sigma t}\left(C_1 \cos\omega_d t + C_2 \sin\omega_d t\right) = R\,e^{\sigma t}\cos(\omega_d t + \varphi)$$
>
>    其中幅值 $R = \sqrt{C_1^2 + C_2^2}$，相位满足 $C_1 = R\cos\varphi,\; C_2 = -R\sin\varphi$（利用 $\cos(\omega_d t + \varphi) = \cos\varphi\cos\omega_d t - \sin\varphi\sin\omega_d t$）。
>
> **第四步：用初始条件 $x(0)$ 和 $\dot{x}(0)$ 算出常数 $C_1, C_2$！**
>
> ---
> **🌟 终极顿悟：为什么“极点在复平面左半边”系统就一定稳定？**
> 任何一个解的包络线都由 $e^{\mathrm{Re}(s)\,t} = e^{\sigma t}$ 控制：
> - 若极点实部 $\sigma < 0$（位于**复平面左半边 LHP**）：随着时间 $t \to \infty$，$e^{\sigma t} \to 0$，不管怎么晃，最后一定归零 → **稳定（Stable）**！且越往左（$\sigma$ 越负），衰减越快！
> - 若极点实部 $\sigma > 0$（位于**复平面右半边 RHP**）：$e^{\sigma t} \to +\infty$，振幅越晃越大直接炸机 → **不稳定（Unstable）**！
> - 若极点有虚部 $\omega_d \neq 0$（不在实轴上）：就会出现 $\cos(\omega_d t)$ → **来回振荡（Oscillation）**！虚部越大，晃得越快！
>
> **结论：设计控制器，本质上就是把系统的极点搬到复平面左半边我们最喜欢的坐标上！**

---

### 3.3 通用语言：自然频率 $\omega_n$ 与阻尼比 $\zeta$

为了方便比较不同的物理系统（无论是 1 克的无人机还是 1 吨的工业机械臂），控制工程师把 $m\ddot{x} + b\dot{x} + kx = 0$ 两边同时除以 $m$：

$$\ddot{x} + \frac{b}{m}\dot{x} + \frac{k}{m}x = 0$$

引入两个世界通用的无量纲/标准化参数：
1. **无阻尼自然频率（Undamped Natural Frequency, $\omega_n$）**：

   $$\omega_n = \sqrt{\frac{k}{m}}$$

   直觉：假设完全没有摩擦力（$b=0$），弹簧和木块自己来回抖动的固有角频率。$\omega_n$ 越大，系统反应越快！
2. **阻尼比（Damping Ratio, $\zeta$）**：

   $$\zeta = \frac{b}{2\sqrt{mk}}$$

   直觉：衡量“刹车阻尼 $b$”和“弹簧弹性 $k$”谁占上风的比值！注意 $b^2 - 4mk$ 的正负号完全等价于 $\zeta^2 - 1$ 的正负号！

于是全世界所有的标准二阶系统都可以写成同一个标准形式（**Canonical Second-Order Form**）：

$$\boxed{\ddot{x} + 2\zeta\omega_n \dot{x} + \omega_n^2 x = 0}$$

对应的极点公式变成极其漂亮的对称形式：

$$s_{1,2} = -\zeta\omega_n \pm \omega_n\sqrt{\zeta^2 - 1}$$

当 $0 < \zeta < 1$ 时，极点为复数 $s_{1,2} = -\zeta\omega_n \pm j\omega_d$，其中**有阻尼振荡频率（Damped Natural Frequency）** $\omega_d = \omega_n\sqrt{1-\zeta^2} < \omega_n$（摩擦会让振荡变慢一点）。

---

### 3.4 三种阻尼状态与复平面极点图对照

> [!tip] 💡 生活化直觉：汽车过减速带时的减震器
> 想象你的车压过减速带，车身被顶起来后如何恢复平稳：
> - **过阻尼（Overdamped, $\zeta > 1$）**：减震油太粘稠了，车身绝不会上下弹，但慢吞吞像树懒一样半天才沉下去（**迟钝、无超调**）。
> - **欠阻尼（Underdamped, $0 < \zeta < 1$）**：减震器漏油了（摩擦太小），车子压过减速带后像弹簧床一样上下哐当哐当弹好几下才停（**反应快，但有超调和振荡**）。
> - **临界阻尼（Critically Damped, $\zeta = 1$）**：弹簧和阻尼完美平衡！车身干脆利落地“啪”一下落回原位，**一丁点都不反冲，而且是不反冲里最快的那一种**！对机械臂来说尤其重要——如果机械臂抓桌面上的杯子时发生**超调量（Overshoot）**，它就会一头撞穿桌面！

结合课件 Part 1 第 19–21 页的“左图（$s$ 复平面极点位置）+ 右图（时域曲线 $x(t)$）”对照汇总如下：

| 阻尼状态 | 判别条件（物理参数 / 阻尼比） | 极点 $s_{1,2}$ 在复平面位置 | 通解形式 $x(t)$ | 时域动态特征 |
|---|---|---|---|---|
| **无阻尼（Undamped）** | $b = 0$（$\zeta = 0$） | 纯虚轴上对称两点 $\pm j\omega_n$ | $R\cos(\omega_n t + \varphi)$ | 永不衰减的等幅振荡 |
| **欠阻尼（Underdamped）** | $b^2 < 4mk$（$0 < \zeta < 1$） | 左半平面一对上下对称共轭复极点 $-\zeta\omega_n \pm j\omega_d$ | $R e^{-\zeta\omega_n t}\cos(\omega_d t + \varphi)$ | 弹簧占优：**穿过目标线产生超调**，衰减振荡 |
| **临界阻尼（Critically Damped）** | $b^2 = 4mk$（$\zeta = 1$） | 负实轴上重合的一对重极点 $s_{1,2} = -\omega_n$ | $(C_1 + C_2 t)e^{-\omega_n t}$ | 阻尼与刚度平衡：**无超调情况下的最快收敛** |
| **过阻尼（Overdamped）** | $b^2 > 4mk$（$\zeta > 1$） | 负实轴上两个不相等的实极点 $s_1, s_2$ | $C_1 e^{s_1 t} + C_2 e^{s_2 t}$ | 摩擦占优：无超调、无振荡，但受较慢极点拖累，**反应迟钝** |
| **不稳定（Unstable）** | $b < 0$（$\zeta < 0$） | 右半平面（$\mathrm{Re}(s) > 0$） | 指数发散 | 振幅越来越大直至失控 |

> [!tip] 工程黄金法则：$\zeta \approx 0.707$ 与调节时间估算
> 实际工程中，如果允许极其轻微的超调（约 $4.3\% \sim 5\%$），常取 **$\zeta \approx 0.7$**，因为它的**上升时间（Rise Time）**比临界阻尼更短，综合**调节时间（Settling Time, $t_s$，误差永久进入 $\pm 2\%$ 带宽内的时间）**约为：
>
> $$t_s \approx \frac{4}{\zeta \omega_n}$$
>
> （极点离虚轴越远，即 $\zeta \omega_n$ 越大，调节时间 $t_s$ 就越短！）

---

### 3.5 三道课件数值例题：一步不跳完整手解（含课件勘误！）

> [!example] 公共已知条件（对应课件 Part 1 第 22 页）
> 质量块最初处于静止状态（初速度 $\dot{x}(0) = 0$），被拉到 $x = -1$ 处（初位置 $x(0) = -1$）然后松手释放。请分别求解以下三组参数在 $t \ge 0$ 时的精确运动方程 $x(t)$。

#### 例题 1（过阻尼 Overdamped）：$m = 1,\; b = 5,\; k = 6$

1. **列特征方程并求极点**：

   $$s^2 + 5s + 6 = 0 \;\Longrightarrow\; (s + 2)(s + 3) = 0 \;\Longrightarrow\; s_1 = -2,\; s_2 = -3$$

   检查判别式：$b^2 = 25 > 4mk = 24$（$\zeta = \frac{5}{2\sqrt{6}} \approx 1.02 > 1$），确为**过阻尼**，两个负实根。
2. **写通解并求一阶导数**：

   $$x(t) = C_1 e^{-2t} + C_2 e^{-3t}$$

   $$\dot{x}(t) = -2C_1 e^{-2t} - 3C_2 e^{-3t}$$

3. **代入初始条件 $x(0) = -1,\; \dot{x}(0) = 0$**：

   $$\begin{cases} x(0) = C_1 + C_2 = -1 \\ \dot{x}(0) = -2C_1 - 3C_2 = 0 \end{cases}$$

   由第二式得 $C_1 = -\frac{3}{2}C_2$，代入第一式：$-\frac{3}{2}C_2 + C_2 = -1 \implies -\frac{1}{2}C_2 = -1 \implies C_2 = 2$，于是 $C_1 = -3$。
4. **最终结果与检验**：

   $$\boxed{x(t) = -3e^{-2t} + 2e^{-3t} \qquad (t \ge 0)}$$

   - 验算：$x(0) = -3 + 2 = -1$ ✅；$\dot{x}(0) = (-2)(-3) + (-3)(2) = 6 - 6 = 0$ ✅；$t \to \infty$ 时 $x(t) \to 0$ ✅。

---

#### 例题 2（欠阻尼 Underdamped）：$m = 1,\; b = 1,\; k = 1$

1. **列特征方程并求极点**：

   $$s^2 + s + 1 = 0 \;\Longrightarrow\; s_{1,2} = \frac{-1 \pm \sqrt{1 - 4}}{2} = -\frac{1}{2} \pm j\frac{\sqrt{3}}{2}$$

   这里 $\omega_n = 1$，$\zeta = \frac{1}{2} = 0.5 < 1$，确为**欠阻尼**！实部 $\sigma = -\frac{1}{2}$，有阻尼振荡频率 $\omega_d = \frac{\sqrt{3}}{2}$。
2. **写实数通解并求一阶导数**（利用乘法求导法则 $(uv)' = u'v + uv'$）：

   $$x(t) = e^{-\frac{t}{2}}\!\left(C_1 \cos\frac{\sqrt{3}}{2}t + C_2 \sin\frac{\sqrt{3}}{2}t\right)$$

   $$\dot{x}(t) = -\frac{1}{2}e^{-\frac{t}{2}}\!\left(C_1 \cos\frac{\sqrt{3}}{2}t + C_2 \sin\frac{\sqrt{3}}{2}t\right) + e^{-\frac{t}{2}}\!\left(-\frac{\sqrt{3}}{2}C_1 \sin\frac{\sqrt{3}}{2}t + \frac{\sqrt{3}}{2}C_2 \cos\frac{\sqrt{3}}{2}t\right)$$

3. **代入初始条件 $x(0) = -1,\; \dot{x}(0) = 0$**（注意 $\cos 0 = 1,\; \sin 0 = 0$）：
   - $x(0) = 1 \cdot (C_1 \cdot 1 + C_2 \cdot 0) = C_1 = -1$；
   - $\dot{x}(0) = -\frac{1}{2}C_1 + \frac{\sqrt{3}}{2}C_2 = 0 \implies \frac{\sqrt{3}}{2}C_2 = \frac{1}{2}(-1) \implies C_2 = -\frac{1}{\sqrt{3}} = -\frac{\sqrt{3}}{3}$。
4. **合并成余弦幅相形式 $R\,e^{-\frac{t}{2}}\cos(\omega_d t + \varphi)$**：
   令 $C_1 = R\cos\varphi$ 且 $C_2 = -R\sin\varphi$（因为 $\cos(\omega_d t + \varphi) = \cos\varphi\cos\omega_d t - \sin\varphi\sin\omega_d t$）：
   - 幅值：

     $$R = \sqrt{C_1^2 + C_2^2} = \sqrt{(-1)^2 + \left(-\frac{1}{\sqrt{3}}\right)^2} = \sqrt{1 + \frac{1}{3}} = \frac{2}{\sqrt{3}} = \frac{2\sqrt{3}}{3}$$

   - 相位角 $\varphi$：

     $$\cos\varphi = \frac{C_1}{R} = \frac{-1}{2/\sqrt{3}} = -\frac{\sqrt{3}}{2}, \qquad \sin\varphi = -\frac{C_2}{R} = \frac{1/\sqrt{3}}{2/\sqrt{3}} = +\frac{1}{2}$$

     余弦为 $-\frac{\sqrt{3}}{2}$ 且正弦为 $+\frac{1}{2}$ 的角在第二象限，唯一解为 $\varphi = 150^\circ$（即 $\frac{5\pi}{6}\text{ rad}$）！
5. **最终结果与检验**：

   $$\boxed{x(t) = \frac{2\sqrt{3}}{3}\,e^{-\frac{t}{2}}\cos\!\left(\frac{\sqrt{3}}{2}t + 150^\circ\right) \qquad (t \ge 0)}$$

   - 验算 $x(0)$：$\frac{2\sqrt{3}}{3}\cos 150^\circ = \frac{2\sqrt{3}}{3}\cdot\left(-\frac{\sqrt{3}}{2}\right) = -1$ ✅；
   - 验算 $\dot{x}(0)$：$\frac{2\sqrt{3}}{3}\left[-\frac{1}{2}\cos 150^\circ - \frac{\sqrt{3}}{2}\sin 150^\circ\right] = \frac{2\sqrt{3}}{3}\left[\frac{\sqrt{3}}{4} - \frac{\sqrt{3}}{4}\right] = 0$ ✅！

> [!warning] ⚠️ 课件勘误 #1（Part 1 第 22 页）
> 原课件第 22 页将例题 2 印成了 $x(t) = \frac{2\sqrt{3}}{3}e^{-\frac{t}{2}}\cos\left(\frac{\sqrt{3}}{2}t + \mathbf{120^\circ}\right)$。
> 如果把 $t=0$ 代入原课件的 $120^\circ$，会算出 $x(0) = \frac{2\sqrt{3}}{3}\cos 120^\circ = \frac{2\sqrt{3}}{3}\cdot(-\frac{1}{2}) = -\frac{\sqrt{3}}{3} \approx -0.577 \neq -1$，违背了初值条件！正确的相角一定是 **$150^\circ$**（考试手算完务必代回 $t=0$ 验算初位置与初速度，这是最稳的防翻车技巧）。

---

#### 例题 3（临界阻尼 Critically Damped）：$m = 1,\; b = 4,\; k = 4$

1. **列特征方程并求极点**：

   $$s^2 + 4s + 4 = 0 \;\Longrightarrow\; (s + 2)^2 = 0 \;\Longrightarrow\; s_1 = s_2 = -2$$

   判别式 $b^2 = 16 = 4mk$（$\zeta = 1, \omega_n = 2$），确为**临界阻尼**（负实重根）。
2. **写重根通解并求一阶导数**：

   $$x(t) = (C_1 + C_2 t)e^{-2t}$$

   $$\dot{x}(t) = C_2 e^{-2t} - 2(C_1 + C_2 t)e^{-2t}$$

3. **代入初始条件 $x(0) = -1,\; \dot{x}(0) = 0$**：
   - $x(0) = C_1 = -1$；
   - $\dot{x}(0) = C_2 - 2C_1 = 0 \implies C_2 = 2C_1 = -2$。
4. **最终结果与检验**：

   $$\boxed{x(t) = (-1 - 2t)e^{-2t} \qquad (t \ge 0)}$$
   - 验算：$x(0) = -1$ ✅；$\dot{x}(0) = -2 - 2(-1) = 0$ ✅；
   - **是否超调检查**：因为对任意 $t \ge 0$ 都有 $-1-2t < 0$ 且 $e^{-2t} > 0$，所以 $x(t)$ 永远小于 $0$，从下方单调贴近 $0$ 而绝不越过零线——这就是临界阻尼“无超调”的数学铁证！

---

## 4. 闭合反馈回路：PD 控制 = 给系统装上“虚拟弹簧 + 虚拟阻尼器”

刚才第 3 节的木块只能靠自己天生的 $m, b, k$ 听天由命地晃动（**开环行为**）。如果它本身阻尼太小晃个不停，或者弹簧太软慢得像蜗牛，难道只能拆开机器换物理弹簧、灌润滑油吗？

**不需要！给它装上传感器和电机，用代码就能凭空“造出”弹簧和阻尼器！**

### 4.1 引入传感器与执行器

现在我们用位置传感器实时测出木块的位置 $x$（并对 $x$ 微分或用测速机测出速度 $\dot{x}$），用一个电机/执行器对木块施加可控外力 $f$（对应 Part 1 p.23）：

$$m\ddot{x} + b\dot{x} + kx = f$$

### 4.2 PD 控制律的“魔法变形”

> [!tip] 💡 生活化直觉：用手扶住晃动的秋千
> - **比例项（Proportional, $-k_p x$）**：秋千偏离中心越远，你往回拉的力就越大——这不就是一根**虚拟弹簧**吗？
> - **微分项（Derivative, $-k_v \dot{x}$）**：秋千冲回中心的速度越快，你提前迎面顶住它刹车的力就越大——这不就是一个**虚拟减震器/阻尼器**吗？

于是提出最经典的**比例-微分控制律（PD Control Law, Proportional-Derivative）**（注：课件 Part 1 p.24 中速度反馈增益记为 $k_v$，红字总结及 Part 2 中也记为 $k_d$，**$k_v$ 与 $k_d$ 是完全同一个微分增益**）：

$$f = -k_p x - k_v \dot{x}$$

把它代入物理动力学方程 $m\ddot{x} + b\dot{x} + kx = f$，把右边的项全部移到左边合并同类项：

$$m\ddot{x} + b\dot{x} + kx = -k_p x - k_v \dot{x}$$

$$\boxed{m\ddot{x} + (b + k_v)\dot{x} + (k + k_p)x = 0}$$

看看上面这个方程，惊不惊喜？！它长得和第 3 节的自由弹簧-阻尼系统**一模一样**，只不过物理参数被我们的代码凭空篡改了：

$$b_{\text{有效}} = b + k_v, \qquad k_{\text{有效}} = k + k_p$$

对应的闭环控制框图（复现 Part 1 p.25）：

```mermaid
flowchart LR
    subgraph Ctrl["控制器部分 Controller"]
        Sum(("Σ"))
        Kp["比例增益 k_p"]
        Kv["微分增益 k_v"]
        Kp -- "负反馈 (-)" --> Sum
        Kv -- "负反馈 (-)" --> Sum
    end

    Sum -- "控制力 f" --> Plant["物理系统 System (m, b, k)"]
    Plant -- "测量位置 x" --> Kp
    Plant -- "测量速度 ẋ" --> Kv
```

### 4.3 物理意义与“反向配置极点”公式

闭环系统的自然频率和阻尼比变成了：

$$\omega_n = \sqrt{\frac{k + k_p}{m}}, \qquad \zeta = \frac{b + k_v}{2\sqrt{m(k + k_p)}}$$

| 调参动作 | 物理等效作用 | 对闭环响应的影响 |
|---|---|---|
| 调大 $k_p \uparrow$ | 换了一根更硬的**虚拟弹簧** | $\omega_n \uparrow$，响应变快、刚度变大；但若不同步加 $k_v$，$\zeta$ 会变小导致**剧烈超调振荡** |
| 调大 $k_v$（或 $k_d$）$\uparrow$ | 换了更粘稠的**虚拟阻尼器** | $\zeta \uparrow$，相当于提前踩刹车，**压制超调和振荡**；但过大会让系统迟钝，且会**放大传感器噪声** |

**工程反向设计公式（极点配置）**：如果你已经确定了希望系统达到的自然频率 $\omega_n^d$ 和阻尼比 $\zeta^d$（比如临界阻尼 $\zeta^d = 1$），直接反解即可算出代码里该填的增益：

$$k_p = m(\omega_n^d)^2 - k, \qquad k_v = 2\zeta^d \omega_n^d m - b$$

> [!important] 为什么不能只用纯 P 控制（$k_v = 0$）？
> 对于低摩擦的机械臂关节（$b \approx 0$），如果不加微分项 $k_v$，只加大 $k_p$，阻尼比 $\zeta = \frac{b}{2\sqrt{m(k+k_p)}} \approx 0$，极点紧紧贴在虚轴旁边，机械臂会像疯了一样剧烈来回抽搐！所以**微分项 D 是给系统买“阻尼与镇定”的必需品**。

---

## 5. 控制律划分（Control-Law Partitioning）：给所有机器人装上“统一底盘”

### 5.1 为什么直接调 PD 还不够优雅？

回顾第 4 节的反算公式：$k_p = m(\omega_n^d)^2 - k$、$k_v = 2\zeta^d\omega_n^d m - b$。你会发现一个很烦人的问题：**控制器增益和被控对象自身的物理参数 $(m, b, k)$ 搅和在一起了！** 一旦机械臂抓起一个重物（$m$ 变了），或者换了一台不同摩擦的机器，你的 $k_p, k_v$ 就要全部推倒重算；更糟的是，如果系统是非线性的（后面第 8 节的机械臂），直接 PD 根本写不出固定的常数极点！

### 5.2 两步拆解法：$f = \alpha f' + \beta$

课件 Part 1 第 26–27 页给出了一个极其天才的思路——**控制律划分（Control-Law Partitioning）**。我们把给电机的总力 $f$ 拆成两层：

$$f = \alpha f' + \beta$$

- **基于模型的部分（Model-Based Portion，由 $\alpha, \beta$ 负责）**：利用我们已知的物理模型 $(m, b, k)$，专门负责**抵消**机器原本讨厌的物理脾气（惯性、摩擦、弹簧力）；
- **伺服反馈部分（Servo Portion，由 $f'$ 负责）**：专门负责塑造我们想要的闭环响应！

具体怎么选 $\alpha$ 和 $\beta$？对 $m\ddot{x} + b\dot{x} + kx = f$，选取：

$$\alpha = m, \qquad \beta = b\dot{x} + kx$$

代入原动力学方程，见证奇迹发生：

$$m\ddot{x} + \cancel{b\dot{x} + kx} = mf' + \cancel{b\dot{x} + kx} \;\Longrightarrow\; m\ddot{x} = mf' \;\Longrightarrow\; \boxed{\ddot{x} = f'}$$

原本带有各种质量 $m$、摩擦 $b$、弹性 $k$ 的复杂机器，被内环一层层“剥皮”之后，对外暴露出的等效系统居然变成了一个最干净的**单位质量模型（Unit-Mass System / Double Integrator）**：$\ddot{x} = f'$（质量为 $1$、无摩擦、无弹簧的理想滑块）！

对应课件 Part 1 第 27 页的三区划分控制框图：

```mermaid
flowchart LR
    subgraph Servo["外环：伺服部分 (只管误差响应)"]
        direction LR
        Sum1(("Σ"))
        Kp["k_p"]
        Kv["k_v"]
        Kp -- "(-)" --> Sum1
        Kv -- "(-)" --> Sum1
    end

    subgraph Model["内环：基于模型部分 (抵消物理特性)"]
        direction LR
        M["质量放大 α = m"] --> Sum2(("Σ"))
        Beta["物理抵消 β = bẋ + kx"] -- "(+)" --> Sum2
    end

    subgraph Plant["物理被控对象"]
        Sys["System (m, b, k)"]
    end

    Sum1 -- "虚拟力 f'" --> M
    Sum2 -- "真实力 f" --> Sys
    Sys -- "x" --> Beta
    Sys -- "ẋ" --> Beta
    Sys -- "x" --> Kp
    Sys -- "ẋ" --> Kv
```

| 对比维度 | 直接 PD 控制 | 控制律划分（$f = \alpha f' + \beta$） |
|---|---|---|
| 外环看到的系统 | $m\ddot{x} + b\dot{x} + kx = f$（随机器而变） | 永远是 $\ddot{x} = f'$（**全天下所有机器都统一成单位质量**） |
| 外环 PD 设计 | $k_p, k_v$ 依赖 $m, b, k$ | 直接取 $f' = -k_p x - k_v \dot{x} \implies \ddot{x} + k_v \dot{x} + k_p x = 0$，**彻底与物理参数解耦** |
| 更换负载时 | 重新推导并调整所有控制增益 | 只需更新内环的 $\alpha, \beta$，外环伺服代码一行不用改 |

> [!warning] ⚠️ 工程陷阱：模型不准怎么办？
> 控制律划分的强大建立在“我们精确知道 $m, b, k$”的基础上。现实中如果估计质量 $\hat{m} \neq m$ 或摩擦没测准，抵消就不彻底，会残留一个“模型误差力”。这就是为什么后面我们依然需要外环反馈，并在第 7 节引入**积分项 I** 来兜底消除残余误差！

---

## 6. 从定点调节到轨迹跟踪（Regulation → Trajectory Tracking）

### 6.1 定点调节 vs 轨迹跟踪

- **定点调节（Regulation / Set-Point Control）**：只要求木块停在原点 $x = 0$（或者某个固定的静止点）。
- **轨迹跟踪（Trajectory Tracking / Trajectory Following）**：现实中机器人几乎一直在动——比如机械臂沿着一条空间曲线焊缝匀速焊接，要求木块在**每一个时刻 $t$** 都紧咬住一条随时间平滑变化的期望轨迹 $x_d(t)$！

**前提假设（Part 1 p.28）**：
1. 期望轨迹 $x_d(t)$ 足够平滑，其期望速度 $\dot{x}_d(t)$ 和期望加速度 $\ddot{x}_d(t)$ 处处存在；
2. 规划模块在任意时刻 $t$ 都会把 $(x_d, \dot{x}_d, \ddot{x}_d)$ 实时喂给控制器。

### 6.2 轨迹跟踪控制律与误差动力学推导

首先定义**伺服跟踪误差（Servo Tracking Error）**为“期望减实际”：

$$e(t) = x_d(t) - x(t) \;\Longrightarrow\; \dot{e} = \dot{x}_d - \dot{x}, \qquad \ddot{e} = \ddot{x}_d - \ddot{x}$$

我们已经通过控制律划分得到了干净的单位质量系统 $\ddot{x} = f'$。现在如何设计 $f'$？课件给出黄金公式：

$$\boxed{f' = \ddot{x}_d + k_v \dot{e} + k_p e}$$

**一步不跳验证误差方程**：
将 $\ddot{x} = f'$ 代入 $\ddot{e} = \ddot{x}_d - \ddot{x}$：

$$\ddot{e} = \ddot{x}_d - \left(\ddot{x}_d + k_v \dot{e} + k_p e\right) = -k_v \dot{e} - k_p e$$

移项得：

$$\boxed{\ddot{e} + k_v \dot{e} + k_p e = 0}$$

> [!important] 本讲最精彩的瞬间！
> 看看这个方程 $\ddot{e} + k_v \dot{e} + k_p e = 0$：
> - 右边是干净的 **$0$**（齐次方程，没有任何拖后腿的强迫项）！
> - 方程里**没有任何物理参数 $m, b, k$**！
> - 只要按第 3 节的套路挑选 $k_p = \omega_n^2$、$k_v = 2\zeta\omega_n$（例如想要无超调临界阻尼，只需令 $k_v = 2\sqrt{k_p}$！），无论目标轨迹 $x_d(t)$ 怎么拐弯加速，跟踪误差 $e(t)$ 都会按我们设计的速度精准归零！

复现课件 Part 1 第 29 页的轨迹跟踪完整框图：

```mermaid
flowchart LR
    Xdd["期望加速度 ẍ_d"] -- "(+)" --> SumF(("Σ"))
    Xd["期望位置 x_d"] -- "(+)" --> SumE(("Σ"))
    Xdotd["期望速度 ẋ_d"] -- "(+)" --> SumEd(("Σ"))

    SumE -- "位置误差 e" --> Kp["k_p"] -- "(+)" --> SumF
    SumEd -- "速度误差 ė" --> Kv["k_v"] -- "(+)" --> SumF

    SumF -- "f'" --> M["α = m"] --> SumTau(("Σ"))
    SumTau -- "f" --> Sys["物理系统 System"]
    Sys -- "实际位置 x" --> Beta["β = bẋ + kx"]
    Sys -- "实际速度 ẋ" --> Beta
    Beta -- "(+)" --> SumTau

    Sys -- "x (-)" --> SumE
    Sys -- "ẋ (-)" --> SumEd
```

### 6.3 灵魂拷问：为什么要加前馈加速度项 $\ddot{x}_d$？去掉会怎样？

> [!tip] 💡 生活化直觉：追赶正在加速起步的公交车
> 如果你只盯着“我和公交车当前的距离差 $e$”（纯反馈 PD），等公交车加速跑远了，拉开一大段距离产生足够大的 $e$，你才迈开腿追——那你永远落后它几米！
> 但如果你**提前知道公交车此刻的加速度 $\ddot{x}_d$**，在它踩油门的同一毫秒你也同步输出同等加速度 $\ddot{x}_d$（这就是**前馈控制（Feedforward Control）**），你就能和公交车并驾齐驱，而 PD 反馈只需要用来修补偶尔踩滑的一两厘米微小偏差！

**数学验证**：如果偷懒把 $\ddot{x}_d$ 删掉，只用 $f' = k_v \dot{e} + k_p e$，代入 $\ddot{e} = \ddot{x}_d - f'$ 得到：

$$\ddot{e} + k_v \dot{e} + k_p e = \ddot{x}_d \neq 0$$

假设目标轨迹以恒定加速度 $\ddot{x}_d = a_0$ 加速，稳态时（$\dot{e} = \ddot{e} = 0$）必然留下无法消除的**跟踪滞后稳态误差**：

$$e_{ss} = \frac{a_0}{k_p} \neq 0$$

所以：**前馈（Feedforward, $\ddot{x}_d$）负责干“可预测的脏活累活”，反馈（Feedback, $k_p e + k_v \dot{e}$）负责擦“不可预测的误差屁股”**——这正是所有高性能机器人控制器的标准架构！

---

## 7. 扰动抑制与积分项 I：彻底理解完整的 PID 控制

### 7.1 为什么常数扰动会让 PD 控制永远差一口气？

> [!tip] 💡 生活化直觉：开车在上坡路段靠边停在白线上
> 想象你开着一辆只装了 **PD 控制器** 的自动泊车汽车，要精准停在一个**上坡路段**的白色停止线 $x_d$ 处：
> - 车子受重力沿着斜坡往下溜，相当于存在一个**持续不变的外部阻力 $f_{\text{dist}}$**；
> - 如果车子真的精准停在白线上（$e = 0$，且静止 $\dot{e} = 0$），PD 控制器算出的油门力 $k_p \cdot 0 + k_v \cdot 0 = 0$！车子没油门，马上会被重力拉着往后溜！
> - 直到车子溜到白线后方一段距离 $e_{ss} > 0$，此时比例项产生的油门力 $k_p e_{ss}$ 刚好抵消下坡重力 $f_{\text{dist}}$，车子才不再溜了——但代价是**它永远停在白线后面，死活够不着目标！** 这就是著名的**稳态误差（Steady-State Error / Proportional Droop）**。

**严格数学推导（对应课件 Part 1 第 30 页）**：
假设系统在控制力之外，还受到一个未知的恒定外界扰动力（例如风阻、线缆拖拽力、未建模的恒定重力偏置）。在单位质量模型（即把外界扰动按质量归一化，设外部阻力 $f_{\text{dist}}$ 阻碍运动）下，系统方程为：

$$\ddot{x} = f' - f_{\text{dist}}$$

> [!note] 关于符号与质量 $m$ 的细心核对（Part 1 p.30 框图 vs 公式）
> 在课件 p.30 框图中，$f_{\text{dist}}$ 画在 $\Sigma$ 节点进入 `System` 之前，若原力未除以 $m$，则 $\ddot{x} = f' \pm \frac{f_{\text{dist}}}{m}$；课件在下方直接取单位质量归一化且按阻力方向记作 $\ddot{e} + k_v\dot{e} + k_p e = f_{\text{dist}}$（若扰动与驱动力同向则为 $-f_{\text{dist}}$）。**正负号只取决于扰动方向与误差定义（$x_d-x$ 还是 $x-x_d$），核心物理结论完全一致**：稳态误差的大小与扰动成正比、与 $k_p$ 成反比！

将 PD 跟踪律 $f' = \ddot{x}_d + k_v \dot{e} + k_p e$ 代入 $\ddot{e} = \ddot{x}_d - \ddot{x} = \ddot{x}_d - f' + f_{\text{dist}}$，得到：

$$\ddot{e} + k_v \dot{e} + k_p e = f_{\text{dist}}$$

当系统进入**稳态（Steady-State）**时，误差不再变化，即 $\dot{e} = 0,\; \ddot{e} = 0$，代入上式立得：

$$k_p e_{ss} = f_{\text{dist}} \;\Longrightarrow\; \boxed{e_{ss} = \frac{f_{\text{dist}}}{k_p}} \quad \left(\text{一般形式：}\lvert e_{ss} \rvert = \frac{\lvert f_{\text{dist}} \rvert}{k_p}\right)$$

想要靠 PD 缩小稳态误差，唯一办法是拼命把 $k_p$ 调到无穷大——但这在物理上不可能（电机饱和、系统剧烈振荡、放大传感器噪声）。

---

### 7.2 加入积分项 $k_i \int e\,dt$：为什么它能把稳态误差彻底清零？

> [!tip] 💡 回到上坡停车比喻：积分项 I = “记仇的油门补偿器”
> 现在给汽车加上**积分项（Integral Term, $k_i \int e\,dt$）**。它会**把过去每一秒的误差全都累加记在小本本上**：
> - 只要车子还停在白线后面哪怕 1 厘米（$e > 0$），随着时间一秒秒过去，积分 $\int e\,dt$ 就会越滚越大，油门也就越踩越深，硬把车子往白线上顶！
> - 直到车子终于精准停在白线上（$e = 0$），误差不再增加，积分项的数值就定格在恰好等于“克服上坡重力所需的油门值”上，牢牢托住车身不动！
> - **结论：积分项本质上是一个“自动估算恒定外力并抵消它”的记忆器！**

**严格数学证明（对应课件 Part 1 第 31 页）**：
在控制律中加入误差的时间积分项，就得到了完整的轨迹跟踪 PID 控制律：

$$\boxed{f' = \ddot{x}_d + k_v \dot{e} + k_p e + k_i \int e\,dt}$$

代入单位质量扰动方程，误差方程变为含积分的微积分方程：

$$\ddot{e} + k_v \dot{e} + k_p e + k_i \int e\,dt = f_{\text{dist}}$$

**神来之笔——对等式两边同时关于时间 $t$ 求一次导数**（微积分基本定理：$\frac{d}{dt}\int e\,dt = e$）：

$$\dddot{e} + k_v \ddot{e} + k_p \dot{e} + k_i e = \dot{f}_{\text{dist}}$$

因为 $f_{\text{dist}}$ 是一个**常值扰动**，常数的导数为 $\mathbf{0}$（$\dot{f}_{\text{dist}} = 0$）！于是方程奇迹般地又变回了一个右边为 $0$ 的**三阶齐次线性微分方程**：

$$\boxed{\dddot{e} + k_v \ddot{e} + k_p \dot{e} + k_i e = 0}$$

只要恰当选择 $k_v, k_p, k_i$ 让这个三阶系统稳定，在稳态时（$\dot{e} = \ddot{e} = \dddot{e} = 0$），方程给出 $k_i e_{ss} = 0$。因为 $k_i > 0$，必然有：

$$\boxed{e_{ss} = 0}$$

稳态误差从“只能尽量缩小”变成了**数学意义上的绝对零**！

> [!warning] ⚠️ 零基础必知避坑：积分增益 $k_i$ 不是越大越好！（劳斯-赫尔维茨稳定判据）
> 加入了积分项后，系统从二阶升到了三阶，特征方程为 $s^3 + k_v s^2 + k_p s + k_i = 0$。
> 并非只要 $k_v, k_p, k_i > 0$ 系统就一定稳定！根据控制理论的**劳斯-赫尔维茨判据（Routh–Hurwitz Stability Criterion）**，三阶系统所有极点都在复平面左半边的充要条件是：
>
> $$k_v > 0, \qquad k_p > 0, \qquad k_i > 0, \qquad \text{且必须满足 } \mathbf{k_v k_p > k_i}$$
>
> 如果把 $k_i$ 调得太大超过了 $k_v k_p$，系统会直接**发散振荡失控**！此外，实际工程中如果执行器卡死，误差一直积累会导致积分值爆表，称为**积分饱和（Integral Wind-up）**，必须加抗饱和限幅（Anti-Windup）。

---

### 7.3 完整 PID 控制的“现在-过去-未来”哲学与工程调参

把最通用的 **PID 控制器（Proportional-Integral-Derivative Controller）** 写成标准形式（课件 Part 1 p.32 & Part 2 p.4）：

$$\boxed{u(t) = k_p e(t) + k_i \int_0^t e(\tau)\,d\tau + k_d \dot{e}(t)}$$

```mermaid
flowchart LR
    Ref["目标值 r(t)"] --> Sum1(("⊕"))
    Sum1 -- "误差 e(t)" --> P["P 比例项: k_p · e (看现在)"]
    Sum1 -- "误差 e(t)" --> I["I 积分项: k_i · ∫e dt (看过去)"]
    Sum1 -- "误差 e(t)" --> D["D 微分项: k_d · de/dt (看未来)"]
    P --> Sum2(("Σ"))
    I --> Sum2
    D --> Sum2
    Sum2 -- "控制输出 u(t)" --> Plant["被控对象 Plant"]
    Plant -- "实际输出 y(t)" --> FB["传感器测量"]
    FB -- "负反馈 (-)" --> Sum1
```

课件 Part 2 第 4 页用极具哲理的三个时间词总结了 PID：
- **$k_p$（比例增益，Current / 现在）**：看**当前**差多远，立刻给对应大小的力；
- **$k_i$（积分增益，Past / 过去）**：看**过去**攒了多少历史欠账，专门消灭死活消不掉的稳态偏差；
- **$k_d$（微分增益，Future / 未来）**：看误差此刻的变化速度（预测**未来**下一秒是不是要冲过头了），提前踩刹车抑制超调。

> [!tip] 🎬 课件推荐的 3 个极佳工程可视化案例（补全 Part 2 第 7–9 页）
> 季教授在 Part 2 课件中精心挑选了 3 个经典实战视频，强烈建议结合本笔记观看建立手感：
> 1. **两轮自平衡小车（Balancing Robot）**：视频演示了经过 30 多次反复试错调参（最终 $P = 30,\; I = 0.61,\; D = 9$）让倒立摆小车稳稳站立的过程 — [YouTube 视频](https://www.youtube.com/watch?v=Gpm-TI21x9s)
> 2. **PID 参数作用动态曲线演示**：直观动画展示单独调节 $K_p, K_i, K_d$ 时阶跃响应曲线怎么变形 — [Bilibili 视频 BV15G4y157MC](https://www.bilibili.com/video/BV15G4y157MC)
> 3. **FPV 无人机 PID 模拟器深度教程**：以 100g 四旋翼无人机悬停与阶跃跟踪为例，形象展示重力（稳态误差源）、空气阻力（微分项方向与运动方向相反）和完整调参思路 — [Bilibili 视频 BV1zM4y157pk](https://www.bilibili.com/video/BV1zM4y157pk)

#### 为什么光靠 PID 搞不定高速高精度工业机械臂？
PID 最大的优点是**无模型（Model-Free）**（不懂物理也能调），但这也是它的死穴：
1. **无视多关节耦合**：机械臂大臂一甩，会产生巨大的离心力和科氏力狠狠拽动小臂，如果两个关节各跑各的独立 PID，就会互相打架；
2. **非线性导致参数处处不同**：机械臂伸直时转动惯量很大、收拢时转动惯量很小，伸直时调好的 PID 参数，手臂一收拢就开始剧烈抖动！

这就自然引出了本讲最高潮的压轴技术——**基于模型的计算力矩控制**！

---

## 8. 综合实战：二连杆机械臂与计算力矩控制（Computed-Torque Control）

### 8.1 回顾二连杆机械臂动力学（衔接 [Lecture 7](/posts/air5023/07-dynamics/)）

考虑课件 Part 2 第 11–14 页的**平面二连杆机械臂（Two-Link Planar Manipulator）**：
- 两根连杆长度分别为 $l_1, l_2$，质量 $m_1, m_2$ 简化为集中在各自连杆远端的质点；
- 关节角 $\theta_1$ 相对水平地面度量，$\theta_2$ 相对连杆 1 延长线度量，关节电机驱动力矩为 $\tau_1, \tau_2$；
- 简记 $c_1 = \cos\theta_1,\; c_2 = \cos\theta_2,\; s_2 = \sin\theta_2,\; c_{12} = \cos(\theta_1+\theta_2)$。

由 [Lecture 7](/posts/air5023/07-dynamics/) 的**拉格朗日方程（Lagrangian Equations）** $\tau_i = \frac{d}{dt}\frac{\partial \mathcal{L}}{\partial \dot{\theta}_i} - \frac{\partial \mathcal{L}}{\partial \theta_i}$，我们已经推导出完整的展开式：

$$
\begin{aligned}
\tau_1 &= m_2 l_2^2(\ddot{\theta}_1 + \ddot{\theta}_2) + m_2 l_1 l_2 c_2(2\ddot{\theta}_1 + \ddot{\theta}_2) + (m_1 + m_2)l_1^2 \ddot{\theta}_1 \\
&\quad - m_2 l_1 l_2 s_2 \dot{\theta}_2^2 - 2m_2 l_1 l_2 s_2 \dot{\theta}_1\dot{\theta}_2 + m_2 l_2 g c_{12} + (m_1 + m_2)l_1 g c_1
\end{aligned}
$$

$$\tau_2 = m_2 l_1 l_2 c_2 \ddot{\theta}_1 + m_2 l_1 l_2 s_2 \dot{\theta}_1^2 + m_2 l_2 g c_{12} + m_2 l_2^2(\ddot{\theta}_1 + \ddot{\theta}_2)$$

这一大坨公式看着就头皮发麻！但如果我们把关节角打包成向量 $q = [\theta_1, \theta_2]^\top$，力矩打包成 $\tau = [\tau_1, \tau_2]^\top$，按 $\ddot{q}$、$\dot{q}$ 平方项、重力 $g$ 归类，就能整理成机器人学最经典的**矩阵动力学方程**：

$$\boxed{\tau = M(q)\ddot{q} + V(q,\dot{q}) + G(q)}$$

其中隐藏在矩阵里的细节（$n = 2$）为：

$$M(q) = \begin{bmatrix} l_2^2 m_2 + 2l_1 l_2 m_2 c_2 + l_1^2(m_1 + m_2) & l_2^2 m_2 + l_1 l_2 m_2 c_2 \\[6pt] l_2^2 m_2 + l_1 l_2 m_2 c_2 & l_2^2 m_2 \end{bmatrix}$$

$$V(q,\dot{q}) = \begin{bmatrix} -m_2 l_1 l_2 s_2 \dot{\theta}_2^2 - 2m_2 l_1 l_2 s_2 \dot{\theta}_1 \dot{\theta}_2 \\[6pt] m_2 l_1 l_2 s_2 \dot{\theta}_1^2 \end{bmatrix}, \qquad G(q) = \begin{bmatrix} m_2 l_2 g c_{12} + (m_1 + m_2)l_1 g c_1 \\[6pt] m_2 l_2 g c_{12} \end{bmatrix}$$

| 矩阵/向量项 | 维度（$n$ 关节） | 中文名称 | 物理意义与依赖关系 |
|---|---|---|---|
| $M(q)$ | $n \times n$ 矩阵 | **质量矩阵 / 惯性矩阵（Mass / Inertia Matrix）** | 随姿态 $q$ 变化的等效转动惯量；非对角项体现关节间的加速度耦合 |
| $V(q,\dot{q})$ | $n \times 1$ 向量 | **离心力与科氏力项（Centrifugal & Coriolis Vector）** | 速度的二次项；低速时几乎为 $0$，高速甩臂时威力巨大 |
| $G(q)$ | $n \times 1$ 向量 | **重力项（Gravity Vector）** | 仅取决于姿态 $q$；机械臂悬停不掉下来全靠抵消它 |

> [!warning] ⚠️ 课件勘误 #2（Part 2 第 13 页）
> 原课件第 13 页写的是 “$G(q)$: an $n \times n$ vector of gravity terms”。这明显是一处排版笔误——重力项 $G(q)$ 与力矩 $\tau$、速度项 $V(q,\dot{q})$ 同维度，是 **$n \times 1$ 列向量**（见第 14 页显式写出的 $2 \times 1$ 列向量）。

---

### 8.2 质量矩阵 $M(q)$ 的黄金性质：为什么它永远可逆？

> [!info]- 🔧 前置知识速补：什么是“对称正定矩阵”？为什么正定就一定可逆？
> 1. **对称（Symmetric）**：$M(q)^\top = M(q)$，观察上面 $2\times 2$ 矩阵的右上角和左下角，长得一模一样！
> 2. **正定（Positive Definite，记作 $M(q) \succ 0$）**：对于任何非零速度向量 $\dot{q} \neq \mathbf{0}$，二次型 $\dot{q}^\top M(q)\dot{q}$ 永远严格大于 $0$！为什么？因为系统的总动能就是：
>
>    $$E_k = \frac{1}{2}\dot{q}^\top M(q)\dot{q}$$
>
>    只要机械臂在动（$\dot{q} \neq \mathbf{0}$），动能物理上必然严格大于 $0$！
> 3. **为什么正定必然可逆？**：正定矩阵的所有特征值都严格大于 $0$，因此行列式 $\det M(q) = \prod \lambda_i > 0$（绝不会等于 $0$）！对这个 2R 臂可直接算出 $\det M(q) = m_2 l_1^2 l_2^2(m_1 + m_2\sin^2\theta_2) > 0$ 对任何 $\theta_2$ 恒成立！
>
> **工程意义重大**：正因为 $M(q)$ 永远可逆，我们才敢在仿真里算正向动力学 $\ddot{q} = M^{-1}(\tau - V - G)$，更敢在下面的控制律里放心地消去 $M(q)$，**绝不会遇到除以零的灾难**！

---

### 8.3 引入真实摩擦与计算力矩控制（Computed-Torque Control）

现实机械臂关节里还有不可忽视的摩擦力 $\tau_{\text{friction}} = F(\theta, \dot{\theta})$（例如粘性摩擦 + 库仑干摩擦），于是更真实的动力学方程为（Part 2 p.15）：

$$\tau = M(\theta)\ddot{\theta} + V(\theta,\dot{\theta}) + G(\theta) + F(\theta,\dot{\theta})$$

现在，请把第 5 节单滑块的**控制律划分**思想原封不动搬到多关节非线性机械臂上！令电机输出力矩为：

$$\boxed{\tau = \alpha \tau' + \beta}$$

选取模型补偿部分为：

$$\boxed{\alpha = M(\theta), \qquad \beta = V(\theta,\dot{\theta}) + G(\theta) + F(\theta,\dot{\theta})}$$

**一步不跳见证“非线性彻底消失”的奇迹**：
将 $\tau = M(\theta)\tau' + V + G + F$ 代入机械臂动力学方程：

$$M(\theta)\ddot{\theta} + \cancel{V(\theta,\dot{\theta}) + G(\theta) + F(\theta,\dot{\theta})} = M(\theta)\tau' + \cancel{V(\theta,\dot{\theta}) + G(\theta) + F(\theta,\dot{\theta})}$$

$$M(\theta)\ddot{\theta} = M(\theta)\tau'$$

因为 $M(\theta)$ **对称正定、永远可逆**，两边同时左乘 $M(\theta)^{-1}$：

$$\boxed{\ddot{\theta} = \tau'}$$

这就是机器人控制领域的皇冠明珠——**计算力矩控制（Computed-Torque Control）**，在非线性控制理论中也叫**反馈线性化（Feedback Linearization）**或**逆动力学控制（Inverse Dynamics Control）**！
> **大白话解释**：你不是嫌机械臂又沉、又有重力下坠、又有摩擦、甩起来大臂还拽小臂吗？我先实时测出你此刻的角度 $\theta$ 和角速度 $\dot{\theta}$，用电脑一毫秒算一次你此刻受了多少重力 $G$、多少科氏力 $V$、多少摩擦 $F$，**提前让电机额外多出一份力把它们全顶回去！** 再乘以你此刻的惯量矩阵 $M(\theta)$！抵消完之后，这个张牙舞爪的非线性多连杆怪物，在外环控制器眼里居然变成了一排互不干扰、质量为 $1$ 的标准滑块 $\ddot{\theta} = \tau'$！

---

### 8.4 外环对角 PD 实现关节彻底解耦 + 完整双环框图

现在针对单位质量向量系统 $\ddot{q} = \tau'$（课件中 $q$ 与 $\theta$ 混用表示关节角向量），定义误差向量 $E = q_d - q = [e_1, e_2]^\top$，设计外环伺服控制律（Part 2 p.17）：

$$\boxed{\tau' = \ddot{q}_d + K_v \dot{E} + K_p E}$$

其中 $K_v$ 和 $K_p$ 都是**对角矩阵（Diagonal Matrices）**：

$$K_v = \begin{bmatrix} k_{v1} & 0 \\ 0 & k_{v2} \end{bmatrix}, \qquad K_p = \begin{bmatrix} k_{p1} & 0 \\ 0 & k_{p2} \end{bmatrix}$$

代入 $\ddot{E} = \ddot{q}_d - \ddot{q} = \ddot{q}_d - \tau'$，得到闭环误差方程：

$$\boxed{\ddot{E} + K_v \dot{E} + K_p E = \mathbf{0}}$$

因为 $K_v, K_p$ 是对角阵，展开到每一个关节后，它们**完全彻底地解耦（Decoupled）**了：

$$\begin{cases} \ddot{e}_1 + k_{v1}\dot{e}_1 + k_{p1}e_1 = 0 \\ \ddot{e}_2 + k_{v2}\dot{e}_2 + k_{p2}e_2 = 0 \end{cases}$$

> [!warning] ⚠️ 课件勘误 #3（Part 2 第 17 页）
> 原课件第 17 页最下方两行把展开式印成了：
> $\ddot{e}_1 + k_{v1}\dot{e} + k_{k1}e = 0$ 和 $\ddot{e}_2 + k_{v2}\dot{e} + k_{k2}e = 0$。
> 这里有两处笔误：一是比例增益应为 $k_{p1}, k_{p2}$（而非 $k_{k1}, k_{k2}$）；二是后面两项的误差变量漏写了关节下标，应分别为 $\dot{e}_1, e_1$ 和 $\dot{e}_2, e_2$！正是因为下标各自独立，才体现了关节解耦！

复现课件 Part 2 第 16 页的**基于模型的机械臂控制双环框图**（注意虚线代表当前姿态 $\theta, \dot{\theta}$ 实时改变内环矩阵 $M, V, G, F$ 的数值）：

```mermaid
flowchart LR
    Thdd["期望加速度 θ̈_d"] -- "(+)" --> SumT(("Σ"))
    Thd["期望角度 θ_d"] -- "(+)" --> SumE(("Σ"))
    Thdotd["期望角速度 θ̇_d"] -- "(+)" --> SumEd(("Σ"))

    SumE -- "误差向量 E" --> Kp["对角阵 K_p"] -- "(+)" --> SumT
    SumEd -- "速度误差 Ė" --> Kv["对角阵 K_v"] -- "(+)" --> SumT

    SumT -- "虚拟力矩 τ'" --> M["质量矩阵 M(θ)"] -- "(+)" --> SumOut(("Σ"))
    Beta["非线性补偿 V(θ,θ̇)+G(θ)+F(θ,θ̇)"] -- "(+)" --> SumOut
    SumOut -- "真实关节力矩 τ" --> Arm["机械臂本体 Arm"]

    Arm -- "编码器测得 θ" --> SumE
    Arm -- "测得 θ̇" --> SumEd
    Arm -. "实时更新 θ" .-> M
    Arm -. "实时更新 θ, θ̇" .-> Beta
```

> [!tip] 双环架构的工程实战意义
> - **内环（模型补偿环）**：处理非线性、重力、耦合，以极高频率在力矩层工作；
> - **外环（反馈误差环）**：因为真实世界中 $\hat{M}, \hat{V}, \hat{G}, \hat{F}$ 难免存在估计误差（尤其是摩擦力 $F$ 最难测准），外环的 $K_p, K_v$（必要时再加 $K_i \int E\,dt$）负责把剩余的建模残差统统压成零！

---

## 9. 终极追问：凭什么保证系统一定稳定？（李雅普诺夫稳定性证明）

前面对于线性系统，我们可以解特征方程、看极点在不在复平面左半边来判断稳不稳定。**但是，面对非线性的复杂机器人系统，根本不存在“特征方程”和“极点”，解也解不出来，那你怎么向甲方证明你的控制器绝对不会发散炸机呢？**

俄国数学大师**亚历山大·李雅普诺夫（Aleksandr Lyapunov）**在 1892 年给出了一个惊为天人的思路：**别费劲解微分方程了，直接看系统的“能量”是不是一直在往下掉！**

### 9.1 生活化直觉：碗底的小球

> [!tip] 💡 生活化直觉：往陶瓷碗里扔一颗弹珠
> 把一颗弹珠放在碗壁的任意高度、甚至随便给它一个初速度推一把：
> 1. 弹珠的**总机械能（动能 + 重力势能）永远是非负的**（$E \ge 0$），而且**只有在碗底正中央静止不动时，能量才等于 $0$**；
> 2. 只要弹珠还在滚（速度 $\neq 0$），碗壁摩擦和空气阻力就在不断把它宝贵的机械能变成热量散失出去，所以**总能量随时间的变化率永远小于等于零**（$\dot{E} \le 0$）；
> 3. 能量像漏水的桶一样只出不进，又不可能漏成负数——它最终唯一的归宿，就是**乖乖停在能量最低的碗底！**
>
> **全程你不需要算出弹珠具体走了哪条螺旋轨迹（不用解 ODE），就已经 100% 证明了它绝对稳定！**

---

### 9.2 零基础手推：用能量法证明二阶系统稳定（对应 Part 2 第 19–21 页）

我们回到开环二阶弹簧-阻尼系统：

$$m\ddot{x} + b\dot{x} + kx = 0 \qquad (m > 0,\; b > 0,\; k > 0)$$

**第一步：构造系统总能量函数 $E(x, \dot{x})$（这就是李雅普诺夫函数）**
系统的总机械能 = 质量块的动能 + 弹簧的弹性势能：

$$E = \underbrace{\frac{1}{2}m\dot{x}^2}_{\text{动能 } \ge 0} + \underbrace{\frac{1}{2}kx^2}_{\text{势能 } \ge 0}$$

显然，对任何状态 $(x, \dot{x})$ 都有 **$E \ge 0$**，且 $E = 0 \iff x = 0 \text{ 且 } \dot{x} = 0$（正定函数）。

**第二步：计算总能量随时间的变化率 $\dot{E}$**
利用复合函数求导法则（链式法则：$\frac{d}{dt}(u^2) = 2u\dot{u}$）：

$$\dot{E} = \frac{1}{2}m \cdot (2\dot{x}\ddot{x}) + \frac{1}{2}k \cdot (2x\dot{x}) = m\dot{x}\ddot{x} + kx\dot{x} = \dot{x}\left(m\ddot{x} + kx\right)$$

**第三步：代入系统动力学方程**
由原方程 $m\ddot{x} + b\dot{x} + kx = 0$ 移项得 $m\ddot{x} + kx = -b\dot{x}$，代入上式：

$$\dot{E} = \dot{x}(-b\dot{x}) = \boxed{-b\dot{x}^2 \le 0}$$

因为物理阻尼系数 $b > 0$ 且平方项 $\dot{x}^2 \ge 0$，所以**能量导数永远小于等于零（$\dot{E} \le 0$）**！

**第四步：从“能量不增”严谨推到“最终必然停在 $x = 0$”**
细心的同学可能会挑刺：“等一下！$\dot{E} = -b\dot{x}^2 \le 0$ 只是**负半定**，当速度 $\dot{x} = 0$ 时 $\dot{E} = 0$，能量就不漏了！万一木块停在 $x = 5$、速度 $\dot{x} = 0$ 的地方卡住不回原点呢？”

好问题！我们只需反证一下（这正是大名鼎鼎的**拉萨尔不变性原理（LaSalle's Invariance Principle）**的精髓）：
- 假设木块想永远赖在 $\dot{E} = 0$（即速度 $\dot{x} \equiv 0$）的状态不走；
- 既然速度恒为 $0$，那么加速度也必须恒为 $0$（$\ddot{x} \equiv 0$）；
- 把 $\dot{x} = 0,\; \ddot{x} = 0$ 代回原动力学方程 $m\ddot{x} + b\dot{x} + kx = 0$，立刻得到：

  $$kx = 0 \;\Longrightarrow\; x = 0$$

- 换句话说，如果你在 $x = 5$ 处速度瞬间降到 $0$（到达振荡最高点），此时弹簧拉力 $-5k \neq 0$，它产生的加速度立刻把木块拉动起来，$\dot{x}$ 马上又变成非零，能量继续耗散！
- **唯一能真正停得住（最大不变集）的点，只有原点 $(x, \dot{x}) = (0, 0)$！** 因此无论从哪里释放、初能量多大，系统必然彻底耗尽能量，最终稳稳收敛到原点！

---

### 9.3 李雅普诺夫第二方法（直接法）与稳定性概念辨析

> [!important] 定理：李雅普诺夫第二方法（Lyapunov's Second Method / Direct Method）
> 对于任意（线性或非线性）自治系统 $\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x})$（平衡点在 $\mathbf{x} = \mathbf{0}$），只要你能构造出一个像“广义能量”一样的标量函数 $V(\mathbf{x})$（称为**李雅普诺夫函数（Lyapunov Function）**），满足：
> 1. **正定性**：$V(\mathbf{0}) = 0$，且对所有 $\mathbf{x} \neq \mathbf{0}$ 有 $V(\mathbf{x}) > 0$；
> 2. **导数非正**：沿着系统轨迹的导数 $\dot{V}(\mathbf{x}) \le 0$，
>
> 则原点是**李雅普诺夫稳定（Lyapunov Stable）**的（状态永远不会跑飞）。
> 若进一步满足 $\dot{V}(\mathbf{x}) < 0$（严格负定），或者满足拉萨尔不变性条件（除了原点外没有轨迹能永远留在 $\dot{V}=0$ 里），则原点是**渐近稳定（Asymptotically Stable）**的（一定会收敛回原点）！

**为什么这个方法在机器人控制中封神？**
因为把刚才的 3 行推导原封不动推广到 6 自由度非线性机械臂，只需构造 $V = \frac{1}{2}\dot{q}^\top M(q)\dot{q} + \frac{1}{2}e^\top K_p e$，就能严格证明“重力补偿 + PD 控制”对高度非线性的多关节机械臂依然是全局渐近稳定的——**一行微分方程都不用解！**

最后，记住控制理论中容易混淆的 **5 种稳定性词汇**：

| 稳定性类型 | 英文术语 | 通俗含义 | 举例 |
|---|---|---|---|
| **李雅普诺夫稳定** | Lyapunov Stable | 只要出发点离原点近，以后就永远待在原点附近，不会跑飞（但不一定回到原点） | 光滑无摩擦碗里的弹珠（来回永远晃） |
| **临界稳定** | Marginally Stable | 有界振荡、既不发散也不衰减（极点恰好在虚轴上） | 无阻尼弹簧 $\zeta = 0$ |
| **渐近稳定** | Asymptotically Stable | 不仅不跑飞，而且 $t \to \infty$ 时一定会收敛回平衡点 | 有摩擦碗里的弹珠（$\zeta > 0$） |
| **指数稳定** | Exponentially Stable | 渐近稳定的加强版：收敛速度不慢于某条指数衰减曲线 $C e^{-\alpha t}$ | 极点全在左半平面的线性系统 |
| **不稳定** | Unstable | 哪怕离原点只差一根头发丝，最终也会越跑越远 | 倒立在指尖的铅笔、$\zeta < 0$ |

---

## 10. 全讲总结、公式速查、调参避坑与自测

### 10.1 知识地图与前后课程衔接

- **承接上一讲 [Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)**：第 7 讲费尽心血用拉格朗日法推导出的 $\tau = M(q)\ddot{q} + V(q,\dot{q}) + G(q)$，在本讲第 8 节直接化身**计算力矩控制器的内环大脑**；而 $M(q)$ 的对称正定性正是它能够被精确抵消的数学前提！
- **开启下一讲 [Lecture 9 能观性与观测器](/posts/air5023/09-observers/)**：细心的你一定发现了，本讲所有的反馈控制律（PD、PID、计算力矩）都有一个共同的隐含前提——**传感器必须能同时测出位置 $x$ 和速度 $\dot{x}$（或全部状态向量 $\mathbf{x}$）**！可现实中如果机器人只装了位置传感器没装速度计，或者某些内部状态根本没法装传感器直接测量，怎么办？这就引出了下一讲的主题：**能观性（Observability）与状态观测器（State Observers）**——用数学模型“猜”出测不到的状态！

---

### 10.2 核心公式速查表

| 模块 | 核心公式 | 关键物理/数学含义 |
|---|---|---|
| **一阶指数收敛** | $\dot{\mathbf{e}} = -\lambda \mathbf{e} \implies \mathbf{e}(t) = e^{-\lambda t}\mathbf{e}(0)$ | 控制设计的最简模板，时间常数 $1/\lambda$ |
| **视觉伺服控制律** | $\dot{\mathbf{s}} = \mathbf{L}\mathbf{v}_c \implies \mathbf{v}_c = -\lambda \mathbf{L}^+ \mathbf{e}$ | 图像特征误差驱动 6-DOF 相机速度 |
| **标准二阶系统** | $m\ddot{x} + b\dot{x} + kx = 0 \iff \ddot{x} + 2\zeta\omega_n \dot{x} + \omega_n^2 x = 0$ | $\omega_n = \sqrt{k/m}$，$\zeta = \frac{b}{2\sqrt{mk}}$ |
| **特征根（极点）** | $s_{1,2} = -\zeta\omega_n \pm \omega_n\sqrt{\zeta^2 - 1}$ | 全在左半平面 $\iff$ 指数稳定；$\zeta = 1$ 为临界阻尼 |
| **直接 PD 闭环** | $f = -k_p x - k_v \dot{x} \implies m\ddot{x} + (b+k_v)\dot{x} + (k+k_p)x = 0$ | $k_p$ 虚拟弹簧，$k_v$（即 $k_d$）虚拟阻尼器 |
| **控制律划分** | $f = \alpha f' + \beta$（$\alpha = m,\; \beta = b\dot{x}+kx$）$\implies \ddot{x} = f'$ | 把任意线性系统化为单位质量模型 |
| **轨迹跟踪控制** | $f' = \ddot{x}_d + k_v \dot{e} + k_p e \implies \ddot{e} + k_v \dot{e} + k_p e = 0$ | 前馈 $\ddot{x}_d$ 消除加速滞后误差 |
| **扰动与稳态误差** | PD 遇常扰动：$\lvert e_{ss} \rvert = \frac{\lvert f_{\text{dist}} \rvert}{k_p}$；加 $k_i \int e\,dt \implies e_{ss} = 0$ | 积分项消除常值稳态误差；三阶稳定需 $k_v k_p > k_i$ |
| **标准 PID 控制器** | $u = k_p e + k_i \int e\,dt + k_d \dot{e}$ | 现在（P）+ 过去（I）+ 未来（D） |
| **机械臂计算力矩** | $\tau = M(q)(\ddot{q}_d + K_v \dot{E} + K_p E) + V(q,\dot{q}) + G(q) + F(q,\dot{q})$ | $M(q) \succ 0$ 保证精确抵消，对角 $K_p, K_v$ 实现关节解耦 |
| **李雅普诺夫能量** | $E = \frac{1}{2}m\dot{x}^2 + \frac{1}{2}kx^2 \ge 0,\quad \dot{E} = -b\dot{x}^2 \le 0$ | 不解 ODE 直接证稳定（配合拉萨尔原理证渐近稳定） |

---

### 10.3 P / I / D 作用对照与工程调参排障表

| 调节动作 | 上升速度 | 超调量（Overshoot） | 调节时间 | 稳态误差（Steady-State Error） | 稳定性与副作用 |
|---|---|---|---|---|---|
| 增大 $k_p \uparrow$ | 显著加快 | 增大 | 先减后增 | 减小（但不能清零） | 过大引起剧烈振荡 |
| 增大 $k_i \uparrow$ | 略微加快 | 增大 | 变长 | **彻底清零（针对常值扰动）** | 过大（$k_i \ge k_v k_p$）直接失稳，易积分饱和 |
| 增大 $k_d$（$k_v$）$\uparrow$ | 略微变慢 | **显著减小** | 减小（抑制振荡） | 无直接影响 | **急剧放大高频传感器噪声**，导致电机嗡嗡发热 |

**实战排障口诀（看到现象怎么动手调）**：
- 反应慢吞吞、半天到不了目标 → 先调大 **$k_p$**；
- 冲过头了、来回哐当振荡 → 调大 **$k_d$**（加阻尼刹车）或适当减小 **$k_p$**；
- 停稳了但离目标总差一点点（如受重力下垂）→ 加入并慢慢调大 **$k_i$**；
- 电机高频滋滋异响、发热抖动 → 立刻调小 **$k_d$**（或给速度信号加低通滤波）；
- 系统来回慢悠悠大幅漂移 → 调小 **$k_i$** 并加积分限幅（Anti-Windup）。

---

### 10.4 考试与工程常见易错点避坑表（含本讲 3 处课件勘误汇总）

| 常见坑点 / 课件勘误 | 错误直觉 / 误区 | 正确做法与记忆锚点 |
|---|---|---|
| **手解欠阻尼相位算错**（Part 1 p.22 勘误） | 直接按 $\arctan(-C_2/C_1)$ 写 $120^\circ$ 或 $-30^\circ$，忽略象限 | 根据 $\cos\varphi = C_1/R$ 和 $\sin\varphi = -C_2/R$ 的正负确定象限，**必须把 $t=0$ 代回验算 $x(0)$ 和 $\dot{x}(0)$**（例题 2 应为 $150^\circ$） |
| **漏写临界阻尼重根的 $t$** | 遇到 $(s+2)^2 = 0$ 写成 $C_1 e^{-2t} + C_2 e^{-2t}$ | 重根通解必须是 **$(C_1 + C_2 t)e^{st}$**，否则少一个自由度解不出初值 |
| **以为 $k_p, k_i, k_d > 0$ 就一定稳定** | 盲目猛加 $k_i$ 想加快消差 | 三阶 PID 闭环必须满足 **$k_v k_p > k_i$** 才稳定 |
| **轨迹跟踪漏掉前馈项 $\ddot{x}_d$** | 认为 $f' = k_v \dot{e} + k_p e$ 也能零误差跟踪加速轨迹 | 去掉 $\ddot{x}_d$ 会导致误差方程右边冒出 $\ddot{x}_d$，加速时必有拖尾误差 |
| **混淆 $G(q)$ 维度**（Part 2 p.13 勘误） | 记成 $n \times n$ 矩阵 | $M(q)$ 是 $n \times n$ 矩阵，$V(q,\dot{q})$ 和 $G(q)$ 都是 **$n \times 1$ 列向量** |
| **计算力矩展开式下标错乱**（Part 2 p.17 勘误） | 照抄课件 $k_{k1}, k_{k2}$ 和无下标的 $e$ | 正确形式为 $\ddot{e}_1 + k_{v1}\dot{e}_1 + k_{p1}e_1 = 0$ 与 $\ddot{e}_2 + k_{v2}\dot{e}_2 + k_{p2}e_2 = 0$ |
| **以为 $\dot{V} \le 0$ 自动等于渐近稳定** | 看到 $\dot{E} = -b\dot{x}^2 \le 0$ 就直接宣称 $x \to 0$ | $\dot{E} \le 0$ 只保证了李雅普诺夫稳定；必须补一句“$\dot{x}\equiv 0 \implies \ddot{x}\equiv 0 \implies kx=0 \implies x=0$”（拉萨尔原理）才算证完渐近稳定！ |

---

### 10.5 零基础自测思考题（点击展开详细解析）

> [!faq]- 自测题 1：一个质量为 $m = 2\text{ kg}$、阻尼系数 $b = 2\text{ N}\cdot\text{s/m}$、弹簧刚度 $k = 10\text{ N/m}$ 的系统，如果我们要用直接 PD 控制 $f = -k_p x - k_v \dot{x}$ 让闭环系统成为**临界阻尼**且**无阻尼自然频率 $\omega_n^d = 4\text{ rad/s}$**，求 $k_p$ 和 $k_v$ 应该设多大？
> **解析**：
> 1. 闭环动力学方程为 $m\ddot{x} + (b + k_v)\dot{x} + (k + k_p)x = 0$，除以 $m$ 与标准型 $\ddot{x} + 2\zeta^d \omega_n^d \dot{x} + (\omega_n^d)^2 x = 0$ 对比；
> 2. 临界阻尼意味着 $\zeta^d = 1$，已知 $\omega_n^d = 4$；
> 3. 求 $k_p$：
>
>    $$\frac{k + k_p}{m} = (\omega_n^d)^2 \;\Longrightarrow\; 10 + k_p = 2 \times 4^2 = 32 \;\Longrightarrow\; k_p = 22$$
>
> 4. 求 $k_v$：
>
>    $$\frac{b + k_v}{m} = 2\zeta^d \omega_n^d \;\Longrightarrow\; 2 + k_v = 2 \times 1 \times 4 \times 2 = 16 \;\Longrightarrow\; k_v = 14$$
>
> **答案**：$k_p = 22,\; k_v = 14$。

> [!faq]- 自测题 2：在单位质量系统的轨迹跟踪中，使用 $f' = \ddot{x}_d + k_v \dot{e} + k_p e$。如果现在把期望轨迹从静止点改成一条高速旋转的正弦曲线 $x_d(t) = 5\sin(3t)$，在无外扰、模型精确的前提下，跟踪误差 $e(t)$ 会不会跟着正弦晃动而留下稳态误差？为什么？
> **解析**：
> **不会！** 稳态跟踪误差依然精确收敛到 $0$。
> 因为控制律里包含了**前馈加速度项** $\ddot{x}_d(t) = -45\sin(3t)$，代入 $\ddot{e} = \ddot{x}_d - f'$ 后，$\ddot{x}_d$ 被精准抵消，误差动力学方程依然是齐次方程 $\ddot{e} + k_v \dot{e} + k_p e = 0$，与轨迹形状完全无关！只要 $k_p, k_v > 0$，$e(t)$ 就会指数归零。（反之，如果漏掉了 $\ddot{x}_d$，误差方程右边就会出现 $-45\sin(3t)$，误差就会一直跟着正弦振荡！）

> [!faq]- 自测题 3：某四旋翼无人机在悬停高度控制中只开了 PD 控制器（$k_i = 0$），结果发现无人机虽然稳稳不动，但总是比目标高度 $z_d = 2.0\text{ m}$ 矮了 $0.15\text{ m}$（停在 $1.85\text{ m}$）。请从本讲原理分析原因，并给出两种解决方案及其优缺点。
> **解析**：
> **原因**：无人机始终受到一个**常值向下扰动——自身重力 $mg$**！当只用 PD 控制且不单独补偿重力时，在目标高度 $e = 0, \dot{e} = 0$ 处输出升力不足以托住机身，无人机必然下沉直到 $k_p e_{ss} = mg$（产生稳态下垂误差 $e_{ss} = 0.15\text{ m}$）。
> **方案一（前馈重力补偿 / 控制律划分）**：在控制输出里直接加上已知的悬停油门前馈 $mg$（像计算力矩里的 $+G(q)$）。优点：响应瞬时精准、不降稳定裕度；缺点：挂上不同重量的快递（$m$ 变化）时仍会有残差。
> **方案二（加入积分项 I）**：改为 PID 控制（加 $k_i \int e\,dt$）。优点：哪怕不知道无人机具体重量或电池电压下降，积分项都能自动累积并精准补齐悬停油门，实现 $e_{ss} = 0$；缺点：增大超调、$k_i$ 过大可能失稳，需注意抗积分饱和。
> **工程最佳解**：两者并用（前馈粗补偿 + 小积分精兜底）！

> [!faq]- 自测题 4：在计算力矩控制 $\tau = M(q)\tau' + V(q,\dot{q}) + G(q) + F(q,\dot{q})$ 中，为什么机械臂的质量矩阵 $M(q)$ 必须满足“对称正定”？如果不正定（假设某姿态下 $\det M(q) = 0$）会发生什么？
> **解析**：
> 1. 我们在推导 $\ddot{q} = \tau'$ 时，关键一步是将 $M(q)\ddot{q} = M(q)\tau'$ 两边同时左乘 $M(q)^{-1}$ 消去 $M(q)$；
> 2. 物理上动能 $E_k = \frac{1}{2}\dot{q}^\top M(q)\dot{q} > 0$（对任意 $\dot{q}\neq \mathbf{0}$），保证了 $M(q)$ 永远对称正定，从而所有特征值 $> 0$、$\det M(q) > 0$，**处处可逆**；
> 3. 如果某姿态下 $\det M(q) = 0$（不可逆），那么 $M(q)\ddot{q} = M(q)\tau'$ 无法推出 $\ddot{q} = \tau'$，正向动力学 $\ddot{q} = M^{-1}(\dots)$ 也会无解或发散（物理上相当于某个方向惯量为零，给一点力加速度无穷大，这在真实刚体中不会出现）。

> [!faq]- 自测题 5：用李雅普诺夫能量法证明：对于带 PD 控制的弹簧-阻尼系统 $m\ddot{x} + (b + k_v)\dot{x} + (k + k_p)x = 0$（已知 $m > 0, b > 0, k > 0$，且我们选了 $k_p > 0, k_v > 0$），闭环系统为什么是渐近稳定的？
> **解析**：
> 1. 构造闭环系统的“广义总能量”（包含真实弹簧势能 + 控制器造出来的虚拟弹簧势能）：
>
>    $$V(x, \dot{x}) = \frac{1}{2}m\dot{x}^2 + \frac{1}{2}(k + k_p)x^2$$
>
>    因为 $m > 0$ 且 $k + k_p > 0$，所以 $V \ge 0$ 且 $V = 0 \iff (x,\dot{x}) = (0,0)$（正定）。
> 2. 对时间求导：
>
>    $$\dot{V} = m\dot{x}\ddot{x} + (k + k_p)x\dot{x} = \dot{x}\big[m\ddot{x} + (k + k_p)x\big]$$
>
> 3. 由闭环方程 $m\ddot{x} + (k+k_p)x = -(b + k_v)\dot{x}$，代入得：
>
>    $$\dot{V} = -(b + k_v)\dot{x}^2 \le 0$$
>
>    （因为 $b + k_v > 0$）。这已经证明了系统是**李雅普诺夫稳定**的。
> 4. 用拉萨尔不变性原理证渐近稳定：若 $\dot{V} \equiv 0$，则 $\dot{x} \equiv 0 \implies \ddot{x} \equiv 0$，代入闭环方程得 $(k + k_p)x = 0 \implies x = 0$。故除原点外无轨迹能停留在 $\dot{V} = 0$ 中，系统必渐近收敛到 $(0, 0)$！证毕。

---

### 10.6 中英双语核心术语表（Glossary）

| 英文术语（English Term） | 中文术语 | 一句话大白话解释 |
|---|---|---|
| Planning | 规划 | 决定机器人“该去哪、走哪条路”（像导航 App） |
| Control | 控制 | 计算电机该出多大力/速度，把规划好的动作在物理世界做出来 |
| Open-Loop Control | 开环控制 | 不看结果、闷头按预设指令干活的控制，抗干扰能力差 |
| Closed-Loop Feedback Control | 闭环反馈控制 | 用传感器盯着实际结果，根据误差实时纠偏的控制 |
| Visual Servoing / Visual Servo Control | 视觉伺服 | 把摄像头画面当传感器放进控制闭环，看着目标误差指挥机器人移动 |
| Interaction Matrix / Feature Jacobian | 交互矩阵 / 特征雅可比矩阵 | 把相机 6 维空间速度翻译成图像特征变化速度的矩阵 $\mathbf{L}$ |
| Moore–Penrose Pseudo-Inverse | 摩尔-彭罗斯伪逆 | 矩阵不是方阵没法求常规逆时，求最小范数或最小二乘解的广义逆 $\mathbf{L}^+$ |
| Characteristic Equation & Poles | 特征方程与极点 | 微分方程变代数方程后的根；极点全在复平面左半边系统就稳定 |
| Natural Frequency ($\omega_n$) | 自然频率 / 固有频率 | 无摩擦时系统自己抖动的快慢，$\omega_n$ 越大反应越敏捷 |
| Damping Ratio ($\zeta$) | 阻尼比 | 刹车阻尼与弹簧刚度的较量比值，决定系统是晃、慢还是刚刚好 |
| Underdamped | 欠阻尼 | 阻尼太小（$0<\zeta<1$），冲过目标产生超调并来回衰减振荡 |
| Critically Damped | 临界阻尼 | 阻尼刚度完美平衡（$\zeta=1$），完全不超调情况下的最快收敛 |
| Overdamped | 过阻尼 | 阻尼太大（$\zeta>1$），绝不超调但像树懒一样慢吞吞 |
| Overshoot | 超调量 | 实际响应第一次冲过目标值的最大超出幅度 |
| Settling Time ($t_s$) | 调节时间 | 系统从出发到彻底稳在目标附近（如 $\pm 2\%$ 内）所需的总时间 |
| Steady-State Error ($e_{ss}$) | 稳态误差 | 系统停稳后，实际值与目标值之间死活消不掉的残余差距 |
| Proportional-Integral-Derivative (PID) Control | 比例-积分-微分控制 | 结合“现在误差 P + 过去累积 I + 未来趋势 D”的万金油反馈控制器 |
| Control-Law Partitioning | 控制律划分 | 把控制器拆成“抵消物理特性的内环”和“专管误差的外环”两层 |
| Feedforward Control | 前馈控制 | 利用已知的目标加速度或外力提前出手抵消，不等误差出现才补救 |
| Trajectory Tracking | 轨迹跟踪 | 让机器人在每一时刻都紧跟一条随时间平滑变化的动态路径 $x_d(t)$ |
| Disturbance Rejection | 扰动抑制 / 抗扰 | 顶住风阻、外力碰撞、重力偏差等未知干扰不跑偏的能力 |
| Computed-Torque Control | 计算力矩控制 | 用精确动力学模型实时算出并抵消惯量/科氏力/重力/摩擦的机械臂控制法 |
| Feedback Linearization | 反馈线性化 | 用非线性反馈把原本非线性的系统“掰直”成标准线性系统（计算力矩即其特例） |
| Lyapunov Stability | 李雅普诺夫稳定性 | 不用解微分方程，通过证明“广义能量只减不增”来判定系统稳定的大杀器 |
| LaSalle's Invariance Principle | 拉萨尔不变性原理 | 配合 $\dot{V}\le 0$ 排除“半路卡住”的可能，从而严格证明系统必然回到原点 |

---

[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/) | 下一讲：[Lecture 9 能观性与观测器](/posts/air5023/09-observers/)
