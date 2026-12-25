---
title: "Lecture 2: 线性代数 I — 域、向量空间、基变换与特征值 (Linear Algebra I)"
published: 2026-09-03
description: "从零建立线性代数直觉：域、向量空间、子空间、线性无关、基变换、特征值与特征向量、相似对角化与矩阵秩。"
tags: ["robotics","linear-algebra","math-fundamentals","CUHKSZ","AIR5023","AIR6023"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 2
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 1 课程导论](/posts/air5023/01-intro/) | 下一讲：[Lecture 3 线性代数 II](/posts/air5023/03-linear-algebra-ii/)

# Lecture 2：线性代数 I — 域、向量空间、基变换与特征值（Linear Algebra I）

> [!abstract] 本讲全景导读（Course Overview & Motivation）
> **课程**：AIR5023 / AIR6023 Math Fundamentals for Robotics（Prof. Xiaoqiang JI）
> **覆盖课件**：Lecture 2 Part 1 *Linear Algebra* + Part 2 *Matrix*
> **核心主线**：开篇课件只抛出一句灵魂拷问——**“什么是矩阵？（What is a matrix?）”**，并给出了最震撼的机器人学回答：**“矩阵描述运动！（Matrices describe motion!!!）”**
>
> 为了把“机器人如何在三维空间中描述位置、切换坐标系、旋转运动、以及解耦复杂动力学”讲透，本讲从最底层的代数规则（**域**）出发，一步步搭起**向量空间 → 子空间 → 线性无关与张成 → 基与维数 → 坐标表示与基变换 → 线性算子 → 特征值、对角化与秩**的完整大厦。

## 0. 开篇热身：为什么机器人离不开线性代数？

在深入抽象公理之前，先看课件开篇给出的两个机器人学真实场景：

1. **热身题：二维坐标系旋转（2D Coordinate Transformation）**
   假设我们有一个标准的右手笛卡尔坐标系 $XYZ$（$z$ 轴垂直纸面向外）。现在把坐标轴绕 $z$ 轴逆时针旋转一个角度 $\theta$，得到新坐标系 $X'Y'Z'$。空间中同一个物理点 $P$，在旧坐标系下读数是 $(x, y, z)$，在新坐标系下读数 $(x', y', z')$ 是多少？
   *(答案我们将在第 5 节“基变换”里用矩阵一步推导出来！)*
2. **真实世界的挑战（More Challenging Cases in Real World）**
   一台 6 轴或 7 轴工业机械臂身上，从底座 $\{0\}$ 到各个关节 $\{1\},\{2\},\dots,\{6\}$ 再到末端夹爪 $\{7\}$，**每个连杆上都绑着一个独立的坐标系**。同时，整个工作站里还有**世界坐标系（World Coordinate System）**、**机器人基座坐标系（Robot Coordinate System）**、**工具坐标系（Tool Coordinate System）**和**工件坐标系（Workpiece Coordinate System）**。
   要让夹爪准确抓起桌上的零件，本质上就是在不停地做**不同坐标系之间的翻译**——这正是本讲“基变换”与“矩阵表示”的物理原型！

> [!note] 线性代数三讲路线图（Lectures 2–4）
> - **Lecture 2（本讲）**：域与向量空间、子空间、线性组合与线性无关、基与维数、基变换矩阵、线性算子与矩阵表示、特征值/特征向量/对角化、秩。
> - **[Lecture 3](/posts/air5023/03-linear-algebra-ii/)**：内积空间（Inner Product Spaces）、格拉姆-施密特正交化（Gram-Schmidt Process）、二次型与正定矩阵（Quadratic Forms & Positive Definite Matrices）、舒尔补（Schur Complements）。
> - **[Lecture 4](/posts/air5023/04-matrix-decomposition-svd/)**：谱分解、QR 分解、奇异值分解（SVD）、LU 分解与机器人坐标变换案例。

下面这张概念阶梯图展示了本讲所有概念的依赖关系——**每一级台阶都只用前面几级台阶来定义**：

```mermaid
flowchart LR
    F["1. 域 (Field)\n7条标量运算法则"] --> VS["2. 向量空间 (Vector Space)\n10条向量加法与数乘公理"]
    VS --> SUB["3. 子空间 (Subspace)\n对加法与数乘封闭的子集"]
    VS --> LI["4. 线性无关与张成\n(Linear Independence & Span)"]
    LI --> B["5. 基与维数\n(Basis & Dimension)"]
    B --> REP["6. 坐标表示与基变换\n(Coordinates & Change of Basis P)"]
    REP --> OP["7. 线性算子与矩阵表示\n(Linear Operator A)"]
    OP --> EIG["8. 特征值、相似与对角化\n(Eigenvalues & Diagonalization)"]
    EIG --> RANK["9. A^T A 引理与秩\n(Rank & SVD 伏笔)"]
```

---

## 1. 域与向量空间（Fields and Vector Spaces）

### 1.1 域（Field）

#### ① 为什么发明这个概念？
小学到高中，我们算加减乘除习以为常：$3+5=5+3$、$2\times(3+4)=2\times 3+2\times 4$、非零数都能做除法（比如 $5 \div 2 = 5 \times \frac{1}{2}$）。
但在机器人和工程数学里，我们用到的“数”不只是实数——有时用**复数**（例如旋转矩阵的特征值、振动频率分析），有时甚至用有理数或二进制数。数学家不想为每一种数系把定理重新证明一遍，于是把“能像实数一样自由做**加、减、乘、除（除以非零数）**的数系”抽象出来，起名叫**域（Field）**。

> [!info]- 🔧 前置知识速补：常见数集符号与复数 $j$
> 在大学数学与工科课程中，以下黑板粗体字母代表固定集合：
> - $\mathbb{Z}$：**整数集（Integers）**，$\{\dots, -2, -1, 0, 1, 2, \dots\}$。注意：两个整数相除不一定是整数（如 $1 \div 2 = 0.5 \notin \mathbb{Z}$）。
> - $\mathbb{Q}$：**有理数集（Rational Numbers）**，所有能写成分数 $\frac{p}{q}$（$p,q\in\mathbb{Z}, q\neq 0$）的数。
> - $\mathbb{R}$：**实数集（Real Numbers）**，数轴上所有点，包括有理数和无理数（如 $\sqrt{2}, \pi, e$）。
> - $\mathbb{C}$：**复数集（Complex Numbers）**，形如 $a + bj$ 的数，其中 $a,b\in\mathbb{R}$，$j = \sqrt{-1}$（即 $j^2 = -1$）。
>   - **为什么用 $j$ 而不是高中用的 $i$？** 在电子、控制和机器人领域，$i$ 经常用来表示电流（current）或循环下标，所以工科统一用 $j$ 表示虚数单位！
>   - **复数四则运算速记**：$(a+bj) + (c+dj) = (a+c)+(b+d)j$；$(a+bj)(c+dj) = (ac-bd) + (ad+bc)j$；非零复数的倒数是 $\frac{1}{a+bj} = \frac{a-bj}{a^2+b^2}$；**共轭复数（Complex Conjugate）**为 $\overline{a+bj} = a-bj$。
> - **常用逻辑符号**：$\forall$ 读作“对任意（for all）”，$\exists$ 读作“存在（there exists）”，$\in$ 读作“属于”，$\notin$ 读作“不属于”，$\subseteq$ 读作“子集”，$\iff$ 读作“当且仅当（iff）”，$:=$ 读作“定义为”。

#### ② 严格定义（7 条公理）
> [!note] 定义 1.1：域（Field，引自 Chen 第 2 版 p.8）
> 一个**域（Field）**由一个集合 $F$（其中的元素称为**标量（Scalars）**）以及定义在 $F$ 上的两种运算——**加法（Addition）** $+$ 和**乘法（Multiplication）** $\cdot$ 组成，并满足以下 **7 条公理（Axioms）**：
>
> 1. **封闭性（Closure）**：$\forall \alpha, \beta \in F$，都有 $\alpha+\beta \in F$（和）且 $\alpha\cdot\beta \in F$（积）。*(算完不能跑出这个集合！)*
> 2. **交换律（Commutativity）**：$\alpha+\beta = \beta+\alpha$，且 $\alpha\beta = \beta\alpha$。
> 3. **结合律（Associativity）**：$(\alpha+\beta)+\gamma = \alpha+(\beta+\gamma)$，且 $(\alpha\beta)\gamma = \alpha(\beta\gamma)$。
> 4. **分配律（Distributivity）**：$\alpha(\beta+\gamma) = \alpha\beta + \alpha\gamma$。
> 5. **单位元（Identity Elements）**：存在 $0, 1 \in F$，使得 $\forall \alpha \in F$，有 $\alpha + 0 = \alpha$ 且 $1\cdot\alpha = \alpha$。
> 6. **加法逆元（Additive Inverse）**：$\forall \alpha \in F$，存在 $\beta \in F$（记作 $-\alpha$）使得 $\alpha+\beta = 0$。*(保证了“减法”可行！)*
> 7. **乘法逆元（Multiplicative Inverse）**：$\forall \alpha \in F$ 且 $\alpha \neq 0$，存在 $\beta \in F$（记作 $\alpha^{-1}$）使得 $\alpha\beta = 1$。*(保证了“除以非零数”可行！)*

初学者学习抽象的域 $F$ 时，心里随时把**典型代表（Canonical Example）** $F = \mathbb{R}$ 当作脑内参照即可。

#### ③ 检验策略与正反例对照
- **证明某集合是域**：必须把 **7 条公理全部验证一遍**。
- **证明某集合不是域**：只需举出**一个反例**，指出**某 1 条公理失效**即可！

| 集合 | 是否为域？ | 原因 / 失效的公理与具体反例 |
|---|---|---|
| $\mathbb{R}$（实数集） | ✅ 是 | 满足全部 7 条公理（最常用标量域） |
| $\mathbb{C}$（复数集） | ✅ 是 | 满足全部 7 条公理（求特征值必用） |
| $\mathbb{Q}$（有理数集） | ✅ 是 | 分数加减乘除（除数非零）仍是分数 |
| 无理数集（Irrationals） | ❌ 否 | **违反公理 1（封闭性）**：例如 $\sqrt{2} + (-\sqrt{2}) = 0$ 是有理数，$\sqrt{2} \times \sqrt{2} = 2$ 也是有理数，算完跑出集合了 |
| $\mathbb{Z}$（整数集） | ❌ 否 | **违反公理 7（乘法逆元）**：$2 \in \mathbb{Z}$ 非零，但它的乘法逆元 $\frac{1}{2} \notin \mathbb{Z}$ |
| $2\times 2$ 实矩阵集合 | ❌ 否 | **违反公理 2（乘法交换律）**：一般矩阵 $AB \neq BA$（而且非零矩阵也可能不可逆，同时违反公理 7） |
| $2\times 2$ 实**对角矩阵**集合 | ❌ 否 | 虽然对角矩阵乘法可交换，但**违反公理 7（乘法逆元）**：例如非零矩阵 $\begin{bmatrix}1 & 0\\ 0 & 0\end{bmatrix}$ 没有逆矩阵 |

> [!tip] 课件补充视野：群、环、域的代数家族图谱（Part 1 Slides 13–14）
> 课件用两张图展示了“域”在整个抽象代数中的位置——它其实是把条件一层层往上叠的结果：
> - 只看加法 $(S, +)$：封闭（**原群 Magma**）$\to$ +结合律（**半群 Semigroup**）$\to$ +单位元 $0$（**幺半群 Monoid**）$\to$ +加法逆元（**群 Group**）$\to$ +加法交换律（**阿贝尔群 / 交换群 Abelian Group**）。
> - 再配上乘法 $(S, \cdot)$ 与分配律：
>   - 乘法满足封闭 + 结合 + 分配 $\implies$ **环（Ring）**；
>   - 再加乘法交换律 $\implies$ **交换环（Commutative Ring）**；
>   - 再加乘法单位元 $1$ 与无零因子（$ab=0 \Rightarrow a=0$ 或 $b=0$）$\implies$ **整环（Integral Domain）**（如整数集 $\mathbb{Z}$）；
>   - 再加非零元都有乘法逆元 $\implies$ **域（Field）**！
>
> 换句话说，**域 = 加法是阿贝尔群 + 非零乘法也是阿贝尔群 + 两者用分配律粘合**。

```mermaid
flowchart LR
    M["原群 (Magma)\n仅满足封闭性"] -->|"+ 结合律"| SG["半群 (Semigroup)"]
    SG -->|"+ 单位元"| MON["幺半群 (Monoid)"]
    MON -->|"+ 逆元"| G["群 (Group)"]
    G -->|"+ 交换律"| AG["阿贝尔群 (Abelian Group)"]
    AG -->|"加法为阿贝尔群\n+ 乘法封闭/结合 + 分配律"| R["环 (Ring)"]
    R -->|"+ 乘法交换律"| CR["交换环 (Commutative Ring)"]
    CR -->|"+ 乘法单位元1 + 无零因子"| ID["整环 (Integral Domain, 如 Z)"]
    ID -->|"+ 非零元素有乘法逆元"| FLD["域 (Field, 如 Q, R, C)"]
```

---

### 1.2 向量空间（Vector Space）

#### ① 为什么发明这个概念？——为什么“函数”和“矩阵”也能当向量？
高中我们学过，向量是“带箭头的线段”，比如平面上的 $(3, 4)$。但仔细想想，我们在用箭头的时候，真正用到的操作其实只有两种：
1. **把两个东西加起来**（平行四边形法则 / 对应分量相加）；
2. **把一个东西按比例拉长或缩短**（乘上一个标量）。

神奇的事情发生了：
- 两个**多项式函数** $f(t)=t^2$ 和 $g(t)=3t$ 可以相加得到 $t^2+3t$，也可以乘上实数 $5$ 得到 $5t^2$；
- 两个 **$2\times 2$ 矩阵**可以对应元素相加，也可以整体乘以一个数；
- 机器人的**关节角度数组** $[q_1, q_2, \dots, q_6]^\top$ 也可以相加和数乘。

于是数学家灵光一闪：**不管你长什么样（箭头、数组、矩阵、还是函数），只要你这个集合里的元素能做“加法”和“标量乘法”，且守规矩（满足 10 条公理），你就可以被称为“向量”，你的集合就是“向量空间”！** 这样一来，所有关于基、维数、投影的几何直觉，就能一键迁移到函数、信号、图像和矩阵上！

#### ② 严格定义（10 条公理）
> [!note] 定义 1.2：向量空间（Vector Space / Linear Space，引自 Chen 第 2 版 p.9）
> 设 $F$ 是一个域。域 $F$ 上的一个**向量空间（Vector Space）**记为 $(\mathcal{X}, F)$，它由一个集合 $\mathcal{X}$（元素称为**向量（Vectors）**）、一个标量域 $F$，以及两种运算——**向量加法（Vector Addition）**和**标量乘法（Scalar Multiplication）**组成，并满足以下 **10 条公理**：
>
> **【加法 5 条：保证向量加法形成阿贝尔群】**
> 1. **加法封闭性**：$\forall v_1, v_2 \in \mathcal{X} \implies v_1 + v_2 \in \mathcal{X}$。
> 2. **加法交换律**：$v_1 + v_2 = v_2 + v_1$。
> 3. **加法结合律**：$(v_1 + v_2) + v_3 = v_1 + (v_2 + v_3)$。
> 4. **零向量（Zero Vector / Origin）**：存在唯一元素 $\mathbf{0} \in \mathcal{X}$，使 $\forall v \in \mathcal{X}$ 有 $\mathbf{0} + v = v$。
> 5. **加法逆元**：$\forall v \in \mathcal{X}$，存在 $\bar{v} \in \mathcal{X}$（通常记作 $-v$）使 $v + \bar{v} = \mathbf{0}$。
>
> **【数乘 5 条：规定标量如何缩放向量】**
> 6. **数乘封闭性**：$\forall \alpha \in F, \forall v \in \mathcal{X} \implies \alpha \cdot v \in \mathcal{X}$。
> 7. **数乘结合律**：$\alpha \cdot (\beta \cdot v) = (\alpha\beta) \cdot v$。
> 8. **对向量加法的分配律**：$\alpha \cdot (v_1 + v_2) = \alpha \cdot v_1 + \alpha \cdot v_2$。
> 9. **对标量加法的分配律**：$(\alpha + \beta) \cdot v = \alpha \cdot v + \beta \cdot v$。
> 10. **单位标量律**：$1 \cdot v = v$（其中 $1$ 是域 $F$ 中的乘法单位元）。

> [!warning] 记号避坑警报（Notation Trap）
> 在原课程 PDF（沿用 Michigan ROB 501 讲义风格）中，常把第 1、第 2、第 3 个向量写作**上标** $v^1, v^2, v^3$。
> **千万注意**：这里的上标是**编号**，**绝不是平方或立方**！为了不和幂次混淆，本笔记正文统一优先采用**下标** $v_1, v_2, v_3$（但在直接对照课件截图时请注意区分）。

#### ③ 为什么向量空间要写成一个“配对” $(\mathcal{X}, F)$？
因为同一个向量集合 $\mathcal{X}$，换不同的标量域 $F$，可能有时是向量空间，有时根本不是！

#### ④ 课件全部 6 个经典例子 + 逐点证明示范（Part 1 Example 2.3）

1. **任何域都是它自身上的向量空间**：$(F, F)$，例如 $(\mathbb{R}, \mathbb{R})$、$(\mathbb{C}, \mathbb{C})$、$(\mathbb{Q}, \mathbb{Q})$。
2. **$(\mathbb{C}, \mathbb{R})$ 是向量空间**：向量是复数，标量是实数。因为“实数 $\times$ 复数 $=$ 复数”，数乘封闭，10 条公理全成立。
3. **函数空间（Function Space）**：取 $F = \mathbb{R}$，$\mathcal{X} = \{f : D \to \mathbb{R}\}$（定义在区间 $D \subseteq \mathbb{R}$ 如 $[a,b]$、$(0,1)$ 或 $\mathbb{R}$ 上的所有实函数），逐点定义运算：
   - 加法：$\forall t \in D,\ (f + g)(t) := f(t) + g(t)$；
   - 数乘：$\forall t \in D,\ (\alpha \cdot f)(t) := \alpha \cdot f(t)$。

> [!example] 手算示范：如何严格验证函数空间满足公理 #8？（Part 1 Slide 10）
> **目标**：证明 $\alpha \cdot (f + g) = \alpha \cdot f + \alpha \cdot g$（即左右两边代表同一个函数，对定义域内任意 $t \in D$ 取值相等）。
> **证明**：任取 $t \in D$，
> - **左边（LHS）**：
>   $$[\alpha \cdot (f + g)](t) \xlongequal{\text{数乘定义}} \alpha \cdot [(f + g)(t)] \xlongequal{\text{加法定义}} \alpha \cdot [f(t) + g(t)] \xlongequal{\text{实数分配律}} \alpha \cdot f(t) + \alpha \cdot g(t)$$
> - **右边（RHS）**：
>   $$[\alpha \cdot f + \alpha \cdot g](t) \xlongequal{\text{加法定义}} (\alpha \cdot f)(t) + (\alpha \cdot g)(t) \xlongequal{\text{数乘定义}} \alpha \cdot f(t) + \alpha \cdot g(t)$$
> - 因为 $\text{LHS} = \text{RHS}$ 对所有 $t \in D$ 成立，所以公理 #8 得证！其余 9 条同理。$\square$

4. **列向量 / $n$ 元组空间（Tuple Space）**：$\mathcal{X} := F^n$，每个元素写成一列 $n$ 个标量，按分量相加、按分量数乘：

$$
\begin{bmatrix}\alpha_1 \\ \vdots \\ \alpha_n\end{bmatrix} + \begin{bmatrix}\beta_1 \\ \vdots \\ \beta_n\end{bmatrix} = \begin{bmatrix}\alpha_1 + \beta_1 \\ \vdots \\ \alpha_n + \beta_n\end{bmatrix}, \qquad \alpha \cdot \begin{bmatrix}x_1 \\ \vdots \\ x_n\end{bmatrix} = \begin{bmatrix}\alpha x_1 \\ \vdots \\ \alpha x_n\end{bmatrix}
$$

5. **矩阵空间（Matrix Space）**：$\mathcal{X} := F^{n\times m}$（所有 $n$ 行 $m$ 列、元素取自 $F$ 的矩阵），按对应位置相加和数乘。因此**矩阵本身也可以被视为向量！**
6. **脑洞例子 $(\mathbb{R}, \mathbb{Q})$**：向量是实数，标量只能是有理数。两实数相加仍是实数，有理数 $\times$ 实数仍是实数，所以它确实是向量空间！（虽然机器人里几乎不用，但它能帮你打破“实数一定是一维的”思维定势——后面我们会看到它的维数竟然是 $\infty$！）

#### ⑤ 经典反例（Non-Examples，Part 1 Non-Example 2.4）
- ❌ $(\mathbb{R}, \mathbb{C})$ **不是**向量空间：取实数向量 $1 \in \mathbb{R}$，复数标量 $j \in \mathbb{C}$，数乘得 $j \cdot 1 = j \notin \mathbb{R}$，违反数乘封闭性（公理 6）！
- ❌ $(\mathbb{Q}, \mathbb{R})$ **不是**向量空间：取有理数向量 $1 \in \mathbb{Q}$，实数标量 $\sqrt{2} \in \mathbb{R}$，数乘得 $\sqrt{2} \cdot 1 = \sqrt{2} \notin \mathbb{Q}$，违反数乘封闭性！
- ❌ $X = \{x \in \mathbb{R} \mid x \ge 0\}, F = \mathbb{R}$ **不是**向量空间：虽然它包含 $0$，但取向量 $v = 2 \in X$ 和标量 $\alpha = -1 \in \mathbb{R}$，得 $(-1)\cdot 2 = -2 \notin X$，违反数乘封闭性和加法逆元！

---

## 2. 子空间（Subspaces）

#### ① 为什么发明这个概念？
在三维空间 $\mathbb{R}^3$ 里，如果一个机器人只能在**穿过原点的某个平面**（比如斜坡）上滑动，或者它的误差被限制在某一条**穿过原点的直线**上，那么这个局部世界自己就构成了一个“迷你版向量空间”。我们不需要离开大空间重新定义加法和数乘，直接借用大空间的规则就行——这就是**子空间（Subspace）**。

#### ② 严格定义与“一步检验法”
> [!note] 定义 2.1：子空间（Subspace）
> 设 $(\mathcal{X}, F)$ 是向量空间，$Y \subseteq \mathcal{X}$ 是其子集。如果 $Y$ **沿用 $(\mathcal{X}, F)$ 原有的向量加法和标量乘法**后，$(Y, F)$ 本身仍然构成一个向量空间，则称 $Y$ 是 $\mathcal{X}$ 的一个**子空间（Subspace）**。
> *(注：课件约定集合包含只写 $\subseteq$，不使用严格子集符号 $\subset$ 或 $\subsetneq$。)*

难道每次判断子空间都要累死累活查 10 条公理吗？不需要！因为结合律、交换律、分配律等在大空间 $\mathcal{X}$ 里已经天生满足，子集 $Y$ 自动继承它们，**唯一会出事的就是“算完跑出 $Y$ 外面”（封闭性）和“有没有零向量”**！

> [!tip] 命题 2.2：子空间等价判别法（TFAE — The Following Are Equivalent）
> 设 $(\mathcal{X}, F)$ 为向量空间，$Y \subseteq \mathcal{X}$ 为**非空**子集，以下四条完全等价：
> - **(a)** $(Y, F)$ 是 $(\mathcal{X}, F)$ 的子空间；
> - **(b)** $Y$ 对加法封闭且对数乘封闭：$\forall v_1, v_2 \in Y \Rightarrow v_1 + v_2 \in Y$，且 $\forall y \in Y, \alpha \in F \Rightarrow \alpha y \in Y$；
> - **(c)** $\forall v_1, v_2 \in Y, \forall \alpha \in F \Rightarrow \alpha v_1 + v_2 \in Y$；
> - **(d)** $\forall v_1, v_2 \in Y, \forall \alpha_1, \alpha_2 \in F \Rightarrow \alpha_1 v_1 + \alpha_2 v_2 \in Y$。

> [!warning] 实战做题黄金口诀
> 1. **第一秒先查 $\mathbf{0} \in Y$**：如果零向量都不在 $Y$ 里，立刻判死刑（不是子空间）！例如 $Y = \{x > 0\}$ 或不经过原点的直线 $y = 2x + 1$，一秒淘汰。
> 2. **但 $\mathbf{0} \in Y$ 只是必要条件，不是充分条件！** 例如 $Y = \{x \ge 0\}$ 包含 $0$，却因乘以 $-1$ 跑出集合而失败。
> 3. **想证明它是子空间**：验证非空（通常验证 $\mathbf{0} \in Y$）+ 验证 **(b)** 或 **(c)** 即可！条件 (c) 最省事：取 $\alpha = 1$ 就是加法封闭，取 $v_2 = \mathbf{0}$ 就是数乘封闭。

#### ③ 手算例题（Part 1 Example 2.9）
> [!example] 例题 2.1：验证二维平面里的一条过原点直线是子空间
> 设 $(\mathcal{X}, F) = (\mathbb{R}^2, \mathbb{R})$，令 $Y := \left\{ \begin{bmatrix}\gamma \\ 2\gamma\end{bmatrix} \;\middle|\; \gamma \in \mathbb{R} \right\}$（几何上是直线 $y = 2x$）。证明 $Y$ 是 $\mathbb{R}^2$ 的子空间。
>
> **逐步证明**：
> 1. **查零向量**：取 $\gamma = 0$，得 $\begin{bmatrix}0 \\ 0\end{bmatrix} \in Y$，所以 $Y$ 非空且含原点。
> 2. **查加法封闭**：任取 $v_1 = \begin{bmatrix}\gamma_1 \\ 2\gamma_1\end{bmatrix} \in Y$，$v_2 = \begin{bmatrix}\gamma_2 \\ 2\gamma_2\end{bmatrix} \in Y$，则
>    $$v_1 + v_2 = \begin{bmatrix}\gamma_1 + \gamma_2 \\ 2\gamma_1 + 2\gamma_2\end{bmatrix} = \begin{bmatrix}\gamma_1 + \gamma_2 \\ 2(\gamma_1 + \gamma_2)\end{bmatrix}$$
>    令 $\gamma_3 = \gamma_1 + \gamma_2 \in \mathbb{R}$，可见第二个分量仍是第一个分量的 $2$ 倍，故 $v_1 + v_2 \in Y$。
> 3. **查数乘封闭**：任取 $v = \begin{bmatrix}\gamma \\ 2\gamma\end{bmatrix} \in Y$ 和 $\alpha \in \mathbb{R}$，则
>    $$\alpha v = \begin{bmatrix}\alpha\gamma \\ 2(\alpha\gamma)\end{bmatrix} \in Y$$
> 由命题 2.2(b)，$Y$ 是 $(\mathbb{R}^2, \mathbb{R})$ 的子空间。$\square$

---

## 3. 线性组合、线性无关与张成（Linear Combinations, Linear Independence & Span）

### 3.1 线性组合（Linear Combination）

#### ① 大白话直觉
想象一台无人机有两个推进器，一个朝方向 $v_1$ 推，一个朝方向 $v_2$ 推。你把 1 号推进器开到 $\alpha_1$ 档，把 2 号推进器开到 $\alpha_2$ 档，合出来的总推力就是 $\alpha_1 v_1 + \alpha_2 v_2$。这种“各自乘个系数再加起来”的操作，就叫**线性组合（Linear Combination）**。

#### ② 严格定义
> [!note] 定义 3.1：线性组合（Linear Combination）
> 在向量空间 $(\mathcal{X}, F)$ 中，形如
> $$\alpha_1 v_1 + \alpha_2 v_2 + \cdots + \alpha_n v_n \qquad (n \ge 1,\ \alpha_i \in F,\ v_i \in \mathcal{X})$$
> 的**有限和（Finite Sum）**称为向量 $v_1, \dots, v_n$ 的一个**线性组合**。

*(记住“**有限和**”这三个字！后面判断 $e^t$ 为什么不在多项式张成空间里，全靠它！)*

---

### 3.2 线性无关（Linear Independence）

#### ① 为什么发明这个概念？
还是看机器人推进器的例子：如果你给一台平面小车装了 3 个推进器：1 号朝东 $(1,0)$、2 号朝北 $(0,1)$、3 号朝东北 $(1,1)$。其实 3 号推进器是**冗余（Redundant）**的——因为同时打开 1 号和 2 号就能完美凑出 3 号的效果！
在数学上，我们想筛掉所有冗余的向量，只留下“谁也替代不了谁”的精简核心团队。这种“没有一个是多余的”性质，就是**线性无关（Linear Independence）**。

#### ② 严格定义
> [!note] 定义 3.2：线性相关与线性无关（Linear Dependence & Independence）
> 有限向量组 $\{v_1, \dots, v_k\}$ 称为**线性相关（Linearly Dependent）**，如果**存在不全为零**的标量 $\alpha_1, \dots, \alpha_k \in F$，使得
> $$\alpha_1 v_1 + \alpha_2 v_2 + \cdots + \alpha_k v_k = \mathbf{0}$$
> 否则——即上述方程**只有唯一解（平凡解 Trivial Solution）** $\alpha_1 = \alpha_2 = \cdots = \alpha_k = 0$——则称该向量组**线性无关（Linearly Independent）**。

> [!warning] 课件勘误提醒（Part 1 Slide 18）
> 原始 PDF 第 18 页（PDF 第 20–21 页）在定义框里有一处排版笔误，把第一句的 `linearly dependent` 误印成了 `linearly independent`（导致两句话都写了 independent）。正确定义如上：**存在不全为零的系数凑出零向量 = 线性相关（Linearly Dependent）**；否则 = 线性无关（Linearly Independent）。

#### ③ 等价判别条件（TFAE）
对于有限集合 $S := \{v_1, \dots, v_k\}$，以下三条完全等价：
1. $S$ 线性无关；
2. $\{v_1, \dots, v_{k-1}\}$ 线性无关，**且** $v_k$ 不能写成 $\{v_1, \dots, v_{k-1}\}$ 的线性组合；
3. $S$ 的每一个有限子集都线性无关。

**直觉理解（逐个加人法）**：条件 2 告诉我们，可以把向量一个一个往队伍里加——只要每个新来的向量都带来了“前面所有人凑不出来的新方向”，队伍就一直保持线性无关！（这正是下一讲 [Lecture 3 格拉姆-施密特正交化](/posts/air5023/03-linear-algebra-ii/) 的核心逻辑。）

#### ④ 两个必须刻在脑子里的要点 + 手算例题

> [!example] 例题 3.1：检验两个 $2\times 3$ 矩阵是否线性无关（Part 1 PDF p.26 补全）
> 在矩阵向量空间 $(\mathbb{R}^{2\times 3}, \mathbb{R})$ 中，判断下面两个矩阵是否线性无关：
> $$A_1 = \begin{bmatrix}1 & 0 & 4 \\ 3 & 1 & 2\end{bmatrix}, \qquad A_2 = \begin{bmatrix}4 & 1 & 0 \\ 6 & 0 & 6\end{bmatrix}$$
>
> **一步不跳的手算过程**：
> 设 $\alpha_1 A_1 + \alpha_2 A_2 = \mathbf{0}_{2\times 3}$（零矩阵，即所有 6 个位置全是 $0$）：
> $$\alpha_1 \begin{bmatrix}1 & 0 & 4 \\ 3 & 1 & 2\end{bmatrix} + \alpha_2 \begin{bmatrix}4 & 1 & 0 \\ 6 & 0 & 6\end{bmatrix} = \begin{bmatrix}\alpha_1 + 4\alpha_2 & \alpha_2 & 4\alpha_1 \\ 3\alpha_1 + 6\alpha_2 & \alpha_1 & 2\alpha_1 + 6\alpha_2\end{bmatrix} = \begin{bmatrix}0 & 0 & 0 \\ 0 & 0 & 0\end{bmatrix}$$
> 把 6 个位置逐一对应相等，得到方程组：
> $$\begin{cases}\alpha_1 + 4\alpha_2 = 0 & (1) \\ \alpha_2 = 0 & (2) \\ 4\alpha_1 = 0 & (3) \\ 3\alpha_1 + 6\alpha_2 = 0 & (4) \\ \alpha_1 = 0 & (5) \\ 2\alpha_1 + 6\alpha_2 = 0 & (6)\end{cases}$$
> 光看第 (2) 式和第 (5) 式，立刻就能锁定唯一解 $\alpha_1 = 0, \alpha_2 = 0$（代入其余四式也全成立）。
> **结论**：不存在非零解，故 $\{A_1, A_2\}$ **线性无关**！$\square$

> [!warning] 易错警报：线性无关极度依赖“标量域 $F$”！
> 考察向量集合 $\mathcal{X} = \mathbb{C}$ 中的两个向量 $v_1 = 1$ 和 $v_2 = j = \sqrt{-1}$：
> - **在实数域 $F = \mathbb{R}$ 下**：考虑 $\alpha_1 \cdot 1 + \alpha_2 \cdot j = 0$，其中 $\alpha_1, \alpha_2 \in \mathbb{R}$。复数为零要求实部和虚部分别为零，所以必有 $\alpha_1 = 0$ 且 $\alpha_2 = 0$ $\implies$ **线性无关！**（实数怎么乘也变不出虚数 $j$。）
> - **在复数域 $F = \mathbb{C}$ 下**：取复标量 $\alpha_1 = j \neq 0$，$\alpha_2 = -1 \neq 0$，则 $j \cdot 1 + (-1) \cdot j = 0$ $\implies$ **线性相关！**
>
> **记住**：脱离标量域 $F$ 谈“线性无关”，就像不说明货币单位问“100 块贵不贵”一样没有意义！

---

### 3.3 张成（Span）

#### ① 大白话直觉
还是那个推进器比喻：给你一组推进器方向 $S = \{v_1, v_2, \dots\}$，你可以任意调节它们的油门大小（包括开倒车，即负系数），**所有你能到达的目的地构成的区域**，就叫 $S$ 的**张成（Span）**，记作 $\operatorname{span}\{S\}$。
- 1 个非零向量张成一条过原点的直线；
- 2 个不共线的向量张成一个过原点的平面；
- 机械臂所有关节速度向量张成的空间，就是末端执行器“瞬间能往哪些方向动”（这在 [Lecture 6 逆运动学与雅可比奇异性](/posts/air5023/06-inverse-kinematics/) 中至关重要！）。

#### ② 严格定义与性质
> [!note] 定义 3.3：张成（Span）
> 设 $S \subseteq \mathcal{X}$，由 $S$ 中元素构成的**所有有限线性组合**的集合称为 $S$ 的**张成（Span）**：
> $$\operatorname{span}\{S\} := \left\{ x \in \mathcal{X} \;\middle|\; \exists\, n \ge 1,\ \alpha_1, \dots, \alpha_n \in F,\ v_1, \dots, v_n \in S,\ \text{s.t.}\ x = \sum_{i=1}^{n} \alpha_i v_i \right\}$$

**核心性质**：因为两个有限线性组合相加、或乘以标量，得到的依然是有限线性组合，所以 **$\operatorname{span}\{S\}$ 自动是 $\mathcal{X}$ 的一个子空间**（并且是包含 $S$ 的**最小**子空间）。

#### ③ 经典例题：为什么 $e^t$ 不在 $\{1, t, t^2, \dots\}$ 的张成里？（Part 1 Example 2.22）
> [!example] 例题 3.2：多项式空间与指数函数 $e^t$
> 设 $F = \mathbb{R}$，$\mathcal{X} = \{f : \mathbb{R} \to \mathbb{R}\}$，令无限集 $S = \{1, t, t^2, t^3, \dots\}$。
> - **(a)** $\operatorname{span}\{S\}$ 是什么？
>   答：$\operatorname{span}\{S\} = \mathcal{P}(t)$，即所有实系数多项式组成的空间（因为每个多项式形如 $a_0 + a_1 t + \cdots + a_n t^n$，正好是有限项的线性组合）。
> - **(b)** $e^t \in \operatorname{span}\{S\}$ 吗？
>   答：**不是！$e^t \notin \operatorname{span}\{S\}$！**
>   - **代数理由**：虽然微积分告诉我们泰勒级数 $e^t = 1 + t + \frac{t^2}{2!} + \frac{t^3}{3!} + \cdots$，但那是**无穷级数（Infinite Sum）**！而线性组合的定义严格要求是**有限和（Finite Sum）**，任何有限项截断都只是多项式，不等于 $e^t$。
>   - **微积分反证法**：假如 $e^t$ 是某个非零多项式 $p(t)$（设最高次为 $n \ge 0$），我们知道 $\frac{d}{dt} e^t = e^t$；但对任何非零多项式求导，最高次都会降 1（或者变成 $0$），不可能满足 $\frac{d}{dt} p(t) = p(t)$！矛盾。$\square$

> [!tip] 为什么要死磕“有限和”？
> 如果允许无穷求和，就必须先定义什么叫“收敛（Convergence）”，那就得引入“距离/范数（Norm）”和“拓扑（Topology）”。纯线性代数故意把无穷和排除在外；等下一讲 [Lecture 3](/posts/air5023/03-linear-algebra-ii/) 引入**内积与范数**后，我们才会升级到允许无穷级数收敛的**希尔伯特空间（Hilbert Space）**！

---

## 4. 基与维数（Basis Vectors and Dimension）

### 4.1 基（Basis）

#### ① 为什么发明这个概念？
想给一个空间里的每个点编“身份证号（坐标）”，你需要一组标尺（比如东方向 $1$ 米、北方向 $1$ 米）：
- **标尺不能太少**：不然有些地方量不到（必须**张成整个空间**）；
- **标尺不能多余**：不然同一个点会有好几套互相打架的坐标（必须**线性无关**）。

把这两个要求合二为一——**“刚刚好够用、一个都不多余”的向量组**，就是**基（Basis）**！

#### ② 严格定义
> [!note] 定义 4.1：基（Basis）
> 向量空间 $(\mathcal{X}, F)$ 中的一个向量集 $B$ 称为 $\mathcal{X}$ 的一组**基（Basis）**，当且仅当同时满足：
> - **(a)** $B$ **线性无关（Linearly Independent）**；
> - **(b)** $\operatorname{span}\{B\} = \mathcal{X}$（**张成整个空间**）。

#### ③ 课件正反例全解析（Part 1 Examples 2.24 & 2.25）
1. **自然基 / 标准基（Natural Basis / Canonical Basis）**：在 $(F^n, F)$（$F = \mathbb{R}, \mathbb{C}, \mathbb{Q}$）中，
   $$e_1 = \begin{bmatrix}1 \\ 0 \\ \vdots \\ 0\end{bmatrix}, \quad e_2 = \begin{bmatrix}0 \\ 1 \\ \vdots \\ 0\end{bmatrix}, \quad \dots, \quad e_n = \begin{bmatrix}0 \\ \vdots \\ 0 \\ 1\end{bmatrix}$$
   因为 $\alpha_1 e_1 + \cdots + \alpha_n e_n = [\alpha_1, \dots, \alpha_n]^\top$，一眼看出它既线性无关又能张成 $F^n$。
2. **$\{j e_1, j e_2, \dots, j e_n\}$** 是 $(\mathbb{C}^n, \mathbb{C})$ 的一组基（因为标量可取复数，比如用 $-j$ 就能还原 $e_1 = (-j)(je_1)$）。
3. **下三角 1 向量组**：在 $(F^n, F)$ 中，令 $v_1 = [1, 0, \dots, 0]^\top$，$v_2 = [1, 1, 0, \dots, 0]^\top$，$\dots$，$v_n = [1, 1, \dots, 1]^\top$（第 $k$ 个向量前 $k$ 个分量为 $1$，其余为 $0$）。它也是一组基！
   - **验证**：用相邻作差即可还原全部自然基：
     $$e_1 = v_1, \quad e_2 = v_2 - v_1, \quad e_3 = v_3 - v_2, \quad \dots, \quad e_n = v_n - v_{n-1}$$
     *(⚠️ **课件勘误提醒**：Part 1 PDF p.27 原讲义把最后一项误印为 $e_n = v_n - (v_1 + \cdots + v_{n-1})$，实际以 $n=3$ 代入验证可知 $v_3 - (v_1+v_2) = [1,1,1]^\top - [2,1,0]^\top = [-1,0,1]^\top \neq e_3$，正确关系应为逐项相减 $e_k = v_k - v_{k-1}$！)*
4. **$\{e_1, \dots, e_n, j e_1, \dots, j e_n\}$** 是 $(\mathbb{C}^n, \mathbb{R})$ 的一组基（共 $2n$ 个向量，分别负责实部和虚部）。
5. **无限集 $\{1, t, t^2, \dots, t^n, \dots\}$** 是多项式空间 $(\mathcal{P}(t), \mathbb{R})$ 的一组基。

**经典反例（同一组向量，换个域就翻车！）**：
- ❌ $\{e_1, \dots, e_n\}$ **不是** $(\mathbb{C}^n, \mathbb{R})$ 的基：只用实数系数永远凑不出 $j e_1$，不满足张成条件！
- ❌ $\{e_1, \dots, e_n, j e_1, \dots, j e_n\}$ **不是** $(\mathbb{C}^n, \mathbb{C})$ 的基：在复数域下 $j \cdot e_1 - 1 \cdot (je_1) = \mathbf{0}$，它线性相关了！

---

### 4.2 维数（Dimension）

#### ① 严格定义
> [!note] 定义 4.2：有限维与无限维（Finite & Infinite Dimension）
> - 向量空间 $(\mathcal{X}, F)$ 称为 **$n$ 维（$n > 0$）**，如果：
>   1. 存在一组包含 $n$ 个线性无关向量的集合；**且**
>   2. 任意包含 $n+1$ 个或更多向量的集合都**必定线性相关**。
> - 如果对任意正整数 $n > 0$，都能找到至少 $n$ 个线性无关的向量，则称 $(\mathcal{X}, F)$ 是**无限维（Infinite Dimensional）**。
> - **特例约定**：只包含零向量的零子空间 $\{\mathbf{0}\}$ 的维数规定为 **$0$**。

等价地，**维数 = 空间中任意一组基所含向量的个数（基的基数 Cardinality）**（所有基的大小一定相同）。

| 向量空间 $(\mathcal{X}, F)$ | 维数 $\dim(\mathcal{X}, F)$ | 直观解释 |
|---|---|---|
| $(F^n, F)$ | $n$ | 需要 $n$ 个坐标分量 |
| $(\mathbb{C}^n, \mathbb{R})$ | $2n$ | 每个复数需要实部、虚部 2 个实数描述 |
| $(\mathcal{P}(t), \mathbb{R})$ | $\infty$ | 多项式次数没有上限，$\{1, t, t^2, \dots\}$ 无限长 |
| $(\mathbb{R}, \mathbb{Q})$ | $\infty$ | 烧脑反直觉案例！仅用有理数线性组合，需要无穷多个基底才能覆盖所有无理数（且这种基无法显式写出） |

---

### 4.3 两大基石定理（完整证明，一步不跳）

> [!note] 定理 4.1：满员即成基（Part 1 Theorem 2.31）
> 设 $(\mathcal{X}, F)$ 是 $n$ 维向量空间。那么**任意 $n$ 个线性无关的向量，都自动构成 $\mathcal{X}$ 的一组基**！（不需要再费劲去证张成！）

**一步不跳的完整证明**：
设 $\{v_1, \dots, v_n\}$ 在 $(\mathcal{X}, F)$ 中线性无关。根据基的定义，只需补证它张成整个 $\mathcal{X}$，即：对任意给定的 $x \in \mathcal{X}$，都能找到 $\alpha_1, \dots, \alpha_n \in F$ 使得 $x = \alpha_1 v_1 + \cdots + \alpha_n v_n$。
1. 把 $x$ 加进来组成新集合 $\{x, v_1, \dots, v_n\}$，它一共有 $n+1$ 个向量。
2. 因为 $\dim(\mathcal{X}) = n$，按维数定义，任何 $n+1$ 个向量都**必定线性相关**！
3. 所以必然存在**不全为零**的标量 $\beta_0, \beta_1, \dots, \beta_n \in F$，使得：
   $$\beta_0 x + \beta_1 v_1 + \cdots + \beta_n v_n = \mathbf{0}$$
4. **核心断言（Claim 2.32）：$\beta_0 \neq 0$**。
   *用反证法*：假设 $\beta_0 = 0$，那上式就变成 $\beta_1 v_1 + \cdots + \beta_n v_n = \mathbf{0}$。由于 $\beta_0, \beta_1, \dots, \beta_n$ 不全为零且 $\beta_0 = 0$，说明 $\beta_1, \dots, \beta_n$ 中必有至少一个非零——这与“$\{v_1, \dots, v_n\}$ 线性无关”直接矛盾！所以 $\beta_0$ 绝不可能等于 $0$。
5. 既然 $\beta_0 \neq 0$ 且 $F$ 是**域**（公理 7 保证存在乘法逆元 $\beta_0^{-1}$！），两边同乘 $\beta_0^{-1}$ 并移项：
   $$x = \left(-\frac{\beta_1}{\beta_0}\right) v_1 + \left(-\frac{\beta_2}{\beta_0}\right) v_2 + \cdots + \left(-\frac{\beta_n}{\beta_0}\right) v_n$$
   令 $\alpha_i := -\frac{\beta_i}{\beta_0} \in F$，可见任意 $x$ 都在 $\operatorname{span}\{v_1, \dots, v_n\}$ 中！证毕。$\square$

---

> [!note] 定理 4.2：坐标唯一性定理（Uniqueness of Coordinates）
> 设 $\{v_1, \dots, v_n\}$ 是向量空间 $(\mathcal{X}, F)$ 的一组基。那么对任意 $x \in \mathcal{X}$，存在**唯一**的一组标量系数 $\alpha_1, \dots, \alpha_n \in F$，使得
> $$x = \alpha_1 v_1 + \alpha_2 v_2 + \cdots + \alpha_n v_n$$

**一步不跳的完整证明**：
- **存在性（Existence）**：因为基满足 $\operatorname{span}\{v_1, \dots, v_n\} = \mathcal{X}$，所以至少存在一组系数。
- **唯一性（Uniqueness）**：假设存在两组系数都能表示 $x$：
  $$x = \alpha_1 v_1 + \cdots + \alpha_n v_n = \alpha_1' v_1 + \cdots + \alpha_n' v_n$$
  两式相减，利用向量空间的分配律合并同类项：
  $$(\alpha_1 - \alpha_1') v_1 + (\alpha_2 - \alpha_2') v_2 + \cdots + (\alpha_n - \alpha_n') v_n = \mathbf{0}$$
  因为 $\{v_1, \dots, v_n\}$ **线性无关**，所有系数必须同时为零：
  $$\alpha_1 - \alpha_1' = 0,\ \alpha_2 - \alpha_2' = 0,\ \dots,\ \alpha_n - \alpha_n' = 0 \implies \alpha_i = \alpha_i'\ (\forall i)$$
  故坐标表示绝对唯一！$\square$

---

## 5. 向量坐标表示、基变换与线性算子（Representations, Change of Basis & Linear Operators）

### 5.1 向量的坐标表示（Vector Representation）与同构

#### ① 为什么发明这个概念？
计算机不懂什么是“抽象的箭头”“抽象的多项式”或“物理空间里的一个姿态”——计算机只认识**一列数字（数组）**！
定理 4.2 告诉我们：一旦选定一组基 $v = \{v_1, \dots, v_n\}$，空间里的**任何**对象 $x$ 都可以唯一地拆成 $n$ 个数 $\alpha_1, \dots, \alpha_n$。把这 $n$ 个数竖着排成一列，抽象向量就瞬间变成了计算机能算的列向量！

#### ② 严格定义
> [!note] 定义 5.1：向量关于基的表示（Representation of a Vector）
> 设 $v := \{v_1, \dots, v_n\}$ 是 $(\mathcal{X}, F)$ 的一组基，向量 $x \in \mathcal{X}$ 唯一展开为 $x = \alpha_1 v_1 + \cdots + \alpha_n v_n$。定义列向量
> $$[x]_v := \begin{bmatrix}\alpha_1 \\ \alpha_2 \\ \vdots \\ \alpha_n\end{bmatrix} \in F^n$$
> 为 $x$ **关于基 $v$ 的表示 / 坐标（Representation / Coordinates with respect to $v$）**。

**核心洞察（同构 Isomorphism）**：选定基 $v$ 之后，任何 $n$ 维抽象向量空间 $(\mathcal{X}, F)$ 都与标准列向量空间 $(F^n, F)$ 一一对应、运算完全同步（记作 $(\mathcal{X}, F) \xrightarrow{v} (F^n, F)$）。**宇宙万物，一旦选了基，都有坐标！**

> [!example] 例题 5.1：把一个 $2\times 2$ 矩阵翻译成 $\mathbb{R}^4$ 坐标！（Part 2 Slide 4 补全）
> 设 $F = \mathbb{R}, \mathcal{X} = \mathbb{R}^{2\times 2}$，求矩阵 $x = \begin{bmatrix}2 & 3 \\ 5 & 8\end{bmatrix}$ 关于以下基 $w = \{w_1, w_2, w_3, w_4\}$ 的坐标表示 $[x]_w$：
> $$w_1 = \begin{bmatrix}1 & 0 \\ 0 & 0\end{bmatrix},\quad w_2 = \begin{bmatrix}0 & 1 \\ 1 & 0\end{bmatrix},\quad w_3 = \begin{bmatrix}0 & 1 \\ -1 & 1\end{bmatrix},\quad w_4 = \begin{bmatrix}0 & 0 \\ 0 & 1\end{bmatrix}$$
>
> **一步不跳的手算过程**：
> 设 $x = \alpha_1 w_1 + \alpha_2 w_2 + \alpha_3 w_3 + \alpha_4 w_4$，按位置展开：
> $$\begin{bmatrix}2 & 3 \\ 5 & 8\end{bmatrix} = \begin{bmatrix}\alpha_1 & 0 \\ 0 & 0\end{bmatrix} + \begin{bmatrix}0 & \alpha_2 \\ \alpha_2 & 0\end{bmatrix} + \begin{bmatrix}0 & \alpha_3 \\ -\alpha_3 & \alpha_3\end{bmatrix} + \begin{bmatrix}0 & 0 \\ 0 & \alpha_4\end{bmatrix} = \begin{bmatrix}\alpha_1 & \alpha_2 + \alpha_3 \\ \alpha_2 - \alpha_3 & \alpha_3 + \alpha_4\end{bmatrix}$$
> 逐元素建立 4 个方程：
> 1. 左上角：$\alpha_1 = 2$；
> 2. 右上角与左下角联立：$\begin{cases}\alpha_2 + \alpha_3 = 3 \\ \alpha_2 - \alpha_3 = 5\end{cases}$，两式相加得 $2\alpha_2 = 8 \implies \alpha_2 = 4$，代回得 $\alpha_3 = 3 - 4 = -1$；
> 3. 右下角：$\alpha_3 + \alpha_4 = 8 \implies -1 + \alpha_4 = 8 \implies \alpha_4 = 9$。
>
> **验算**：$2\begin{bmatrix}1&0\\0&0\end{bmatrix} + 4\begin{bmatrix}0&1\\1&0\end{bmatrix} - 1\begin{bmatrix}0&1\\-1&1\end{bmatrix} + 9\begin{bmatrix}0&0\\0&1\end{bmatrix} = \begin{bmatrix}2 & 4-1 \\ 4+1 & -1+9\end{bmatrix} = \begin{bmatrix}2 & 3 \\ 5 & 8\end{bmatrix}$ ✅。
> **最终答案**：
> $$[x]_w = \begin{bmatrix}2 \\ 4 \\ -1 \\ 9\end{bmatrix} \in \mathbb{R}^4$$

---

### 5.2 基变换（Change of Basis）与基变换矩阵 $P$

#### ① 为什么发明这个概念？
同一个物理目标（比如桌上的苹果 $x$），**苹果本身纹丝不动**，但在“世界坐标系 $u$”下读数是 $[x]_u$，在“机械臂摄像头坐标系 $\bar{u}$”下读数是 $[x]_{\bar{u}}$。
问题来了：**已知苹果在旧坐标系 $u$ 下的读数 $[x]_u$，怎么快速算出它在新坐标系 $\bar{u}$ 下的读数 $[x]_{\bar{u}}$？**

> [!info]- 🔧 前置知识速补：矩阵乘法与 $2\times 2$ 矩阵求逆
> 1. **矩阵乘列向量（最重要的“列视角”）**：
>    若矩阵 $P = \begin{bmatrix}P_1 & P_2 & \cdots & P_n\end{bmatrix}$（每一列是一个列向量 $P_i$），乘以列向量 $\alpha = \begin{bmatrix}\alpha_1 \\ \vdots \\ \alpha_n\end{bmatrix}$，结果正好是**用 $\alpha$ 的分量对 $P$ 的各列做线性组合**！
>    $$P\alpha = \begin{bmatrix}P_1 & P_2 & \cdots & P_n\end{bmatrix}\begin{bmatrix}\alpha_1 \\ \alpha_2 \\ \vdots \\ \alpha_n\end{bmatrix} = \alpha_1 P_1 + \alpha_2 P_2 + \cdots + \alpha_n P_n$$
>    *(请死死记住这个公式！本讲所有定理证明都靠这一行！)*
> 2. **一般矩阵乘法**：若 $A$ 是 $m\times k$，$B$ 是 $k\times n$，则 $(AB)_{ij} = \sum_{r=1}^{k} A_{ir} B_{rj}$（$A$ 的第 $i$ 行点乘 $B$ 的第 $j$ 列）。
> 3. **单位矩阵 $I$（Identity Matrix）**：主对角线全是 $1$、其余全是 $0$ 的方阵，满足 $AI = IA = A$。
> 4. **逆矩阵 $P^{-1}$（Inverse Matrix）**：若方阵 $P$ 存在方阵 $Q$ 满足 $PQ = QP = I$，则 $P$ **可逆（Invertible）**，$Q = P^{-1}$。
>    **$2\times 2$ 求逆秒杀公式**（当 $ad - bc \neq 0$ 时）：
>    $$\begin{bmatrix}a & b \\ c & d\end{bmatrix}^{-1} = \frac{1}{ad - bc}\begin{bmatrix}d & -b \\ -c & a\end{bmatrix}$$
>    *(口诀：主对角线互换，副对角线变号，再除以行列式 $ad-bc$！)*

#### ② 基变换定理与完整推导（Part 2 Theorem 2.40）
> [!note] 定理 5.1：基变换矩阵（Change-of-Basis Matrix）
> 设 $u = \{u_1, \dots, u_n\}$ 和 $\bar{u} = \{\bar{u}_1, \dots, \bar{u}_n\}$ 是 $(\mathcal{X}, F)$ 的两组基。那么存在一个可逆矩阵 $P \in F^{n\times n}$，使得对所有 $x \in \mathcal{X}$ 都有：
> $$[x]_{\bar{u}} = P\,[x]_u$$
> 其中矩阵 $P = \begin{bmatrix}P_1 & P_2 & \cdots & P_n\end{bmatrix}$ 的**第 $i$ 列是旧基向量 $u_i$ 在新基 $\bar{u}$ 下的坐标**：
> $$P_i := [u_i]_{\bar{u}} \in F^n$$
>
> 对称地，反向变换矩阵 $\bar{P} = \begin{bmatrix}\bar{P}_1 & \cdots & \bar{P}_n\end{bmatrix}$ 的第 $i$ 列是**新基向量 $\bar{u}_i$ 在旧基 $u$ 下的坐标** $\bar{P}_i := [\bar{u}_i]_u$，满足 $[x]_u = \bar{P}[x]_{\bar{u}}$，且互为逆矩阵：
> $$P\bar{P} = \bar{P}P = I \iff \bar{P} = P^{-1}$$

**一步不跳的完整证明**：
设 $x$ 在两组基下的坐标分别为 $\alpha := [x]_u$ 和 $\bar{\alpha} := [x]_{\bar{u}}$，即：

$$
x = \sum_{i=1}^{n} \alpha_i u_i = \sum_{i=1}^{n} \bar{\alpha}_i \bar{u}_i
$$

1. 对 $x = \sum_{i=1}^{n} \alpha_i u_i$ 两边同时取“关于 $\bar{u}$ 的坐标”（因为取坐标运算保持加法和数乘）：

   $$
   \bar{\alpha} = [x]_{\bar{u}} = \left[\sum_{i=1}^{n} \alpha_i u_i\right]_{\bar{u}} = \sum_{i=1}^{n} \alpha_i \underbrace{[u_i]_{\bar{u}}}_{P_i} = \sum_{i=1}^{n} \alpha_i P_i = P\alpha = P[x]_u \tag{1}
   $$

2. 同理，对 $x = \sum_{i=1}^{n} \bar{\alpha}_i \bar{u}_i$ 两边同时取“关于 $u$ 的坐标”：

   $$
   \alpha = [x]_u = \left[\sum_{i=1}^{n} \bar{\alpha}_i \bar{u}_i\right]_u = \sum_{i=1}^{n} \bar{\alpha}_i \underbrace{[\bar{u}_i]_u}_{\bar{P}_i} = \bar{P}\bar{\alpha} = \bar{P}[x]_{\bar{u}} \tag{2}
   $$

3. 把 (1) 代入 (2)，得 $\alpha = \bar{P}P\alpha$；把 (2) 代入 (1)，得 $\bar{\alpha} = P\bar{P}\bar{\alpha}$。因为这对空间中**任意** $x$（即任意 $\alpha, \bar{\alpha} \in F^n$）都成立，必有 $\bar{P}P = P\bar{P} = I$，即 $\bar{P} = P^{-1}$！$\square$

> [!tip] 超好用计算秘诀（死记不翻车）
> 计算 $P$ 和 $\bar{P}$ 时，**挑一眼就能看出来的那一个先写出来**（通常是把复杂基写成标准自然基的组合，即 $\bar{P}$），然后直接**求逆**得到另一个！

#### ③ 实战演练 1：完美解答开篇 2D 坐标系旋转热身题！（Part 1 Slide 3 & Part 2 Slide 6）
> [!example] 例题 5.2：绕 $z$ 轴旋转 $\theta$ 角的坐标变换
> **题目**：右手坐标系 $XYZ$ 绕 $z$ 轴逆时针旋转角度 $\theta$ 得到新坐标系 $X'Y'Z'$。已知点 $P$ 在旧坐标系 $XYZ$ 下坐标为 $[P]_u = \begin{bmatrix}x \\ y \\ z\end{bmatrix}$，求它在新坐标系 $X'Y'Z'$ 下的坐标 $[P]_{\bar{u}} = \begin{bmatrix}x' \\ y' \\ z'\end{bmatrix}$。
>
> **用基变换定理 3 步秒杀**：
> 1. **写出新基在旧基下的坐标（一眼看出来，先求 $\bar{P}$）**：
>    - 新 $x'$ 轴单位向量 $\bar{u}_1$ 与旧 $x$ 轴夹角 $\theta$：$\bar{u}_1 = \cos\theta\, u_1 + \sin\theta\, u_2 \implies [\bar{u}_1]_u = \begin{bmatrix}\cos\theta \\ \sin\theta \\ 0\end{bmatrix}$；
>    - 新 $y'$ 轴单位向量 $\bar{u}_2$ 指向第二象限（与旧 $y$ 轴偏左 $\theta$）：$\bar{u}_2 = -\sin\theta\, u_1 + \cos\theta\, u_2 \implies [\bar{u}_2]_u = \begin{bmatrix}-\sin\theta \\ \cos\theta \\ 0\end{bmatrix}$；
>    - $z'$ 轴未动：$\bar{u}_3 = u_3 \implies [\bar{u}_3]_u = \begin{bmatrix}0 \\ 0 \\ 1\end{bmatrix}$。
>    拼成矩阵 $\bar{P}$：
>    $$\bar{P} = \begin{bmatrix}\cos\theta & -\sin\theta & 0 \\ \sin\theta & \cos\theta & 0 \\ 0 & 0 & 1\end{bmatrix}$$
> 2. **求逆得 $P = \bar{P}^{-1}$**：
>    用 $2\times 2$ 求逆公式算左上块，行列式 $\cos^2\theta - (-\sin^2\theta) = \cos^2\theta + \sin^2\theta = 1$！所以逆矩阵正好等于转置：
>    $$P = \bar{P}^{-1} = \begin{bmatrix}\cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1\end{bmatrix}$$
> 3. **计算新坐标 $[P]_{\bar{u}} = P[P]_u$**：
>    $$\begin{bmatrix}x' \\ y' \\ z'\end{bmatrix} = \begin{bmatrix}\cos\theta & \sin\theta & 0 \\ -\sin\theta & \cos\theta & 0 \\ 0 & 0 & 1\end{bmatrix}\begin{bmatrix}x \\ y \\ z\end{bmatrix} = \begin{bmatrix}x\cos\theta + y\sin\theta \\ -x\sin\theta + y\cos\theta \\ z\end{bmatrix}$$
> **物理验算**：假设 $\theta = 90^\circ$（新 $x'$ 轴正好转到了旧 $y$ 轴的位置），取点 $P = (0, 1, 0)$。直觉上它现在就在新 $x'$ 轴正方向 1 单位处，坐标应为 $(1, 0, 0)$。代入公式：$x' = 0\cdot 0 + 1\cdot 1 = 1$，$y' = -0\cdot 1 + 1\cdot 0 = 0$，$z'=0$，完美吻合！✅
>
> 🔗 **机器人伏笔**：这里的 $\bar{P}$ 就是 [Lecture 5 机器人运动学](/posts/air5023/05-robot-kinematics/) 中的旋转矩阵 ${}^0 R_1 = R_z(\theta)$，而 $P = {}^1 R_0 = ({}^0 R_1)^\top$！为什么旋转矩阵反过来就是转置？本质就是因为基变换的逆矩阵 $\bar{P}^{-1} = P$！

#### ④ 实战演练 2：矩阵空间的基变换（Part 2 Example 2.41 补全）
> [!example] 例题 5.3：求 $\mathbb{R}^{2\times 2}$ 中两组基的基变换矩阵 $P$ 和 $\bar{P}$
> 给定自然基 $u = \left\{\begin{bmatrix}1&0\\0&0\end{bmatrix}, \begin{bmatrix}0&1\\0&0\end{bmatrix}, \begin{bmatrix}0&0\\1&0\end{bmatrix}, \begin{bmatrix}0&0\\0&1\end{bmatrix}\right\}$，和新基 $\bar{u} = \left\{\begin{bmatrix}1&0\\0&0\end{bmatrix}, \begin{bmatrix}0&1\\1&0\end{bmatrix}, \begin{bmatrix}0&1\\-1&0\end{bmatrix}, \begin{bmatrix}0&0\\0&1\end{bmatrix}\right\}$。
>
> **解答**：
> 1. **先求好算的 $\bar{P}$**（把 $\bar{u}_i$ 写成 $u_1, u_2, u_3, u_4$ 的线性组合，一眼读出系数）：
>    - $\bar{u}_1 = 1\cdot u_1 \implies \bar{P}_1 = [1, 0, 0, 0]^\top$
>    - $\bar{u}_2 = 1\cdot u_2 + 1\cdot u_3 \implies \bar{P}_2 = [0, 1, 1, 0]^\top$
>    - $\bar{u}_3 = 1\cdot u_2 - 1\cdot u_3 \implies \bar{P}_3 = [0, 1, -1, 0]^\top$
>    - $\bar{u}_4 = 1\cdot u_4 \implies \bar{P}_4 = [0, 0, 0, 1]^\top$
>    $$\bar{P} = \begin{bmatrix}1 & 0 & 0 & 0 \\ 0 & 1 & 1 & 0 \\ 0 & 1 & -1 & 0 \\ 0 & 0 & 0 & 1\end{bmatrix}$$
> 2. **求逆得 $P = \bar{P}^{-1}$**：
>    $\bar{P}$ 是分块对角矩阵，左上和右下都是 $1$，只需要求中间 $2\times 2$ 块 $\begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix}$ 的逆：
>    行列式 $= 1\cdot(-1) - 1\cdot 1 = -2$，故逆为 $\frac{1}{-2}\begin{bmatrix}-1 & -1 \\ -1 & 1\end{bmatrix} = \begin{bmatrix}\frac{1}{2} & \frac{1}{2} \\ \frac{1}{2} & -\frac{1}{2}\end{bmatrix}$。于是：
>    $$P = \bar{P}^{-1} = \begin{bmatrix}1 & 0 & 0 & 0 \\ 0 & \frac{1}{2} & \frac{1}{2} & 0 \\ 0 & \frac{1}{2} & -\frac{1}{2} & 0 \\ 0 & 0 & 0 & 1\end{bmatrix}$$
>    *(验算：$P\bar{P} = I_4$ ✅)*

---

### 5.3 线性算子（Linear Operators）

#### ① 为什么发明这个概念？
向量空间是静态的“舞台”，我们还需要“动作（函数/映射）”把一个向量变成另一个向量（比如：旋转一个物体、把关节角速度映射成末端线速度、对轨迹多项式求导得到速度多项式）。
如果一个动作非常乖巧——**“先组合再动作”和“先动作再组合”结果一模一样**——我们就称它为**线性算子（Linear Operator）**。

#### ② 严格定义
> [!note] 定义 5.2：线性算子（Linear Operator）
> 设 $(\mathcal{X}, F)$ 和 $(\mathcal{Y}, F)$ 是**同一个域 $F$ 上**的两个向量空间。映射 $L : \mathcal{X} \to \mathcal{Y}$ 称为**线性算子**，如果对所有 $x, z \in \mathcal{X}$ 和 $\alpha, \beta \in F$，都有：
> $$L(\alpha x + \beta z) = \alpha L(x) + \beta L(z)$$
> 这等价于同时满足两条：
> - **可加性（Additivity）**：$L(x + z) = L(x) + L(z)$；
> - **齐次性（Homogeneity）**：$L(\alpha x) = \alpha L(x)$。

**两个经典例子（Part 2 Slide 10）**：
1. **矩阵乘法**：$L : F^m \to F^n,\ L(x) = Ax$（$A \in F^{n\times m}$）。因为 $A(\alpha x + \beta z) = \alpha Ax + \beta Az$，它是线性算子。
2. **微积分求导**：设 $\mathcal{X} = \mathcal{Y} = \{\text{次数} \le 3 \text{的实多项式}\}$，定义 $L(p) := \frac{d}{dt} p(t)$。由微积分求导法则 $\frac{d}{dt}(\alpha p + \beta q) = \alpha \frac{dp}{dt} + \beta \frac{dq}{dt}$，**求导本身也是一个线性算子！**

---

### 5.4 线性算子的矩阵表示（Matrix Representation of a Linear Operator）

#### ① 核心直觉：为什么“知道了基的去向，就知道了全世界”？
因为线性算子 $L$ 保持线性组合！任何输入向量 $x$ 都可以拆成基的线性组合 $x = \alpha_1 u_1 + \cdots + \alpha_m u_m$，于是：
$$L(x) = \alpha_1 L(u_1) + \cdots + \alpha_m L(u_m)$$
也就是说：**你只要告诉我每个基向量 $u_i$ 被 $L$ 扔到了哪里（$L(u_i)$），我就自动知道宇宙中所有向量被 $L$ 扔到了哪里！** 把每个 $L(u_i)$ 在目标空间的坐标竖着排成一列，拼起来的表格，就是大名鼎鼎的**矩阵表示 $A$**！

#### ② 严格定义、构造定理与完整证明（Part 2 Slides 11–12）
> [!note] 定义与定理 5.2：线性算子的矩阵表示（Matrix Representation）
> 设 $L : \mathcal{X} \to \mathcal{Y}$ 是有限维向量空间间的线性算子，选定输入空间 $\mathcal{X}$ 的基 $u = \{u_1, \dots, u_m\}$ 和输出空间 $\mathcal{Y}$ 的基 $v = \{v_1, \dots, v_n\}$。
> 存在唯一的 $n \times m$ 矩阵 $A$，使得对所有 $x \in \mathcal{X}$ 有：
> $$[L(x)]_v = A\,[x]_u$$
> 且矩阵 $A = \begin{bmatrix}A_1 & A_2 & \cdots & A_m\end{bmatrix}$ 的**第 $i$ 列，就是把输入基向量 $u_i$ 送进 $L$ 之后，结果在输出基 $v$ 下的坐标**：
> $$A_i := [L(u_i)]_v \in F^n \qquad (1 \le i \le m)$$

**一步不跳的完整证明**：
任取 $x \in \mathcal{X}$，写作 $x = \alpha_1 u_1 + \cdots + \alpha_m u_m$，即 $[x]_u = [\alpha_1, \dots, \alpha_m]^\top$。
1. 利用 $L$ 的线性性：
   $$L(x) = L(\alpha_1 u_1 + \cdots + \alpha_m u_m) = \alpha_1 L(u_1) + \cdots + \alpha_m L(u_m)$$
2. 两边取关于输出基 $v$ 的坐标（取坐标也是线性的）：
   $$[L(x)]_v = \left[\sum_{i=1}^{m} \alpha_i L(u_i)\right]_v = \sum_{i=1}^{m} \alpha_i \underbrace{[L(u_i)]_v}_{A_i} = \alpha_1 A_1 + \cdots + \alpha_m A_m = \begin{bmatrix}A_1 & \cdots & A_m\end{bmatrix}\begin{bmatrix}\alpha_1 \\ \vdots \\ \alpha_m\end{bmatrix} = A\,[x]_u \qquad \square$$

> [!tip] 超级统一视角（Part 2 Slide 16 命题）：基变换 = 恒等算子的矩阵表示！
> 如果取 $\mathcal{Y} = \mathcal{X}$，且线性算子 $L$ 是**什么都不干的恒等算子（Identity Operator）** $L(x) := \operatorname{Id}(x) := x$，输入用旧基 $u$、输出用新基 $v$，那么：
> $$[L(x)]_v = A[x]_u \iff [x]_v = A[x]_u \iff A = P$$
> 这揭示了基变换的本质：**基变换就是在同一个向量空间里，把“什么都没干”这件事换了套坐标系来记账！**

#### ③ 一步不跳的手算大例题（Part 2 Slides 13–15 + 勘误 + 相似公式双重验证）

> [!example] 例题 5.4：同一个线性算子 $L$ 在不同基下的矩阵表示
> 设 $(\mathcal{X}, F) = (\mathbb{R}^2, \mathbb{R})$，线性算子 $L : \mathbb{R}^2 \to \mathbb{R}^2$ 满足：
> $$L(e_1) = 3e_1 + 4e_2, \qquad L(e_2) = -e_1 + 6e_2$$
> 其中 $e_1 = \begin{bmatrix}1\\0\end{bmatrix}, e_2 = \begin{bmatrix}0\\1\end{bmatrix}$ 是自然基。
> - **(a)** 求 $L$ 关于自然基 $u = \{e_1, e_2\}$ 的矩阵表示 $A$。
> - **(b)** 求 $L$ 关于新基 $\bar{u} = \{v_1, v_2\}$ 的矩阵表示 $\bar{A}$，其中 $v_1 = e_1 + e_2 = \begin{bmatrix}1\\1\end{bmatrix}$，$v_2 = 3e_1 - 4e_2 = \begin{bmatrix}3\\-4\end{bmatrix}$。
>
> ---
> **解答 (a)**：直接把 $L(e_1)$ 和 $L(e_2)$ 在自然基下的坐标竖着拼起来：
> $$[L(e_1)]_u = \begin{bmatrix}3 \\ 4\end{bmatrix}, \quad [L(e_2)]_u = \begin{bmatrix}-1 \\ 6\end{bmatrix} \implies A = \begin{bmatrix}3 & -1 \\ 4 & 6\end{bmatrix}$$
>
> ---
> **解答 (b) — 方法一：按定义逐列硬算（最踏实，一步不跳）**
>
> **第 1 步**：先用线性性算出 $L(v_1)$ 和 $L(v_2)$（先用自然基表示）：
> $$L(v_1) = L(e_1 + e_2) = L(e_1) + L(e_2) = (3e_1 + 4e_2) + (-e_1 + 6e_2) = 2e_1 + 10e_2 = \begin{bmatrix}2 \\ 10\end{bmatrix}$$
> $$L(v_2) = L(3e_1 - 4e_2) = 3L(e_1) - 4L(e_2) = 3(3e_1 + 4e_2) - 4(-e_1 + 6e_2) = (9+4)e_1 + (12-24)e_2 = 13e_1 - 12e_2 = \begin{bmatrix}13 \\ -12\end{bmatrix}$$
>
> **第 2 步**：把 $L(v_1)$ 翻译成新基 $\{v_1, v_2\}$ 的坐标，即求 $\bar{A}$ 的第 1 列 $\begin{bmatrix}\bar{a}_{11} \\ \bar{a}_{21}\end{bmatrix}$：
> $$\begin{bmatrix}2 \\ 10\end{bmatrix} = \bar{a}_{11}\begin{bmatrix}1 \\ 1\end{bmatrix} + \bar{a}_{21}\begin{bmatrix}3 \\ -4\end{bmatrix} = \underbrace{\begin{bmatrix}1 & 3 \\ 1 & -4\end{bmatrix}}_{M}\begin{bmatrix}\bar{a}_{11} \\ \bar{a}_{21}\end{bmatrix}$$
> 算出 $M$ 的逆矩阵：$\det(M) = 1\cdot(-4) - 3\cdot 1 = -7$，所以
> $$M^{-1} = \frac{1}{-7}\begin{bmatrix}-4 & -3 \\ -1 & 1\end{bmatrix} = \frac{1}{7}\begin{bmatrix}4 & 3 \\ 1 & -1\end{bmatrix}$$
> 两边左乘 $M^{-1}$：
> $$\begin{bmatrix}\bar{a}_{11} \\ \bar{a}_{21}\end{bmatrix} = \frac{1}{7}\begin{bmatrix}4 & 3 \\ 1 & -1\end{bmatrix}\begin{bmatrix}2 \\ 10\end{bmatrix} = \frac{1}{7}\begin{bmatrix}4\times 2 + 3\times 10 \\ 1\times 2 + (-1)\times 10\end{bmatrix} = \frac{1}{7}\begin{bmatrix}38 \\ -8\end{bmatrix}$$
> *(⚠️ **课件勘误提醒**：Part 2 Slide 15（PDF p.17）在中间步骤把 $\bar{a}_{21}$ 误印成了 $\bar{a}_{12}$，且把 $-8$ 误印成了 $-18$，但最后拼出来的 $\bar{A}$ 矩阵写回了正确的 $-8$！这里已修正。)*
>
> **第 3 步**：同理求 $\bar{A}$ 的第 2 列 $\begin{bmatrix}\bar{a}_{12} \\ \bar{a}_{22}\end{bmatrix}$：
> $$\begin{bmatrix}\bar{a}_{12} \\ \bar{a}_{22}\end{bmatrix} = M^{-1}\begin{bmatrix}13 \\ -12\end{bmatrix} = \frac{1}{7}\begin{bmatrix}4 & 3 \\ 1 & -1\end{bmatrix}\begin{bmatrix}13 \\ -12\end{bmatrix} = \frac{1}{7}\begin{bmatrix}52 - 36 \\ 13 + 12\end{bmatrix} = \frac{1}{7}\begin{bmatrix}16 \\ 25\end{bmatrix}$$
> **拼成最终矩阵**：
> $$\bar{A} = \frac{1}{7}\begin{bmatrix}38 & 16 \\ -8 & 25\end{bmatrix}$$
>
> ---
> **解答 (b) — 方法二：直接用基变换相似公式秒杀！**
> 注意 $M = \bar{P} = \begin{bmatrix}[v_1]_u & [v_2]_u\end{bmatrix} = \begin{bmatrix}1 & 3 \\ 1 & -4\end{bmatrix}$ 正好满足 $[x]_u = \bar{P}[x]_{\bar{u}}$，而 $P = \bar{P}^{-1} = \frac{1}{7}\begin{bmatrix}4 & 3 \\ 1 & -1\end{bmatrix}$ 满足 $[x]_{\bar{u}} = P[x]_u$。
> 于是：
> $$[L(x)]_{\bar{u}} = P\,[L(x)]_u = P A\,[x]_u = P A P^{-1}\,[x]_{\bar{u}} \implies \bar{A} = P A P^{-1} = \bar{P}^{-1} A \bar{P}$$
> 代入矩阵连乘验算：
> $$\bar{A} = \frac{1}{7}\begin{bmatrix}4 & 3 \\ 1 & -1\end{bmatrix}\begin{bmatrix}3 & -1 \\ 4 & 6\end{bmatrix}\begin{bmatrix}1 & 3 \\ 1 & -4\end{bmatrix} = \frac{1}{7}\begin{bmatrix}24 & 14 \\ -1 & -7\end{bmatrix}\begin{bmatrix}1 & 3 \\ 1 & -4\end{bmatrix} = \frac{1}{7}\begin{bmatrix}38 & 16 \\ -8 & 25\end{bmatrix}$$
> **体检双保险（迹与行列式不变性）**：
> - 迹（主对角线之和）：$\operatorname{tr}(A) = 3 + 6 = 9$，$\operatorname{tr}(\bar{A}) = \frac{38+25}{7} = \frac{63}{7} = 9$ ✅；
> - 行列式：$\det(A) = 18 - (-4) = 22$，$\det(\bar{A}) = \frac{38\times 25 - 16\times(-8)}{49} = \frac{950 + 128}{49} = \frac{1078}{49} = 22$ ✅！

> [!tip] 哲学金句：矩阵不是变换本身，只是变换在某套坐标系下的“影子”！
> 上面例题中，$A$ 和 $\bar{A}$ 看起来数字完全不同，但它们描述的是**同一个线性算子 $L$**！这直接引出了下一节的**相似矩阵（Similar Matrices）**与**对角化（Diagonalization）**——既然换一套基能让矩阵变身，那我们能不能挑一套**最爽的基**，把丑陋的稠密矩阵变成只有对角线有数的**对角矩阵**？能！这套最爽的基，就是**特征向量**！

---

## 6. 特征值、特征向量与对角化（Eigenvalues, Eigenvectors & Diagonalization）

### 6.1 几何直觉与定义

#### ① 为什么发明这个概念？（Part 2 Slide 20 — DR_CAN 经典图解）
当你用一个方阵 $A$ 去乘平面上的一个向量 $v$（即对 $v$ 施加线性变换），绝大多数向量都会既被**掰歪方向**、又被**拉长缩短**。
比如取矩阵 $A = \begin{bmatrix}1 & 1 \\ 4 & -2\end{bmatrix}$：
- 随便拿个向量 $v_1 = \begin{bmatrix}1 \\ 2\end{bmatrix}$，算一下 $Av_1 = \begin{bmatrix}1\times 1 + 1\times 2 \\ 4\times 1 + (-2)\times 2\end{bmatrix} = \begin{bmatrix}3 \\ 0\end{bmatrix}$——原本斜指第一象限，结果被拍平到了 $x$ 轴上，方向彻底歪了！
- 但如果你挑中了神奇的向量 $v_2 = \begin{bmatrix}1 \\ 1\end{bmatrix}$，算一下 $Av_2 = \begin{bmatrix}1\times 1 + 1\times 1 \\ 4\times 1 + (-2)\times 1\end{bmatrix} = \begin{bmatrix}2 \\ 2\end{bmatrix} = 2\begin{bmatrix}1 \\ 1\end{bmatrix} = 2v_2$——**它还在原来那条直线上！方向没歪，仅仅长度被拉长了 $2$ 倍！**

这种“经过变换后**方向保持在同一直线上**（最多反向或缩放）的特殊非零向量”，就是矩阵 $A$ 的**特征向量（Eigenvector）**；而那个缩放倍数 $\lambda$（可以为负，表示反向；甚至可以为复数），就是对应的**特征值（Eigenvalue）**！

#### ② 严格定义
> [!note] 定义 6.1：特征值与特征向量（Eigenvalue & Eigenvector）
> 设 $A$ 是 $n\times n$ 复矩阵（当然也包含实矩阵）。标量 $\lambda \in \mathbb{C}$ 称为 $A$ 的**特征值（Eigenvalue，常简写为 e-value）**，如果存在**非零向量** $v \in \mathbb{C}^n$（$v \neq \mathbf{0}$）使得：
> $$Av = \lambda v$$
> 任何满足该式的非零向量 $v$ 都称为属于 $\lambda$ 的**特征向量（Eigenvector，简写为 e-vector）**。

*(为什么要强调 $v \neq \mathbf{0}$？因为如果允许 $v = \mathbf{0}$，那么对任意 $\lambda$ 都有 $A\mathbf{0} = \lambda\mathbf{0}$，那所有数都成了特征值，毫无意义！)*

---

### 6.2 如何手算特征值与特征向量？

> [!info]- 🔧 前置知识速补：行列式 $\det$ 与零空间 $\operatorname{null}(M)$
> 1. **行列式（Determinant）怎么算？**
>    - $2\times 2$ 矩阵：$\det\begin{bmatrix}a & b \\ c & d\end{bmatrix} = \begin{vmatrix}a & b \\ c & d\end{vmatrix} = ad - bc$（主对角线积减副对角线积）。
>    - $3\times 3$ 矩阵（按第一行展开）：
>      $$\det\begin{bmatrix}a & b & c \\ d & e & f \\ g & h & i\end{bmatrix} = a(ei-fh) - b(di-fg) + c(dh-eg)$$
>    - **核心几何/代数意义**：齐次线性方程组 $Mv = \mathbf{0}$ 存在**非零解** $v \neq \mathbf{0}$ $\iff$ $M$ 把空间压扁了（不可逆） $\iff$ **$\det(M) = 0$**！
> 2. **零空间（Null Space）是什么？**
>    矩阵 $M$ 的零空间定义为所有被 $M$ 映射成零向量的解的集合：
>    $$\operatorname{null}(M) := \{v \mid Mv = \mathbf{0}\}$$
>    $\operatorname{null}(M)$ 是一个子空间，它的维数 $\dim\operatorname{null}(M)$ 就是方程 $Mv = \mathbf{0}$ 的**基础解系个数（自由变量的个数）**！

**两步标准解法**：
1. **求特征值**：把 $Av = \lambda v$ 移项写成 $(\lambda I - A)v = \mathbf{0}$（或 $(A - \lambda I)v = \mathbf{0}$）。要让它有**非零解** $v \neq \mathbf{0}$，等价于系数矩阵行列式为零：
   $$\exists\, v \neq \mathbf{0}\ \text{s.t.}\ Av = \lambda v \iff \exists\, v \neq \mathbf{0}\ \text{s.t.}\ (\lambda I - A)v = \mathbf{0} \iff \det(\lambda I - A) = 0$$
2. **求特征向量**：把每个解出来的 $\lambda_i$ 逐一代回方程 $(A - \lambda_i I)v = \mathbf{0}$，解出非零解即可。

> [!warning] 易错警报：特征向量不唯一！
> 如果 $v$ 是特征向量，那么对任意非零标量 $\alpha \neq 0$，都有 $A(\alpha v) = \alpha Av = \alpha \lambda v = \lambda(\alpha v)$，所以 **$\alpha v$ 也是特征向量**（整条直线上的非零点都是）！真正唯一的是由它们（加上零向量）张成的**特征空间（Eigenspace）** $\operatorname{null}(A - \lambda I)$。

---

### 6.3 两大经典手算例题（实特征值 & 复特征值）

> [!example] 例题 6.1：实特征值完整手算（Part 2 Slides 21–22 — DR_CAN 案例）
> 求 $A = \begin{bmatrix}1 & 1 \\ 4 & -2\end{bmatrix}$ 的全部特征值与特征向量。
>
> **第 1 步：解特征方程 $\det(A - \lambda I) = 0$**
> $$\det\begin{bmatrix}1-\lambda & 1 \\ 4 & -2-\lambda\end{bmatrix} = (1-\lambda)(-2-\lambda) - 1\times 4 = (-2 - \lambda + 2\lambda + \lambda^2) - 4 = \lambda^2 + \lambda - 6 = 0$$
> 十字相乘因式分解：$(\lambda - 2)(\lambda + 3) = 0$，得两个相异实特征值：
> $$\lambda_1 = 2, \qquad \lambda_2 = -3$$
>
> **第 2 步：代回求特征向量**
> - **当 $\lambda_1 = 2$ 时**：解 $(A - 2I)v_1 = \mathbf{0}$：
>   $$\begin{bmatrix}1-2 & 1 \\ 4 & -2-2\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}-1 & 1 \\ 4 & -4\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}0 \\ 0\end{bmatrix}$$
>   两行其实是同一个方程 $-x_1 + x_2 = 0 \implies x_1 = x_2$。任取 $x_1 = 1$，得 $x_2 = 1$，故取特征向量：
>   $$v_1 = \begin{bmatrix}1 \\ 1\end{bmatrix}$$
> - **当 $\lambda_2 = -3$ 时**：解 $(A - (-3)I)v_2 = \mathbf{0}$：
>   $$\begin{bmatrix}1+3 & 1 \\ 4 & -2+3\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}4 & 1 \\ 4 & 1\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}0 \\ 0\end{bmatrix}$$
>   即 $4x_1 + x_2 = 0 \implies x_2 = -4x_1$。任取 $x_1 = 1$，得 $x_2 = -4$，故取特征向量：
>   $$v_2 = \begin{bmatrix}1 \\ -4\end{bmatrix}$$
> *(快速验算：$Av_2 = \begin{bmatrix}1 & 1\\4 & -2\end{bmatrix}\begin{bmatrix}1\\-4\end{bmatrix} = \begin{bmatrix}-3\\12\end{bmatrix} = -3\begin{bmatrix}1\\-4\end{bmatrix}$ ✅)*

> [!example] 例题 6.2：纯实矩阵也会冒出复特征值！（Part 2 Slide 19 — $90^\circ$ 旋转矩阵）
> 求 $A = \begin{bmatrix}0 & 1 \\ -1 & 0\end{bmatrix}$ 的特征值与特征向量。
>
> **第 1 步：求特征值**
> $$\det(\lambda I - A) = \det\begin{bmatrix}\lambda & -1 \\ 1 & \lambda\end{bmatrix} = \lambda^2 - (-1)(1) = \lambda^2 + 1 = 0 \implies \lambda_1 = j,\quad \lambda_2 = -j$$
>
> **第 2 步：求特征向量**
> - **当 $\lambda_1 = j$ 时**：解 $(A - jI)v_1 = \mathbf{0}$：
>   $$\begin{bmatrix}-j & 1 \\ -1 & -j\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}0 \\ 0\end{bmatrix}$$
>   看第一行：$-jx_1 + x_2 = 0 \implies x_2 = jx_1$。（顺便验证第二行：$-x_1 - j(jx_1) = -x_1 + x_1 = 0$，完全一致！）取 $x_1 = 1$，得：
>   $$v_1 = \begin{bmatrix}1 \\ j\end{bmatrix}$$
> - **当 $\lambda_2 = -j$ 时**：同理第一行 $jx_1 + x_2 = 0 \implies x_2 = -jx_1$，取 $x_1 = 1$，得：
>   $$v_2 = \begin{bmatrix}1 \\ -j\end{bmatrix}$$
>
> **两大深刻启示**：
> 1. **几何解释**：把 $A$ 作用在 $e_1=[1,0]^\top$ 上得 $[0,-1]^\top$，作用在 $e_2=[0,1]^\top$ 上得 $[1,0]^\top$，可见 $A$ 是**顺时针旋转 $90^\circ$**！在实数二维平面上，任何非零箭头转 $90^\circ$ 后都不可能还停留在原直线上，所以**绝对不可能有实特征值**，只能到复数域 $\mathbb{C}$ 里找！
> 2. **共轭成对规律**：对于实矩阵，只要出现复特征值，特征值和对应的特征向量必定**共轭成对出现**（$\lambda_2 = \bar{\lambda}_1,\ v_2 = \bar{v}_1$）！

---

### 6.4 特征多项式、代数重数与几何重数

#### ① 严格定义（Part 2 Slide 26）
> [!note] 定义 6.2：特征多项式与两种重数
> - **特征多项式（Characteristic Polynomial）**：$\Delta(\lambda) := \det(\lambda I - A)$（是一个关于 $\lambda$ 的 $n$ 次多项式）。
> - **特征方程（Characteristic Equation）**：$\Delta(\lambda) = 0$。
>
> 由**代数基本定理（Fundamental Theorem of Algebra）**，任何 $n$ 次多项式在复数域 $\mathbb{C}$ 上必能完全分解为一次因子的乘积：
> $$\Delta(\lambda) = (\lambda - \lambda_1)^{m_1}(\lambda - \lambda_2)^{m_2}\cdots(\lambda - \lambda_p)^{m_p}$$
> 其中 $\lambda_1, \dots, \lambda_p$ 是互不相同的特征值：
> - **代数重数（Algebraic Multiplicity）** $m_i$：$\lambda_i$ 作为特征方程重根的**次方数**，满足 $m_1 + m_2 + \cdots + m_p = n$。
> - **几何重数（Geometric Multiplicity）** $\eta_i$：$\lambda_i$ 对应的特征空间的维数（即**最多能挑出几个线性无关的特征向量**）：
>   $$\eta_i := \dim \operatorname{null}(A - \lambda_i I)$$

#### ② 最核心的不等式：$1 \le \eta_i \le m_i$（用具体反例秒懂！）
**几何重数永远不能超过代数重数**：$1 \le \eta_i \le m_i$！
为什么会“缺斤少两”（$\eta_i < m_i$）？看下面这个极简 $2\times 2$ 剪切矩阵（**亏损矩阵 Defective Matrix**）：

> [!example] 例题 6.3：亲眼看见 $\eta < m$（为什么不是所有矩阵都能对角化？）
> 考察 $A = \begin{bmatrix}2 & 1 \\ 0 & 2\end{bmatrix}$。
> - 特征多项式：$\Delta(\lambda) = \det\begin{bmatrix}\lambda-2 & -1 \\ 0 & \lambda-2\end{bmatrix} = (\lambda - 2)^2 = 0$。
>   唯一的特征值 $\lambda_1 = 2$，它的**代数重数 $m_1 = 2$**（重根）。
> - 求特征向量：解 $(A - 2I)v = \begin{bmatrix}0 & 1 \\ 0 & 0\end{bmatrix}\begin{bmatrix}x_1 \\ x_2\end{bmatrix} = \begin{bmatrix}0 \\ 0\end{bmatrix} \implies x_2 = 0$，$x_1$ 任意。
>   所有特征向量都只是 $\begin{bmatrix}1 \\ 0\end{bmatrix}$ 的倍数！特征空间只是一条 1 维直线，所以**几何重数 $\eta_1 = \dim\operatorname{null}(A - 2I) = 1$**！
> - **结果**：$\eta_1 = 1 < m_1 = 2$！在 2 维空间里，它只凑得出 1 个线性无关的特征向量，**凑不齐一组基**，所以它**不能对角化**！

---

### 6.5 相异特征值定理（一步不跳的归纳法完整证明）

> [!note] 定理 6.1：相异特征值对应的特征向量线性无关（Part 2 Slide 27）
> 设 $A$ 是 $n\times n$ 实矩阵或复矩阵。如果它的 $n$ 个特征值 $\{\lambda_1, \dots, \lambda_n\}$ **两两互不相等**（$\lambda_i \neq \lambda_j$ 对所有 $i \neq j$），则对应的特征向量 $\{v_1, \dots, v_n\}$ 在 $(\mathbb{C}^n, \mathbb{C})$ 中**线性无关**。
>
> **等价重述**：由定理 4.1（满员即成基），此时 $\{v_1, \dots, v_n\}$ 构成 $(\mathbb{C}^n, \mathbb{C})$ 的一组**基**！

**一步不跳的数学归纳法证明**：
我们要证明对任意 $k \ge 1$，两两相异的特征值 $\lambda_1, \dots, \lambda_k$ 对应的特征向量 $v_1, \dots, v_k$ 线性无关。

1. **奠基步（Base Case, $k=1$）**：单个特征向量 $v_1 \neq \mathbf{0}$，显然线性无关（$c_1 v_1 = \mathbf{0} \implies c_1 = 0$）。
2. **归纳假设（Inductive Hypothesis）**：假设对 $k-1$ 个相异特征值，对应的 $\{v_1, \dots, v_{k-1}\}$ 线性无关。
3. **归纳递推（Inductive Step）**：设存在标量 $c_1, \dots, c_k \in \mathbb{C}$ 使得：
   $$
   c_1 v_1 + c_2 v_2 + \cdots + c_{k-1} v_{k-1} + c_k v_k = \mathbf{0} \tag{*}
   $$
   - **关键技巧**：在 $(*)$ 两边同时左乘矩阵 $(A - \lambda_k I)$！
   - 对每一项分别计算：$(A - \lambda_k I)v_i = Av_i - \lambda_k v_i = \lambda_i v_i - \lambda_k v_i = (\lambda_i - \lambda_k)v_i$。
   - **奇迹发生**：最后一项 $i = k$ 时，$(\lambda_k - \lambda_k)v_k = \mathbf{0}$，**$c_k v_k$ 凭空消失了**！式子变成：
     $$c_1(\lambda_1 - \lambda_k)v_1 + c_2(\lambda_2 - \lambda_k)v_2 + \cdots + c_{k-1}(\lambda_{k-1} - \lambda_k)v_{k-1} = \mathbf{0}$$
   - 由归纳假设，$\{v_1, \dots, v_{k-1}\}$ 线性无关，因此上面每一项的系数必须全为零：
     $$c_i(\lambda_i - \lambda_k) = 0 \qquad (i = 1, \dots, k-1)$$
   - 因为特征值**两两互不相等**，$\lambda_i - \lambda_k \neq 0$，两边一除立得：
     $$c_1 = c_2 = \cdots = c_{k-1} = 0$$
   - 最后代回原式 $(*)$，只剩 $c_k v_k = \mathbf{0}$；又因为特征向量 $v_k \neq \mathbf{0}$，故 $c_k = 0$！
   - 全部系数皆为零，故 $\{v_1, \dots, v_k\}$ 线性无关。由数学归纳法，定理对 $k = n$ 成立！$\square$

---

### 6.6 相似矩阵、对角化与状态空间解耦（机器人控制的灵魂！）

#### ① 严格定义与对角化定理（Part 2 Slide 28）
> [!note] 定义 6.3：相似矩阵（Similar Matrices）与完整特征向量集
> - 若存在可逆矩阵 $P \in \mathbb{C}^{n\times n}$ 使得 $B = P A P^{-1}$，则称 $A$ 和 $B$ **相似（Similar）**，$P$ 称为**相似矩阵（Similarity Matrix）**。（结合 5.4 节可知：$A$ 和 $B$ 其实是同一个线性算子在不同基下的矩阵表示！）
> - 若存在一组由 $A$ 的特征向量组成的 $(\mathbb{C}^n, \mathbb{C})$ 的基 $\{v_1, \dots, v_n\}$（满足 $Av_i = \lambda_i v_i$），则称 $A$ 拥有**完整特征向量集（Full Set of Eigenvectors）**。

> [!note] 定理 6.2：对角化充要条件（Diagonalization Theorem）
> $n\times n$ 矩阵 $A$ 拥有完整特征向量集 $\iff$ $A$ **相似于一个对角矩阵（Diagonal Matrix）** $\Lambda$（且对角线上的元素正好是 $A$ 的特征值）。
>
> **等价判别法**：$A$ 可对角化 $\iff$ 对每一个特征值 $\lambda_i$，都有 **$\eta_i = m_i$**（几何重数 = 代数重数）。
> *(充分不必要快捷条件：若 $n$ 个特征值两两相异，则必然可对角化！)*

**一步不跳的推导（Part 2 Slide 23 — DR_CAN 推导）**：
把 $n$ 个线性无关的特征向量拼成矩阵 $P = \begin{bmatrix}v_1 & v_2 & \cdots & v_n\end{bmatrix}$（因为列线性无关，由方阵性质 $P$ 必然可逆！）。计算 $AP$：

$$
AP = A\begin{bmatrix}v_1 & v_2 & \cdots & v_n\end{bmatrix} = \begin{bmatrix}Av_1 & Av_2 & \cdots & Av_n\end{bmatrix} = \begin{bmatrix}\lambda_1 v_1 & \lambda_2 v_2 & \cdots & \lambda_n v_n\end{bmatrix}
$$

把右边的缩放因子提出来写成右乘对角阵（按列乘法验证，完全相等！）：

$$
AP = \begin{bmatrix}v_1 & v_2 & \cdots & v_n\end{bmatrix}\begin{bmatrix}\lambda_1 & 0 & \cdots & 0 \\ 0 & \lambda_2 & \cdots & 0 \\ \vdots & \vdots & \ddots & \vdots \\ 0 & 0 & \cdots & \lambda_n\end{bmatrix} = P\Lambda
$$

两边同时左乘 $P^{-1}$（或右乘 $P^{-1}$），即得著名的**对角化公式**：

$$
P^{-1} A P = \Lambda \iff A = P \Lambda P^{-1}
$$

*(反过来，若 $P^{-1} A P = \Lambda$，则 $AP = P\Lambda$，逐列读出就是 $Av_i = \lambda_i v_i$，且 $P$ 可逆说明其列构成一组基。充分必要性同时证毕！$\square$)*

> [!tip] 为什么相似矩阵拥有完全相同的特征值？
> 设 $B = PAP^{-1}$，且 $Av = \lambda v$（$v \neq \mathbf{0}$）。令 $w = Pv$（因为 $P$ 可逆，$w \neq \mathbf{0}$），算一下：
> $$Bw = (PAP^{-1})(Pv) = PAv = P(\lambda v) = \lambda(Pv) = \lambda w$$
> 看！**特征值 $\lambda$ 一模一样**，只是特征向量跟着换了坐标变成 $Pv$！因此特征值、迹（特征值之和）、行列式（特征值之积）都是**相似不变量（Similarity Invariants）**。

#### ② 终极实战：用对角化瞬间解耦机器人状态空间微分方程！（Part 2 Slide 24 — 原笔记完全缺失的精华！）

> [!example] 例题 6.4：求解耦合线性微分方程组 $\dot{x} = Ax$（State-Space Decoupling）
> 机器人控制系统经常遇到两个状态变量互相纠缠（耦合 Coupled）的动力学方程：
> $$\begin{cases}\dfrac{dx_1}{dt} = x_1 + x_2 \\[6pt] \dfrac{dx_2}{dt} = 4x_1 - 2x_2\end{cases} \iff \dot{x} = \underbrace{\begin{bmatrix}1 & 1 \\ 4 & -2\end{bmatrix}}_{A} x$$
> 怎么求解析解 $x_1(t), x_2(t)$？
>
> **4 步解耦魔法**：
> 1. **找特征值和特征向量**（例题 6.1 已算好）：
>    $\lambda_1 = 2,\ v_1 = \begin{bmatrix}1\\1\end{bmatrix}$；$\lambda_2 = -3,\ v_2 = \begin{bmatrix}1\\-4\end{bmatrix}$。
>    拼成过渡矩阵 $P = \begin{bmatrix}1 & 1 \\ 1 & -4\end{bmatrix}$，对角阵 $\Lambda = \begin{bmatrix}2 & 0 \\ 0 & -3\end{bmatrix}$，满足 $P^{-1}AP = \Lambda$。
> 2. **做坐标变换（换到特征向量坐标系！）**：令 $x(t) = P y(t)$。因为 $P$ 是常数矩阵，求导得 $\dot{x} = P\dot{y}$。代入 $\dot{x} = Ax$：
>    $$P\dot{y} = APy \xrightarrow{\text{两边左乘 } P^{-1}} \dot{y} = (P^{-1}AP)y = \Lambda y$$
> 3. **瞬间解耦（Decoupled）！** 写开来，两个变量彻底不再互相打架：
>    $$\begin{bmatrix}\dot{y}_1 \\ \dot{y}_2\end{bmatrix} = \begin{bmatrix}2 & 0 \\ 0 & -3\end{bmatrix}\begin{bmatrix}y_1 \\ y_2\end{bmatrix} \implies \begin{cases}\dot{y}_1 = 2y_1 \implies y_1(t) = C_1 e^{2t} \\ \dot{y}_2 = -3y_2 \implies y_2(t) = C_2 e^{-3t}\end{cases}$$
>    *(其中 $C_1, C_2$ 由初始条件 $x(0)$ 决定。)*
> 4. **翻译回原坐标系 $x = Py$**：
>    $$x(t) = \begin{bmatrix}1 & 1 \\ 1 & -4\end{bmatrix}\begin{bmatrix}C_1 e^{2t} \\ C_2 e^{-3t}\end{bmatrix} = \begin{bmatrix}C_1 e^{2t} + C_2 e^{-3t} \\ C_1 e^{2t} - 4C_2 e^{-3t}\end{bmatrix}$$
>
> 🔗 **控制工程直觉爆发**：看解里的两个指数项！$\lambda_2 = -3 < 0$ 对应 $e^{-3t} \to 0$（**稳定衰减模态**），而 $\lambda_1 = +2 > 0$ 对应 $e^{2t} \to \infty$（**不稳定发散模态**——机器人要失控爆炸了！）。这就是为什么在现代控制理论里，**系统稳定的充要条件就是 $A$ 的所有特征值实部都严格小于 $0$**！

---

### 6.7 关键引理：$A^\top A$ 与 $AA^\top$ 的非零特征值（SVD 的大门！）

#### ① 为什么发明这个引理？
前面我们求特征值时，矩阵 $A$ 必须是**方阵（$n\times n$）**。但机器人里绝大多数矩阵都是**长方形的（$n\times m$）**——比如 6 关节机械臂的雅可比矩阵 $J \in \mathbb{R}^{6\times 7}$，或者高维图像/传感器数据矩阵！
长方形矩阵没法算特征值怎么办？把它和自己的转置 $A^\top$ 乘在一起！
- $A^\top A$ 是 $m\times m$ 的对称方阵；
- $AA^\top$ 是 $n\times n$ 的对称方阵。
它们大小明明不一样（比如一个 $1000\times 1000$，一个 $3\times 3$），却神奇地共享**一模一样的非零特征值**！

#### ② 严格陈述与补全版完整证明（Part 2 Slide 29）
> [!note] 引理 6.1：$A^\top A$ 与 $AA^\top$ 的非零特征值对应关系
> 设 $A$ 是 $n \times m$ 实矩阵，则：
> - 若 $\lambda \neq 0$ 是 $A^\top A$ 的非零特征值，对应特征向量为 $v$，则 $\lambda$ 也是 $AA^\top$ 的特征值，且对应特征向量为 **$Av$**；
> - 反之，若 $\lambda \neq 0$ 是 $AA^\top$ 的非零特征值，对应特征向量为 $u$，则 $\lambda$ 也是 $A^\top A$ 的特征值，且对应特征向量为 **$A^\top u$**。

**一步不跳的完整证明（补全原课件省略的非零检验！）**：
已知 $(A^\top A)v = \lambda v$，其中 $\lambda \neq 0$ 且 $v \neq \mathbf{0}$。
1. **在等式两边同时左乘 $A$**，利用矩阵乘法结合律重新打括号：
   $$A(A^\top A v) = A(\lambda v) \implies (AA^\top)(Av) = \lambda (Av)$$
2. **关键一步（检验 $Av \neq \mathbf{0}$！原课件省略但必须检查）**：
   要称 $Av$ 是 $AA^\top$ 的特征向量，必须确保 $Av \neq \mathbf{0}$！
   *反证法*：假如 $Av = \mathbf{0}$，两边左乘 $A^\top$ 得 $A^\top A v = A^\top \mathbf{0} = \mathbf{0}$；但题设 $A^\top A v = \lambda v$，由于 $\lambda \neq 0$ 且 $v \neq \mathbf{0}$，$\lambda v$ 绝不可能等于 $\mathbf{0}$！矛盾！因此必有 $Av \neq \mathbf{0}$。
3. 综上，$\lambda$ 是 $AA^\top$ 的特征值，且 $Av$ 是其对应的特征向量。反方向只需把 $A$ 与 $A^\top$ 互换，完全同理！$\blacksquare$

> [!warning] 为什么必须强调“非零”特征值？
> 如果 $A$ 是 $3\times 5$ 矩阵，那么 $AA^\top$ 是 $3\times 3$（总共只有 3 个特征值），而 $A^\top A$ 是 $5\times 5$（总共有 5 个特征值）。它们不可能所有特征值都一样——$A^\top A$ 至少比 $AA^\top$ 多出 $5-3=2$ 个**零特征值**！真正完全相等的，只是它们的**非零特征值**。
>
> 🔗 **伏笔直通 [Lecture 4 奇异值分解 (SVD)](/posts/air5023/04-matrix-decomposition-svd/)**：矩阵 $A$ 的奇异值 $\sigma_i$ 正是这些共享非零特征值的平方根 $\sigma_i = \sqrt{\lambda_i(A^\top A)}$，而左、右奇异向量 $u_i$ 与 $v_i$ 之间正是通过上面的 $Av_i = \sigma_i u_i$ 联系起来的！

---

### 6.8 矩阵的秩（Rank）

#### ① 为什么发明这个概念？
一个矩阵看起来有很多列（比如机械臂有 7 个关节，雅可比矩阵有 7 列），但其中可能有几列是冗余的（能被其他列线性表示）。**秩（Rank）**就是用来衡量矩阵里真正“货真价实、互不冗余的有效维度”到底有几个！

#### ② 严格定义与核心等式（Part 2 Slide 30）
> [!note] 定义 6.4：矩阵的秩（Rank）
> 设 $A$ 是 $n\times m$ 实矩阵或复矩阵。$A$ 的**秩（Rank）**，记作 $\operatorname{rank}(A)$，等于 $A$ 中**线性无关列的最大个数**（等价于 $A$ 的列空间维数）。

**核心结论**：
1. 对任意实矩阵 $A \in \mathbb{R}^{n\times m}$，以下四个秩永远相等：
   $$\operatorname{rank}(A) = \operatorname{rank}(A^\top A) = \operatorname{rank}(AA^\top) = \operatorname{rank}(A^\top)$$
   因此 $A^\top A$ 和 $AA^\top$ 拥有**相同个数的非零特征值**。
2. 对可对角化方阵 $M$（特别是对称矩阵如 $A^\top A$ 和 $AA^\top$），**$\operatorname{rank}(M)$ 等于 $M$ 的非零特征值的个数（计入重数）**。

> [!warning] 严谨性补丁（比课件多想一步，考试绝不踩坑！）
> 课件 Slide 30 简写为“若 $M$ 是方阵，则 $\operatorname{rank}(M)$ 等于非零特征值个数”。
> **请务必小心这个隐藏前提**：该结论对**可对角化矩阵**（如实对称矩阵 $A^\top A, AA^\top$）**100% 成立**；但如果遇到**不可对角化的幂零矩阵**，比如 $M = \begin{bmatrix}0 & 1 \\ 0 & 0\end{bmatrix}$，它的特征值全是 $0$（非零特征值个数为 $0$），但它的第一列是零、第二列非零，所以 $\operatorname{rank}(M) = 1 \neq 0$！
> 真正无条件普适于**一切矩阵**的黄金等式是：**$\operatorname{rank}(A) =$ 非零奇异值的个数 $=$ 对称阵 $A^\top A$ 的非零特征值个数**！

🔗 **机器人伏笔**：在 [Lecture 6 逆运动学](/posts/air5023/06-inverse-kinematics/) 中，如果机械臂伸直了胳膊或者两个关节轴重合，雅可比矩阵 $J(q)$ 的列变得线性相关——发生**降秩（Rank Deficiency）**，这就是大名鼎鼎的**运动学奇异点（Kinematic Singularity）**！此时机器人在某个方向上瞬间“瘫痪”动不了。

---

## 7. 核心工程与机器人应用场景（Applications，Part 2 Slide 25）

本讲的抽象工具，正是下面三大支柱领域的发动机：

1. **主成分分析（Principal Component Analysis, PCA）**
   - 面对高维传感器/点云数据，把数据协方差矩阵 $C = \frac{1}{N} X^\top X$ 对角化，**最大特征值对应的特征向量**就是数据方差最大（信息最丰富）的主方向！扔掉小特征值对应的方向，就能实现无损感降维与去噪。
2. **图像处理与计算机视觉（Image Processing & Computer Vision）**
   - 一张灰度图本质上就是一个大矩阵（矩阵空间里的一个向量）。借助 $A^\top A$ 与 $AA^\top$ 的特征值（即 [Lecture 4 的 SVD](/posts/air5023/04-matrix-decomposition-svd/)），可以做图像低秩压缩、特征脸（Eigenfaces）人脸识别、相机位姿估计与三维重建。
3. **机器人控制（Robot Control）**
   - **稳定性与模态分析**：对线性化机器人动力学 $\dot{x} = Ax + Bu$，利用特征值对角化（例题 6.4）把复杂的多关节耦合系统解耦成独立的一维模态，特征值直接决定系统是收敛稳定、振荡、还是发散失控。
   - **能控性与能观性（Controllability & Observability）**：直接通过检验能控矩阵 $\mathcal{C} = [B\ AB\ \cdots\ A^{n-1}B]$ 是否**满秩（Full Rank）**，判断电机能否把机器人推到任意目标状态！

---

## 8. 速查表与易错点警报（Quick Reference & Common Pitfalls）

### 8.1 核心公式一页速查表

| 概念（中英双语） | 核心定义 / 判别公式 | 关键记忆点 |
|---|---|---|
| **域（Field）** | 7 条公理（封闭、交换、结合、分配、$0$ 与 $1$、加/乘逆元） | 检验先查“乘法交换律”和“非零乘法逆元” |
| **向量空间（Vector Space）** | $(\mathcal{X}, F)$ 满足 10 条公理 | 必须成对写明 $(\mathcal{X}, F)$；矩阵与函数都能当向量 |
| **子空间（Subspace）** | 非空且 $\forall v_1, v_2 \in Y, \alpha \in F: \alpha v_1 + v_2 \in Y$ | 第一秒先查 $\mathbf{0} \in Y$，再查加法与数乘封闭 |
| **线性无关（Linear Independence）** | $\sum \alpha_i v_i = \mathbf{0} \implies \alpha_1 = \cdots = \alpha_k = 0$ | 结果依赖标量域 $F$（如 $\{1,j\}$ 在 $\mathbb{R}$ vs $\mathbb{C}$） |
| **张成（Span）** | $\operatorname{span}\{S\} = \{\sum_{i=1}^n \alpha_i v_i\}$ | 必须是**有限和**；自动是子空间 |
| **基（Basis）** | 线性无关 **且** $\operatorname{span}\{B\} = \mathcal{X}$ | 等价于每个向量有**唯一**坐标表示 $[x]_B$ |
| **维数（Dimension）** | 任意一组基的元素个数 | $n$ 维空间中任意 $n$ 个线性无关向量必为基 |
| **基变换（Change of Basis）** | $[x]_{\bar{u}} = P[x]_u$，其中 $P_i = [u_i]_{\bar{u}}$，$\bar{P} = P^{-1}$ | 先求好写的那一个，再求逆得另一个 |
| **线性算子（Linear Operator）** | $L(\alpha x + \beta z) = \alpha L(x) + \beta L(z)$ | 矩阵乘法与求导都是线性算子 |
| **矩阵表示（Matrix Rep.）** | $[L(x)]_v = A[x]_u$，其中第 $i$ 列 $A_i = [L(u_i)]_v$ | 换基后变成相似矩阵 $\bar{A} = PAP^{-1}$ |
| **特征值 / 向量（Eigen-）** | $Av = \lambda v$（$v \neq \mathbf{0}$） $\iff \det(\lambda I - A) = 0$ | 特征向量不唯一（按比例缩放仍成立） |
| **代数 / 几何重数** | $m_i =$ 特征方程重根次数；$\eta_i = \dim\operatorname{null}(A-\lambda_i I)$ | 恒有 $1 \le \eta_i \le m_i$ |
| **对角化（Diagonalization）** | $A = P\Lambda P^{-1} \iff$ 拥有完整特征向量集 $\iff \forall i, \eta_i = m_i$ | $n$ 个特征值两两相异 $\implies$ 必可对角化 |
| **$A^\top A$ 与 $AA^\top$ 引理** | $\lambda \neq 0$ 是 $A^\top A$ 特征值($v$) $\iff$ 也是 $AA^\top$ 特征值($Av$) | 仅共享**非零**特征值；SVD 理论基石 |
| **秩（Rank）** | 线性无关列的最大个数；$\operatorname{rank}(A) = \operatorname{rank}(A^\top A) = \operatorname{rank}(AA^\top)$ | 对称阵的秩 $=$ 非零特征值个数 |

### 8.2 高频易错点红黑榜

| 常见误区 ❌ | 为什么错了？ | 正确避坑姿势 ✅ |
|---|---|---|
| 判断子空间只查 $\mathbf{0} \in Y$ | $\mathbf{0} \in Y$ 只是必要条件（反例：$Y=\{x \ge 0\}$ 含 $0$ 但不封闭） | 必须同时验证 $\alpha v_1 + v_2 \in Y$（加法+数乘封闭） |
| 把课件里的 $v^2$ 当成“$v$ 的平方” | ROB 501 讲义用上标给不同向量编号 | 记住上标是标签，自己写笔记建议用下标 $v_2$ |
| 不看域 $F$ 直接判线性无关或求维数 | $\{1,j\}$ 在 $\mathbb{R}$ 上无关（2维），在 $\mathbb{C}$ 上相关（1维） | 下笔前先圈出标量域 $F$ 是 $\mathbb{R}$ 还是 $\mathbb{C}$ |
| 以为泰勒展开说明 $e^t \in \operatorname{span}\{1,t,t^2,\dots\}$ | 泰勒级数是无穷和，而张成只允许**有限和** | 牢记线性组合永远是有限项求和 |
| 算基变换把 $P$ 和 $\bar{P}$ 方向搞反 | 忘了“列是旧基在新基下的坐标”还是反之 | 记住口诀：算 $[x]_{\bar{u}} = P[x]_u$ 时，$P$ 的列是 $[u_i]_{\bar{u}}$（**下标对消**：$\bar{u} \leftarrow u$ 吃掉 $u$） |
| 以为特征向量可以为零向量 $\mathbf{0}$ | $A\mathbf{0} = \lambda\mathbf{0}$ 对任何数都成立，会毁掉特征值定义 | 特征向量**必须非零**（但特征值 $\lambda$ **可以为 $0$**！） |
| 以为所有方阵都能对角化 | 重根时可能出现 $\eta_i < m_i$（如 $\begin{bmatrix}2&1\\0&2\end{bmatrix}$） | 必须检验每个特征值的 $\dim\operatorname{null}(A-\lambda_i I) = m_i$ |
| 以为 $A^\top A$ 和 $AA^\top$ 全部特征值相同 | 两者维度不同（$m\times m$ vs $n\times n$），零特征值个数不同 | 仅**非零特征值**完全相同 |
| 以为任意方阵的秩都等于非零特征值个数 | 幂零阵 $\begin{bmatrix}0&1\\0&0\end{bmatrix}$ 全是零特征值，但秩为 $1$ | 该结论仅保证对**可对角化矩阵**（如实对称阵）成立 |

---

## 9. 零基础自测思考题（Self-Check Quiz）

> [!faq]- 问题 1：集合 $Y = \left\{\begin{bmatrix}x_1 \\ x_2\end{bmatrix} \in \mathbb{R}^2 \;\middle|\; x_1 + x_2 = 1\right\}$ 是 $(\mathbb{R}^2, \mathbb{R})$ 的子空间吗？那如果改成 $x_1 + x_2 = 0$ 呢？
> **解析**：
> - **$x_1 + x_2 = 1$：不是！** 第一秒查零向量：代入 $\begin{bmatrix}0\\0\end{bmatrix}$ 得 $0 + 0 = 0 \neq 1$，零向量都不在里面，立刻淘汰！（几何上它是一条不经过原点的直线。）
> - **$x_1 + x_2 = 0$：是！** 首先 $\begin{bmatrix}0\\0\end{bmatrix}$ 满足 $0+0=0$；其次任取 $u=\begin{bmatrix}u_1\\u_2\end{bmatrix}, v=\begin{bmatrix}v_1\\v_2\end{bmatrix} \in Y$ 和 $\alpha \in \mathbb{R}$，向量 $\alpha u + v$ 的两分量之和为 $(\alpha u_1 + v_1) + (\alpha u_2 + v_2) = \alpha(u_1+u_2) + (v_1+v_2) = \alpha\cdot 0 + 0 = 0$，仍在 $Y$ 中，故为子空间！

> [!faq]- 问题 2：为什么 $\dim(\mathbb{C}^3, \mathbb{C}) = 3$，而 $\dim(\mathbb{C}^3, \mathbb{R}) = 6$？请写出一组 $(\mathbb{C}^3, \mathbb{R})$ 的基。
> **解析**：
> - 当标量域是 $\mathbb{C}$ 时，一个复标量自带实部和虚部，只需 3 个基向量 $\{e_1, e_2, e_3\}$ 就能凑出任意 $\begin{bmatrix}z_1\\z_2\\z_3\end{bmatrix} = z_1 e_1 + z_2 e_2 + z_3 e_3$，故维数为 $3$。
> - 当标量域收紧为 $\mathbb{R}$ 时，系数只能取实数，每个复分量 $z_k = a_k + b_k j$ 必须拆成两个实数自由度 $a_k e_k + b_k (j e_k)$，所以需要 $6$ 个线性无关的基向量：
>   $$\{e_1,\ e_2,\ e_3,\ j e_1,\ j e_2,\ j e_3\}$$
>   因此维数是 $2 \times 3 = 6$！

> [!faq]- 问题 3：已知平面上新基 $\bar{u}_1 = \begin{bmatrix}1 \\ 1\end{bmatrix}, \bar{u}_2 = \begin{bmatrix}1 \\ -1\end{bmatrix}$，点 $x$ 在自然基 $u = \{e_1, e_2\}$ 下的坐标是 $[x]_u = \begin{bmatrix}4 \\ 2\end{bmatrix}$。求基变换矩阵 $P$ 和新坐标 $[x]_{\bar{u}}$。
> **解析**：
> 1. 先写出好算的 $\bar{P} = \begin{bmatrix}[\bar{u}_1]_u & [\bar{u}_2]_u\end{bmatrix} = \begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix}$。
> 2. 求逆得 $P = \bar{P}^{-1} = \frac{1}{-2}\begin{bmatrix}-1 & -1 \\ -1 & 1\end{bmatrix} = \frac{1}{2}\begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix}$。
> 3. 算新坐标：$[x]_{\bar{u}} = P[x]_u = \frac{1}{2}\begin{bmatrix}1 & 1 \\ 1 & -1\end{bmatrix}\begin{bmatrix}4 \\ 2\end{bmatrix} = \frac{1}{2}\begin{bmatrix}6 \\ 2\end{bmatrix} = \begin{bmatrix}3 \\ 1\end{bmatrix}$。
> **验算**：$3\bar{u}_1 + 1\bar{u}_2 = 3\begin{bmatrix}1\\1\end{bmatrix} + 1\begin{bmatrix}1\\-1\end{bmatrix} = \begin{bmatrix}4\\2\end{bmatrix} = [x]_u$ ✅！

> [!faq]- 问题 4：判断矩阵 $B = \begin{bmatrix}3 & 1 \\ 0 & 3\end{bmatrix}$ 和 $C = \begin{bmatrix}3 & 0 \\ 0 & 3\end{bmatrix}$ 哪一个可对角化？它们是否相似？
> **解析**：
> - 两者特征多项式都是 $(\lambda - 3)^2 = 0$，唯一特征值 $\lambda = 3$ 的代数重数均为 $m = 2$。
> - 对 $C = 3I$：$C - 3I = \mathbf{0}$，任何二维向量都是它的特征向量，故几何重数 $\eta = \dim(\mathbb{R}^2) = 2 = m$，**可对角化**（它本来就已经是对角阵！）。
> - 对 $B$：$B - 3I = \begin{bmatrix}0 & 1 \\ 0 & 0\end{bmatrix}$，方程 $x_2 = 0$ 只有 1 个自由变量，故几何重数 $\eta = 1 < m = 2$，**不可对角化**！
> - **它们不相似！** 假如 $B$ 和 $C$ 相似，就会有 $B = P(3I)P^{-1} = 3PIP^{-1} = 3I = C$，矛盾！可见“特征多项式相同”并不足以保证矩阵相似。

> [!faq]- 问题 5：设 $A = \begin{bmatrix}1 & 2 & 0 \\ 0 & 0 & 3\end{bmatrix} \in \mathbb{R}^{2\times 3}$。不用算 $3\times 3$ 行列式，你能秒说出 $A^\top A$ 的全部 3 个特征值吗？
> **解析**：
> 利用 **引理 6.1**（挑小的那个算！）——先算 $2\times 2$ 的 $AA^\top$：
> $$AA^\top = \begin{bmatrix}1 & 2 & 0 \\ 0 & 0 & 3\end{bmatrix}\begin{bmatrix}1 & 0 \\ 2 & 0 \\ 0 & 3\end{bmatrix} = \begin{bmatrix}1^2+2^2 & 0 \\ 0 & 3^2\end{bmatrix} = \begin{bmatrix}5 & 0 \\ 0 & 9\end{bmatrix}$$
> 一眼看出 $AA^\top$ 的非零特征值是 $5$ 和 $9$！
> 由引理 6.1，$3\times 3$ 矩阵 $A^\top A$ 必有完全相同的非零特征值 $5$ 和 $9$；而 $\operatorname{rank}(A^\top A) = \operatorname{rank}(A) = 2$，所以剩下的第 3 个特征值必然是 $0$！
> 答案：$A^\top A$ 的全部特征值为 **$\{9,\ 5,\ 0\}$**！（这就是算 SVD 时的核心省力技巧！）

---

## 10. 中英双语核心术语表（Glossary）

| 英文术语（English Term） | 中文术语 | 一句话大白话解释 |
|---|---|---|
| Field | 域 | 能像实数一样自由做加减乘除（除以非零数）的标量集合，满足 7 条公理 |
| Scalar | 标量 | 来自域 $F$ 中的“纯数字”，用来缩放向量 |
| Vector Space / Linear Space | 向量空间 / 线性空间 | 只要元素支持“加法”和“数乘”且满足 10 条公理的抽象舞台 |
| Subspace | 子空间 | 向量空间里自带原点、且对加法和数乘封闭的“迷你空间” |
| Linear Combination | 线性组合 | 把有限个向量各自乘上标量再加起来的结果 |
| Linearly Independent | 线性无关 | 向量组里“谁也替代不了谁”，凑出零向量只能让所有系数全为 $0$ |
| Linearly Dependent | 线性相关 | 向量组里有冗余，至少存在一个向量能被其余向量线性凑出来 |
| Span | 张成 | 一组向量通过所有有限线性组合能“够得着”的全部区域 |
| Basis | 基 | 既线性无关又能张成整个空间的“刚刚好”坐标系骨架 |
| Natural / Canonical Basis | 自然基 / 标准基 | 仅有一个分量为 $1$、其余全为 $0$ 的最朴素单位坐标轴 $\{e_1,\dots,e_n\}$ |
| Dimension | 维数 | 空间中任意一组基所含向量的个数（独立自由度的数量） |
| Vector Representation / Coordinates | 向量表示 / 坐标 | 选定基之后，把抽象向量唯一翻译成的列数字 $[x]_v$ |
| Change of Basis Matrix | 基变换矩阵 | 把同一向量从旧基坐标翻译成新基坐标的转换矩阵 $P$（$[x]_{\bar{u}} = P[x]_u$） |
| Linear Operator | 线性算子 | 保持加法和数乘（先组合再映射 $=$ 先映射再组合）的向量空间映射 $L$ |
| Matrix Representation | 矩阵表示 | 选定输入和输出基后，用来记录线性算子动作的矩阵 $A$（第 $i$ 列为 $[L(u_i)]_v$） |
| Identity Operator | 恒等算子 | 把每个向量原封不动映回自己的算子 $\operatorname{Id}(x)=x$，其矩阵表示即基变换矩阵 |
| Eigenvalue / Eigenvector | 特征值 / 特征向量 | 在变换 $A$ 下方向不变（留在同一直线上）的非零向量 $v$ 及其缩放倍数 $\lambda$ |
| Eigenspace | 特征空间 | 属于同一特征值 $\lambda$ 的所有特征向量加零向量组成的子空间 $\operatorname{null}(A-\lambda I)$ |
| Characteristic Polynomial | 特征多项式 | 用来求特征值的 $n$ 次多项式 $\Delta(\lambda) = \det(\lambda I - A)$ |
| Algebraic Multiplicity | 代数重数 | 特征值 $\lambda_i$ 在特征方程 $\Delta(\lambda)=0$ 中作为重根出现的次数 $m_i$ |
| Geometric Multiplicity | 几何重数 | 特征值 $\lambda_i$ 对应特征空间的维数 $\eta_i = \dim\operatorname{null}(A-\lambda_i I)$，恒满足 $\eta_i \le m_i$ |
| Similar Matrices | 相似矩阵 | 满足 $B = PAP^{-1}$ 的矩阵，本质是同一线性算子在不同基下的不同写法 |
| Diagonalization | 对角化 | 找到由特征向量组成的基把矩阵化为对角阵 $P^{-1}AP=\Lambda$，实现系统解耦 |
| Null Space | 零空间 | 所有被矩阵 $M$ 压缩成零向量的解构成的集合 $\operatorname{null}(M)=\{v \mid Mv=\mathbf{0}\}$ |
| Rank | 秩 | 矩阵中线性无关列的最大个数，衡量真正有效的独立信息维度 |
