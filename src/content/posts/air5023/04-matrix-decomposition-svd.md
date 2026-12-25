---
title: "Lecture 4: Matrix Decomposition, Spectral Decomposition and SVD"
published: 2026-09-05
description: "LU、QR、Cholesky / LDLᵀ、谱分解与奇异值分解（SVD）的推导、几何意义与低秩近似应用。"
tags: ["AIR5023","AIR6023","LinearAlgebra","MatrixDecomposition","LU","QR","Cholesky","SpectralDecomposition","SVD","RoboticsMath"]
category: "课程笔记"
series: "AIR5023 机器人数学基础"
seriesOrder: 4
hideInHome: true
draft: false
---
[📚 课程总览](/posts/air5023/00-course-index/) | 上一讲：[Lecture 3 线性代数 II](/posts/air5023/03-linear-algebra-ii/) | 下一讲：[Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/)

---

# Lecture 4 — 矩阵分解、谱分解与奇异值分解（Matrix Decomposition, Spectral Decomposition and SVD）

> [!abstract] 本讲定位与前置约定
> - **课程信息**：CUHK(SZ) AIR5023 / AIR6023 *Math Fundamentals for Robotics*（Prof. Xiaoqiang JI），涵盖 *Lecture 4 Part 1: Matrix Decomposition*（40 页）与 *Part 2: Spectral and SVD*（30 页）。
> - **符号约定**：实向量内积记作 $\langle x, y \rangle = x^{\top} y$；欧几里得范数（长度）记作 $\|x\| = \sqrt{\langle x, x \rangle}$；课件中的 `e-value` / `e-vector` 分别是 **特征值（Eigenvalue）** 与 **特征向量（Eigenvector）** 的缩写。
> - **零基础阅读提示**：本讲假设你刚刚学完 [Lecture 2](/posts/air5023/02-linear-algebra-i/)（矩阵乘法、行列式、秩、特征值）和 [Lecture 3](/posts/air5023/03-linear-algebra-ii/)（内积、正交性、Gram–Schmidt 正交化），**从未亲手算过任何矩阵分解**。每一节都会按「为什么需要 → 零基础前置速补 → 严格定理与维度 → 一步不跳手算例题 → 机器人关联与避坑」的节奏带你彻底打通。

---

## 1. 为什么要做矩阵分解？（Why Matrix Decomposition?）

### 1.1 直觉类比：矩阵界的“质因数分解”

小学学整数时，遇到大数 $360$，直接做除法、求最大公约数或开平方都很麻烦；可一旦把它做质因数分解写成 $360 = 2^3 \times 3^2 \times 5$，它的所有“基因信息”（能被谁整除、是不是完全平方数）瞬间一目了然。

**矩阵分解（Matrix Decomposition / Factorization）** 干的就是一模一样的事：把一个结构复杂、密密麻麻的普通矩阵 $A$，拆成**几个结构极其简单的特殊矩阵的乘积**（比如三角矩阵、对角矩阵、正交矩阵）。

### 1.2 矩阵分解的四大工程价值

课件（Part 1, p. 3）把矩阵分解的核心动机精炼为四句话：

1. **计算更快（makes computing with faster）**：直接求矩阵逆 $A^{-1}$ 耗时且易出错；拆成三角矩阵或对角矩阵后，只需简单的“逐行代入”或“对角线直接取倒数”。
2. **处理更容易（makes working with easier）**：三角矩阵、对角矩阵、**正交矩阵（Orthogonal Matrix）** 都拥有成熟且数值极其稳定的现成算法。
3. **暴露核心性质（exposes important properties of）**：矩阵的秩（Rank）、行列式（Determinant）、正定性（Definiteness）、特征值（Eigenvalues）、奇异值（Singular Values）在分解后直接写在脸上。
4. **几何更好懂（makes understanding easier）**：把一个“看不清怎么扭曲空间”的复杂线性变换，拆解成“先旋转 $\to$ 再沿坐标轴拉伸 $\to$ 再旋转”这样肉眼可见的基本动作。

### 1.3 全讲全景地图：五种分解如何分工

本讲介绍线性代数与机器人学中最核心的五大分解，它们各自针对不同“长相”的矩阵：

- **求方程 / 算最小二乘的主力双雄**：
  - **LU 分解（LU Decomposition）**：$A = LU$（适用非奇异方阵）——**高斯消元法（Gaussian Elimination）** 的矩阵形态，专治“固定 $A$、反复换右边 $b$ 解 $Ax=b$”。
  - **QR 分解（QR Decomposition）**：$A = QR$（适用列满秩长方形矩阵）——**格拉姆–施密特正交化（Gram–Schmidt Process）** 的矩阵形态，专治超定方程的**最小二乘问题（Least Squares Problem）**，数值极其稳定。
- **对称与正定矩阵的豪华专线**：
  - **Cholesky 分解（Cholesky Decomposition）**：$A = LL^{\top}$（适用**对称正定矩阵（Symmetric Positive Definite, SPD）**）——LU 的超级加速特例，计算量和存储量直接减半。
  - **谱分解（Spectral Decomposition）**：$S = Q \Lambda Q^{\top}$（适用实对称方阵）——用互相垂直的特征向量搭建“天然坐标系”，让矩阵变成纯缩放。
- **无视形状与条件的终极万能钥匙**：
  - **奇异值分解（Singular Value Decomposition, SVD）**：$A = U \Sigma V^{\top}$（适用**任意 $m \times n$ 矩阵**）——只要是个矩阵就能分！是图像压缩、数据降维、机器人伪逆与奇异点分析的终极武器。

---

## 2. LU 分解（LU Decomposition）——高斯消元的矩阵化身

### 2.1 为什么需要 LU 分解？

在机器人动力学仿真或实时控制中，我们经常要解线性方程组 $Ax = b$。假如每次都对增广矩阵 $[A \mid b]$ 重新做一次高斯消元，或者硬算 $A^{-1}b$：
- 当矩阵 $A$（由机器人连杆几何或刚度决定）**保持不变**，而右端向量 $b$（外力、传感器观测）**在每个控制周期（比如每秒 1000 次）都在变化**时，重复做高斯消元的代价是每次 $O(m^3)$，计算机很快就会卡死。
- 如果预先花一次 $O(m^3)$ 的代价把 $A$ 分解成 $A = LU$（下三角 $\times$ 上三角），以后每换一个新的 $b$，只需做两次极其简单的“逐行代入”，耗时骤降至 $O(m^2)$——这就是著名的 **“一次分解，反复复用（Factor Once, Solve Many Times）”**。

> [!info]- 🔧 前置知识速补：上/下三角矩阵与初等变换矩阵
> 1. **下三角矩阵（Lower Triangular Matrix, $L$）**：主对角线**右上方**的所有元素全为 $0$（形如“楼梯左下实心、右上全空”）。如果主对角线元素全为 $1$，则称为**单位下三角矩阵（Unit Lower Triangular Matrix）**。
> 2. **上三角矩阵（Upper Triangular Matrix, $U$）**：主对角线**左下方**的所有元素全为 $0$（形如“右上实心、左下全空”）。
> 3. **为什么三角矩阵好解？** 看看这个方程组：
>    $$
>    \begin{cases}
>    l_{11} y_1 = b_1 \\
>    l_{21} y_1 + l_{22} y_2 = b_2 \\
>    l_{31} y_1 + l_{32} y_2 + l_{33} y_3 = b_3
>    \end{cases}
>    $$
>    第一行直接算出 $y_1$；把 $y_1$ 代入第二行直接算出 $y_2$；再代入第三行直接算出 $y_3$！全程零消元、零求逆，像剥洋葱一样一层层解开。
> 4. **初等行变换矩阵（Elementary Matrix, $E$）**：给单位矩阵 $I$ 做一次“把第 $i$ 行的 $c$ 倍加到第 $j$ 行”的操作，得到的矩阵就是 $E$。用 $E$ **左乘**任意矩阵 $A$，就等价于对 $A$ 做同样的行变换！
>    - 例如，把 $3\times 3$ 矩阵的第 1 行乘以 $-2$ 加到第 2 行，对应的初等矩阵是：
>      $$
>      E = \begin{bmatrix} 1 & 0 & 0 \\ -2 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
>      $$
>    - 它的逆矩阵 $E^{-1}$ 代表“撤销刚才的操作”（即把第 1 行乘以 $+2$ 加回第 2 行），所以**只需要把非对角元素取反号**：
>      $$
>      E^{-1} = \begin{bmatrix} 1 & 0 & 0 \\ +2 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}
>      $$

### 2.2 严格定理与维度/条件拆解

> [!note] 定理 2.1（LU 分解定理，Part 1 p. 5）
> 设 $A \in \mathbb{R}^{m \times m}$ 是一个 **$m \times m$ 的非奇异方阵（Nonsingular Square Matrix，即可逆方阵）**。若高斯消元过程中不发生行交换，则存在一个 $m \times m$ 的**下三角矩阵（Lower Triangular Matrix）** $L$ 和一个 $m \times m$ 的**上三角矩阵（Upper Triangular Matrix）** $U$，使得：
>
> $$
> A = LU
> $$
>
> 其中：
>
> $$
> L = \begin{bmatrix} l_{11} & 0 & \cdots & 0 \\ l_{21} & l_{22} & \cdots & 0 \\ \vdots & \vdots & \ddots & \vdots \\ l_{m1} & l_{m2} & \cdots & l_{mm} \end{bmatrix}, \qquad
> U = \begin{bmatrix} u_{11} & u_{12} & \cdots & u_{1m} \\ 0 & u_{22} & \cdots & u_{2m} \\ \vdots & \vdots & \ddots & \vdots \\ 0 & 0 & \cdots & u_{mm} \end{bmatrix}
> $$

- **维度与条件核对**：
  - 矩阵形状：核心定理针对 **$m \times m$ 方阵**（也可推广至非方阵，见 §2.6）。
  - 归一化约定：通常规定 $L$ 的主对角线全为 $1$（单位下三角，称为 **Doolittle 分解**），以保证分解唯一。
  - **选主元（Pivoting）推广**：如果消元中遇到主元（Pivot）为 $0$（或极小导致数值不稳定），就需要先交换行，此时引入**置换矩阵（Permutation Matrix）** $P$，得到工程中真正通用的 **$PA = LU$**（部分选主元 LU 分解）。

### 2.3 求解 $Ax = b$ 的两步法：前向代入与回代

已知 $A = LU$，原方程 $Ax = b$ 变为 $L(Ux) = b$。引入中间变量 $y := Ux$，一个难方程瞬间拆成两个极易求解的三角方程（Part 1, p. 6）：

$$
LUx = b \;\Longrightarrow\; L\underbrace{(Ux)}_{y} = b \;\Longrightarrow\;
\begin{cases}
Ly = b & \text{第 1 步：前向代入（Forward Substitution），自上而下求 } y \\
Ux = y & \text{第 2 步：回代（Backward Substitution），自下而上求 } x
\end{cases}
$$

- **复杂度对比**：分解 $A = LU$ 耗费约 $\frac{2}{3}m^3$ 次浮点运算（$O(m^3)$）；前向代入与回代各只需 $O(m^2)$。

### 2.4 $L$ 和 $U$ 从何而来？——初等矩阵消元视角（补全课件 p. 10–12）

很多同学背了 $A=LU$，却不明白 $L$ 里的数字怎么蹦出来的。课件 Part 1 第 10–12 页给出了最本质的推导：

对 $A$ 连续左乘一系列“将上方某行的倍数从下方行减去”的**初等矩阵（Elementary Matrices）** $E_1, E_2, \dots, E_k$，直到把主对角线下方全部消成 $0$，得到上三角矩阵 $U$：

$$
U = E_k \cdots E_2 E_1 A
$$

两边依次左乘 $E_k^{-1}, \dots, E_2^{-1}, E_1^{-1}$ 把 $A$ 单独留在左边：

$$
A = E_1^{-1} E_2^{-1} \cdots E_k^{-1} U
$$

**核心数学性质**：
1. 每次“用上面的行消去下面的行”对应的 $E_i$ 都是**单位下三角矩阵**；
2. 单位下三角矩阵的逆 $E_i^{-1}$ 仍是单位下三角矩阵（只需把乘数负号变正号）；
3. 单位下三角矩阵的乘积仍是单位下三角矩阵！

因此，直接令 $L := E_1^{-1} E_2^{-1} \cdots E_k^{-1}$，就得到 $A = LU$。更神奇的是，按从第 1 列到第 $m-1$ 列的顺序乘起来时，各列的乘数**互不干扰**，直接拼在一起就组成了 $L$ 的下三角元素！

### 2.5 一步不跳手算例题（课件 Part 1, p. 7–12 完整版）

> [!example] 例题 2.1：用高斯消元手算 LU 分解并解方程组 $Ax = b$
> 已知：
> $$
> A = \begin{bmatrix} 6 & -2 & 2 \\ 12 & -8 & 6 \\ 3 & -13 & 2 \end{bmatrix}, \qquad b = \begin{bmatrix} 8 \\ 14 \\ -17 \end{bmatrix}
> $$
> 求 $A = LU$，并用 LU 分解求解 $Ax = b$。

**第一步：消去第 1 列主元 $6$ 下方的元素（构造 $E_1$）**
- 第 2 行要消去 $12$：乘数 $l_{21} = \frac{12}{6} = 2$，做 $R_2 \leftarrow R_2 - 2 R_1$：
  $[12 - 2(6),\; -8 - 2(-2),\; 6 - 2(2)] = [0,\; -4,\; 2]$。
- 第 3 行要消去 $3$：乘数 $l_{31} = \frac{3}{6} = \frac{1}{2}$，做 $R_3 \leftarrow R_3 - \frac{1}{2} R_1$：
  $[3 - \frac{1}{2}(6),\; -13 - \frac{1}{2}(-2),\; 2 - \frac{1}{2}(2)] = [0,\; -12,\; 1]$。
- 写成初等矩阵左乘形式（课件 p. 11）：

$$
E_1 A = \begin{bmatrix} 1 & 0 & 0 \\ -2 & 1 & 0 \\ -1/2 & 0 & 1 \end{bmatrix} \begin{bmatrix} 6 & -2 & 2 \\ 12 & -8 & 6 \\ 3 & -13 & 2 \end{bmatrix} = \begin{bmatrix} 6 & -2 & 2 \\ 0 & -4 & 2 \\ 0 & -12 & 1 \end{bmatrix}
$$

**第二步：消去第 2 列主元 $-4$ 下方的元素（构造 $E_2$）**
- 第 3 行要消去 $-12$：乘数 $l_{32} = \frac{-12}{-4} = 3$，做 $R_3 \leftarrow R_3 - 3 R_2$：
  $[0 - 3(0),\; -12 - 3(-4),\; 1 - 3(2)] = [0,\; 0,\; -5]$。
- 得到上三角矩阵 $U = E_2 E_1 A$（课件 p. 11）：

$$
U = \begin{bmatrix} 6 & -2 & 2 \\ 0 & -4 & 2 \\ 0 & 0 & -5 \end{bmatrix} = \underbrace{\begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & -3 & 1 \end{bmatrix}}_{E_2} \underbrace{\begin{bmatrix} 1 & 0 & 0 \\ -2 & 1 & 0 \\ -1/2 & 0 & 1 \end{bmatrix}}_{E_1} \begin{bmatrix} 6 & -2 & 2 \\ 12 & -8 & 6 \\ 3 & -13 & 2 \end{bmatrix}
$$

**第三步：求逆并相乘得到 $L$（课件 p. 12）**
分别把 $E_1, E_2$ 下三角元素变号求逆，再按 $E_1^{-1} E_2^{-1}$ 顺序相乘：

$$
L = E_1^{-1} E_2^{-1} = \begin{bmatrix} 1 & 0 & 0 \\ -2 & 1 & 0 \\ -1/2 & 0 & 1 \end{bmatrix}^{-1} \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & -3 & 1 \end{bmatrix}^{-1} = \begin{bmatrix} 1 & 0 & 0 \\ 2 & 1 & 0 \\ 1/2 & 0 & 1 \end{bmatrix} \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 3 & 1 \end{bmatrix} = \begin{bmatrix} 1 & 0 & 0 \\ 2 & 1 & 0 \\ 1/2 & 3 & 1 \end{bmatrix}
$$

> **验算 $LU = A$（以第 3 行为例）**：
> - $(3,1)$：$\frac{1}{2}\times 6 + 3\times 0 + 1\times 0 = 3$ ✓
> - $(3,2)$：$\frac{1}{2}\times(-2) + 3\times(-4) + 1\times 0 = -1 - 12 = -13$ ✓
> - $(3,3)$：$\frac{1}{2}\times 2 + 3\times 2 + 1\times(-5) = 1 + 6 - 5 = 2$ ✓

**第四步：前向代入（Forward Substitution）解 $Ly = b$**

$$
\begin{bmatrix} 1 & 0 & 0 \\ 2 & 1 & 0 \\ 1/2 & 3 & 1 \end{bmatrix} \begin{bmatrix} y_1 \\ y_2 \\ y_3 \end{bmatrix} = \begin{bmatrix} 8 \\ 14 \\ -17 \end{bmatrix}
$$

- 第 1 行：$1 \cdot y_1 = 8 \implies y_1 = 8$
- 第 2 行：$2(8) + y_2 = 14 \implies y_2 = 14 - 16 = -2$
- 第 3 行：$\frac{1}{2}(8) + 3(-2) + y_3 = -17 \implies 4 - 6 + y_3 = -17 \implies y_3 = -15$

故 $y = [8, -2, -15]^{\top}$。

**第五步：回代（Backward Substitution）解 $Ux = y$**

$$
\begin{bmatrix} 6 & -2 & 2 \\ 0 & -4 & 2 \\ 0 & 0 & -5 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \\ x_3 \end{bmatrix} = \begin{bmatrix} 8 \\ -2 \\ -15 \end{bmatrix}
$$

- 第 3 行：$-5 x_3 = -15 \implies x_3 = 3$
- 第 2 行：$-4 x_2 + 2(3) = -2 \implies -4 x_2 = -8 \implies x_2 = 2$
- 第 1 行：$6 x_1 - 2(2) + 2(3) = 8 \implies 6 x_1 + 2 = 8 \implies x_1 = 1$

最终解为 $x = [1, 2, 3]^{\top}$！（代入原方程 $Ax$ 逐行验算均为 $[8, 14, -17]^{\top}$，完全正确。）

### 2.6 唯一性与推广（课件 Part 1, p. 13）

课件特别强调了关于 LU 分解的四条备忘录（Memos）：
1. **一旦固定 $L$，对应的 $U$ 是唯一的**（因为 $U = L^{-1}A$）。
2. **同一个矩阵 $A$ 可以有多种不同的 LU 分解**（如果不限定 $L$ 的对角线全为 $1$）。
3. **改变 $L$ 的放缩，$U$ 也会同步改变**。
4. **虽然以方阵引入，但 LU 可以推广到非方阵**（$m \times n$ 矩阵可拆为 $m \times m$ 下三角与 $m \times n$ 上阶梯矩阵）。

**课件同矩阵双分解对比示例**：把 $U$ 第 1 行的公因子 $6$“挪”给 $L$ 的第 1 列，乘积依然完全等于 $A$：

$$
\begin{bmatrix} 6 & -2 & 2 \\ 12 & -8 & 6 \\ 3 & -13 & 2 \end{bmatrix}
= \underbrace{\begin{bmatrix} 1 & 0 & 0 \\ 2 & 1 & 0 \\ 1/2 & 3 & 1 \end{bmatrix}}_{L\text{（单位下三角）}}
\underbrace{\begin{bmatrix} 6 & -2 & 2 \\ 0 & -4 & 2 \\ 0 & 0 & -5 \end{bmatrix}}_{U}
= \underbrace{\begin{bmatrix} 6 & 0 & 0 \\ 12 & 1 & 0 \\ 3 & 3 & 1 \end{bmatrix}}_{L'}
\underbrace{\begin{bmatrix} 1 & -2/6 & 2/6 \\ 0 & -4 & 2 \\ 0 & 0 & -5 \end{bmatrix}}_{U'}
$$

> [!tip] 顺手白嫖行列式！
> 在单位下三角约定下，$\det(L) = 1$，因此：
>
> $$\det(A) = \det(L)\det(U) = 1 \cdot \prod_{i=1}^{m} u_{ii}$$
>
> 比如上例 $\det(A) = 6 \times (-4) \times (-5) = 120$，完全不用按代数余子式展开！（如果有行交换 $PA=LU$，每交换一次行只需乘一个 $-1$。）

> [!tip] 机器人工程关联（LU 分解）
> - **实时控制与有限元刚度方程**：当机器人结构刚度矩阵或线性化模型系数 $A$ 固定、外力/控制目标 $b$ 高频刷新时，离线预计算一次 $PA = LU$，在线每步仅用 $O(m^2)$ 前代与回代即可完成实时求解。
> - **与动力学质量矩阵的衔接（[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)）**：一般非对称线性系统用 LU；若矩阵进一步满足对称正定（如机器人质量惯性矩阵 $M(q)$），则直接升级到 §5 的 **Cholesky 分解**提速一倍。

> [!warning] 易错警报（LU 分解）
> 1. **不是所有可逆方阵都能直接 $A = LU$**！例如 $A = \begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix}$ 第一步主元就是 $0$，无法直接消元，必须做行交换写成 $PA = LU$。
> 2. **忘记唯一性前提**：考试问“LU 分解是否唯一”时，必须回答：**一般不唯一；只有固定 $L$ 为单位下三角（或固定 $U$ 为单位上三角）且主元非零时才唯一**。

---

## 3. QR 分解（QR Decomposition）——正交化与数值稳定的最小二乘

### 3.1 为什么需要 QR 分解？

在机器人传感器标定、激光雷达平面拟合、多视角视觉定位中，我们拿到的方程组 $Ax = b$ 几乎总是**超定方程组（Overdetermined System）**：观测数据（方程数 $n$）远远多于待求未知数（参数个数 $m$），所以 $A$ 是一个**高瘦的长方形矩阵（$n > m$）**，根本没有精确解，只能求让误差 $\|Ax - b\|^2$ 最小的**最小二乘解（Least Squares Solution）** $\hat{x}$。

在 [Lecture 3](/posts/air5023/03-linear-algebra-ii/) 中，我们学过正规方程 $A^{\top}A \hat{x} = A^{\top}b$，但直接算 $(A^{\top}A)^{-1}A^{\top}b$ 在工程里是一场灾难（见 §3.6 的条件数平方陷阱）。**QR 分解**把 $A$ 拆成“正交基 $Q$”和“上三角坐标 $R$”，彻底消灭矩阵求逆！

> [!info]- 🔧 前置知识速补：列满秩与“瘦矩阵”的 $Q^{\top}Q = I$
> 1. **列满秩（Full Column Rank）**：矩阵 $A \in \mathbb{R}^{n \times m}$（$n \ge m$）的 $m$ 个列向量线性无关（即 $\operatorname{rank}(A) = m$），没有任何一列能被其他列线性表出。
> 2. **标准正交列（Orthonormal Columns）**：矩阵 $Q = [q_1, q_2, \dots, q_m] \in \mathbb{R}^{n \times m}$ 的每一列长度都为 $1$（$\|q_i\| = 1$），且任意不同两列互相垂直（$q_i^{\top} q_j = 0, i \neq j$）。
> 3. **极易踩坑的区别**：对于高瘦矩阵 $Q \in \mathbb{R}^{n \times m}$（$n > m$）：
>    - **$Q^{\top} Q = I_{m \times m}$ 成立！** 因为 $(Q^{\top} Q)_{ij} = q_i^{\top} q_j = \delta_{ij}$。
>    - **$Q Q^{\top} \neq I_{n \times n}$！** 因为 $\operatorname{rank}(QQ^{\top}) \le m < n$，不可能是满秩的 $n \times n$ 单位阵（事实上 $QQ^{\top}$ 是把 $\mathbb{R}^n$ 向量投影到 $\operatorname{col}(A)$ 的投影矩阵）。只有当 $Q$ 是**方阵**（$n=m$）时，$Q^{\top}Q = QQ^{\top} = I$ 才同时成立！

### 3.2 严格定理与维度/条件拆解

> [!note] 定理 3.1（QR 分解定理，Part 1 p. 15）
> 设 $A \in \mathbb{R}^{n \times m}$（$n \ge m$）是一个**列线性无关（列满秩）的实矩阵**。则存在：
> - 一个 $n \times m$ 矩阵 $Q$，其列向量构成标准正交集，满足 $Q^{\top}Q = I_{m \times m}$；
> - 一个 $m \times m$ 的**上三角矩阵（Upper Triangular Matrix）** $R$；
>
> 使得：
>
> $$
> A = QR
> $$
>
> **重要等价性质**：$A$ 的列向量线性无关 $\iff$ $R$ 可逆（即 $R$ 的对角元 $r_{ii}$ 全部非零）。

### 3.3 理论证明：QR 就是 Gram–Schmidt 正交化的矩阵形态

课件（Part 1, p. 16–18）的证明极其优雅——其实 QR 分解没有发明新计算，它只是把你在第 3 讲学过的 **Gram–Schmidt 正交化（Gram–Schmidt Process）** 写成了一个矩阵乘法等式！

**证明（按课件一步步拆解）**：

设 $A = [u_1 \mid u_2 \mid \cdots \mid u_m]$ 且 $\operatorname{rank}(A) = m$。对列向量 $\{u_1, \dots, u_m\}$ 做 Gram–Schmidt 正交化，先减去前面所有正交方向上的投影得到正交向量 $v_i$：

$$
v_i = u_i - \frac{\langle u_i, v_1 \rangle}{\|v_1\|^2} v_1 - \frac{\langle u_i, v_2 \rangle}{\|v_2\|^2} v_2 - \cdots - \frac{\langle u_i, v_{i-1} \rangle}{\|v_{i-1}\|^2} v_{i-1}
$$

再把每个 $v_i$ 除以自身长度归一化，得到标准正交基：

$$
q_i = \frac{v_i}{\|v_i\|}, \qquad i = 1, 2, \dots, m
$$

此时 $q_1, \dots, q_m$ 构成了列空间 $\operatorname{col}(A)$ 的一组标准正交基。因为 $\frac{\langle u_i, v_j \rangle}{\|v_j\|^2} v_j = \langle u_i, \frac{v_j}{\|v_j\|} \rangle \frac{v_j}{\|v_j\|} = \langle u_i, q_j \rangle q_j$，把上式移项反解出原始列向量 $u_i$：

$$
u_i = \langle u_i, q_1 \rangle q_1 + \langle u_i, q_2 \rangle q_2 + \cdots + \langle u_i, q_{i-1} \rangle q_{i-1} + \|v_i\| q_i
$$

**最关键的观察（为什么 $R$ 一定是上三角？）**：
第 $i$ 个原始列 $u_i$ 完全落在前 $i$ 个基向量张成的子空间 $\operatorname{span}\{q_1, \dots, q_i\}$ 中，所以 **$u_i$ 在后面的方向 $q_{i+1}, \dots, q_m$ 上分量为 $0$**（即 $u_i \perp q_j, \forall j > i$）！把 $i=1, \dots, m$ 全部排开：

$$
\begin{aligned}
u_1 &= \|v_1\| q_1 \\
u_2 &= \langle u_2, q_1 \rangle q_1 + \|v_2\| q_2 \\
u_3 &= \langle u_3, q_1 \rangle q_1 + \langle u_3, q_2 \rangle q_2 + \|v_3\| q_3 \\
&\;\;\vdots \\
u_m &= \langle u_m, q_1 \rangle q_1 + \langle u_m, q_2 \rangle q_2 + \cdots + \langle u_m, q_{m-1} \rangle q_{m-1} + \|v_m\| q_m
\end{aligned}
$$

令 $Q = [q_1, q_2, \dots, q_m]$，把上面的线性组合直接按列打包成矩阵乘法，立刻得到 $A = QR$：

$$
A = \begin{bmatrix} u_1 & u_2 & \cdots & u_m \end{bmatrix}
= \begin{bmatrix} q_1 & q_2 & \cdots & q_m \end{bmatrix}
\begin{bmatrix}
\|v_1\| & \langle u_2, q_1 \rangle & \langle u_3, q_1 \rangle & \cdots & \langle u_m, q_1 \rangle \\
0 & \|v_2\| & \langle u_3, q_2 \rangle & \cdots & \langle u_m, q_2 \rangle \\
0 & 0 & \|v_3\| & \cdots & \langle u_m, q_3 \rangle \\
\vdots & \vdots & \vdots & \ddots & \vdots \\
0 & 0 & 0 & \cdots & \|v_m\|
\end{bmatrix} = QR \qquad \blacksquare
$$

> **读懂 $R$ 的每个元素**：
> - **对角元 $r_{ii} = \|v_i\| > 0$**：扣除前面所有方向投影后，第 $i$ 列“真正新鲜、垂直于旧空间”的那部分长度；
> - **上三角非对角元 $r_{ji} = \langle u_i, q_j \rangle = q_j^{\top} u_i$（$j < i$）**：原始向量 $u_i$ 在第 $j$ 个正交轴 $q_j$ 上的投影坐标。

> [!tip] 工程进阶：Gram–Schmidt vs. Householder 反射（Householder Reflection）
> 手算考试用 Gram–Schmidt 最直观；但在真实计算机浮点运算（如 NumPy `np.linalg.qr`、MATLAB `qr`、Eigen 库）中，经典 Gram–Schmidt 在处理几乎共线的列向量时，舍入误差会破坏 $Q$ 的正交性。因此工业库普遍采用 **Householder 反射（Householder Reflection）**（用一系列对称正交的镜面反射矩阵 $H = I - 2\frac{ww^{\top}}{w^{\top}w}$ 逐列把对角线下方“反射清零”得到 $R$），它不仅保证机器精度级别的正交性，还天然适用于任意 $n \times m$ 矩阵（包括列不满秩的情况）。

### 3.4 一步不跳手算例题（课件 Part 1, p. 19–22）

> [!example] 例题 3.1：用 Gram–Schmidt 手算 $4 \times 3$ 矩阵的 QR 分解
> 求矩阵 $A$ 的 QR 分解：
> $$
> A = \begin{bmatrix} 1 & -1 & -1 \\ 1 & 0 & 0 \\ 1 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix} = \begin{bmatrix} a_1 & a_2 & a_3 \end{bmatrix}
> $$

**第 1 步：处理第 1 列 $a_1 = [1, 1, 1, 0]^{\top}$**
- 算长度：$r_{11} = \|a_1\| = \sqrt{1^2 + 1^2 + 1^2 + 0^2} = \sqrt{3}$
- 归一化得到 $q_1$：

$$
q_1 = \frac{a_1}{r_{11}} = \begin{bmatrix} 1/\sqrt{3} \\ 1/\sqrt{3} \\ 1/\sqrt{3} \\ 0 \end{bmatrix}
$$

**第 2 步：算第 2 列 $a_2 = [-1, 0, -1, 0]^{\top}$ 在 $q_1$ 上的投影系数 $r_{12}$**

$$
r_{12} = q_1^{\top} a_2 = \frac{1}{\sqrt{3}}(-1) + \frac{1}{\sqrt{3}}(0) + \frac{1}{\sqrt{3}}(-1) + 0(0) = -\frac{2}{\sqrt{3}}
$$

**第 3 步：从 $a_2$ 中减去沿 $q_1$ 的分量，再归一化得到 $q_2$**

$$
\hat{q}_2 = a_2 - r_{12} q_1
= \begin{bmatrix} -1 \\ 0 \\ -1 \\ 0 \end{bmatrix} - \left(-\frac{2}{\sqrt{3}}\right) \begin{bmatrix} 1/\sqrt{3} \\ 1/\sqrt{3} \\ 1/\sqrt{3} \\ 0 \end{bmatrix}
= \begin{bmatrix} -1 + 2/3 \\ 0 + 2/3 \\ -1 + 2/3 \\ 0 \end{bmatrix}
= \begin{bmatrix} -1/3 \\ 2/3 \\ -1/3 \\ 0 \end{bmatrix}
$$

- 算长度：$r_{22} = \|\hat{q}_2\| = \sqrt{\frac{1}{9} + \frac{4}{9} + \frac{1}{9} + 0} = \sqrt{\frac{6}{9}} = \sqrt{\frac{2}{3}} = \frac{2}{\sqrt{6}}$（注：课件第 20 页写 $\sqrt{2/3}$，第 22 页写 $2/\sqrt{6}$，两者完全相等：$\frac{2}{\sqrt{6}} = \frac{\sqrt{4}}{\sqrt{6}} = \sqrt{\frac{2}{3}}$！）
- 归一化（乘以 $\frac{1}{r_{22}} = \frac{\sqrt{6}}{2}$）：

$$
q_2 = \frac{\hat{q}_2}{r_{22}} = \frac{\sqrt{6}}{2} \begin{bmatrix} -1/3 \\ 2/3 \\ -1/3 \\ 0 \end{bmatrix} = \begin{bmatrix} -1/\sqrt{6} \\ 2/\sqrt{6} \\ -1/\sqrt{6} \\ 0 \end{bmatrix}
$$

> *顺手验算正交性*：$q_1^{\top} q_2 = \frac{1}{\sqrt{18}}(-1 + 2 - 1 + 0) = 0$ ✓！

**第 4 步：算第 3 列 $a_3 = [-1, 0, 0, -1]^{\top}$ 在 $q_1$ 上的投影系数 $r_{13}$**

$$
r_{13} = q_1^{\top} a_3 = \frac{1}{\sqrt{3}}(-1) + \frac{1}{\sqrt{3}}(0) + \frac{1}{\sqrt{3}}(0) + 0(-1) = -\frac{1}{\sqrt{3}}
$$

**第 5 步：算 $a_3$ 在 $q_2$ 上的投影系数 $r_{23}$**

$$
r_{23} = q_2^{\top} a_3 = \left(-\frac{1}{\sqrt{6}}\right)(-1) + \frac{2}{\sqrt{6}}(0) + \left(-\frac{1}{\sqrt{6}}\right)(0) + 0(-1) = \frac{1}{\sqrt{6}}
$$

**第 6 步：从 $a_3$ 中减去沿 $q_1, q_2$ 的分量，再归一化得到 $q_3$**

$$
\begin{aligned}
\hat{q}_3 &= a_3 - r_{13} q_1 - r_{23} q_2 \\
&= \begin{bmatrix} -1 \\ 0 \\ 0 \\ -1 \end{bmatrix}
- \left(-\frac{1}{\sqrt{3}}\right) \begin{bmatrix} 1/\sqrt{3} \\ 1/\sqrt{3} \\ 1/\sqrt{3} \\ 0 \end{bmatrix}
- \left(\frac{1}{\sqrt{6}}\right) \begin{bmatrix} -1/\sqrt{6} \\ 2/\sqrt{6} \\ -1/\sqrt{6} \\ 0 \end{bmatrix} \\
&= \begin{bmatrix} -1 + 1/3 + 1/6 \\ 0 + 1/3 - 2/6 \\ 0 + 1/3 + 1/6 \\ -1 - 0 - 0 \end{bmatrix}
= \begin{bmatrix} -1/2 \\ 0 \\ 1/2 \\ -1 \end{bmatrix}
\end{aligned}
$$

- 算长度：$r_{33} = \|\hat{q}_3\| = \sqrt{\frac{1}{4} + 0 + \frac{1}{4} + 1} = \sqrt{\frac{6}{4}} = \frac{\sqrt{6}}{2}$
- 归一化（乘以 $\frac{2}{\sqrt{6}}$）：

$$
q_3 = \frac{\hat{q}_3}{r_{33}} = \begin{bmatrix} -1/\sqrt{6} \\ 0 \\ 1/\sqrt{6} \\ -2/\sqrt{6} \end{bmatrix}
$$

**最终拼接结果 $A = QR$**：

$$
\begin{bmatrix} 1 & -1 & -1 \\ 1 & 0 & 0 \\ 1 & -1 & 0 \\ 0 & 0 & -1 \end{bmatrix}
=
\underbrace{\begin{bmatrix} 1/\sqrt{3} & -1/\sqrt{6} & -1/\sqrt{6} \\ 1/\sqrt{3} & 2/\sqrt{6} & 0 \\ 1/\sqrt{3} & -1/\sqrt{6} & 1/\sqrt{6} \\ 0 & 0 & -2/\sqrt{6} \end{bmatrix}}_{Q\;(4\times 3)}
\underbrace{\begin{bmatrix} \sqrt{3} & -2/\sqrt{3} & -1/\sqrt{3} \\ 0 & 2/\sqrt{6} & 1/\sqrt{6} \\ 0 & 0 & \sqrt{6}/2 \end{bmatrix}}_{R\;(3\times 3)}
$$

### 3.5 核心应用：用 QR 求解最小二乘问题（补全课件 Part 1, p. 23）

设超定线性方程组 $Ax = b$（$n > m$）中 $A$ 列线性无关。最小二乘解 $\hat{x}$ 满足正规方程 $A^{\top}A\hat{x} = A^{\top}b$。把 $A = QR$ 代入（课件 p. 23 完整等价链）：

$$
\begin{aligned}
A^{\top} A \hat{x} &= A^{\top} b \\
&\Updownarrow \\
R^{\top} Q^{\top} Q R \hat{x} &= R^{\top} Q^{\top} b \\
&\Updownarrow \quad (\text{因为 } Q^{\top}Q = I) \\
R^{\top} R \hat{x} &= R^{\top} Q^{\top} b \\
&\Updownarrow \quad (\text{因为 } A \text{ 列满秩 } \implies R \text{ 可逆 } \implies R^{\top} \text{ 可逆}) \\
\boxed{R \hat{x} = Q^{\top} b}
\end{aligned}
$$

因为 $R$ 是上三角矩阵，直接做一次**回代（Backward Substitution）**即可瞬间解出 $\hat{x}$（例如 $m=3$ 时，从 $\hat{x}_3 \to \hat{x}_2 \to \hat{x}_1$），**全程无需对任何矩阵求逆**！

> [!warning] 为什么工程上宁用 QR 也不用正规方程 $(A^{\top}A)^{-1}A^{\top}b$？
> **条件数平方陷阱（Condition Number Squaring）**！矩阵的**条件数（Condition Number）** $\kappa(A)$ 衡量方程对噪声的敏感度。一旦你把 $A^{\top}$ 和 $A$ 硬乘在一起，条件数会直接平方：
>
> $$\kappa(A^{\top}A) = \kappa(A)^2$$
>
> 假如 $\kappa(A) = 10^4$，那么 $\kappa(A^{\top}A) = 10^8$——在 64 位双精度浮点数（约 16 位有效数字）下，你还没开始解方程，精度就已经凭空蒸发了一半！而 QR 分解全程只用正交变换 $Q^{\top}$，从不构造 $A^{\top}A$，数值误差不会放大。

> [!tip] 机器人工程关联（QR 分解）
> - **视觉 SLAM 与外参标定**：相机位姿估计与多点配准会产生大量超定线性系统，底层非线性优化器（如 Ceres、g2o、GTSAM）的线性求解步骤常用 QR 处理病态雅可比矩阵。
> - **提取旋转矩阵（预告 [Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/)）**：3D 旋转矩阵本身就是行列式为 $+1$ 的正交矩阵；对一个带数值漂移的近似旋转矩阵做 QR 分解，其正交因子 $Q$ 可以把坐标系重新“掰直”回严格正交。
> - **求特征值**：现代软件求一般矩阵特征值的主力算法本身就叫 **QR 算法（QR Algorithm）**（反复迭代 $A_k = Q_k R_k \to A_{k+1} = R_k Q_k$）。

---

## 4. 特殊矩阵前置知识（Prerequisites of Special Matrices）——谱分解与 SVD 的理论基石

在进入 Cholesky、谱分解和 SVD 之前，我们必须先认识几类在机器人力学与控制中无处不在的“贵族矩阵”：**对称矩阵、正交矩阵、反对称矩阵、正定/半正定矩阵**。这一节是整讲的理论核心（课件 Part 1 p. 25–39 & Part 2 p. 6–7）。

### 4.1 对称矩阵（Symmetric Matrix）及其两大神级性质

> [!note] 定义 4.1（对称矩阵，Part 1 p. 25）
> 若方阵 $A \in \mathbb{R}^{n \times n}$ 满足 $A^{\top} = A$（即 $a_{ij} = a_{ji}$，关于主对角线镜像对称），则称 $A$ 为**对称矩阵（Symmetric Matrix）**。

**方阵家族的层级包含关系（补全课件 Part 1, p. 25 图解）**：

$$
\underbrace{\begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}}_{\text{单位矩阵 Identity}}
\;\subset\;
\underbrace{\begin{bmatrix} x & 0 & 0 \\ 0 & y & 0 \\ 0 & 0 & z \end{bmatrix}}_{\text{对角矩阵 Diagonal}}
\;\subset\;
\underbrace{\begin{bmatrix} x & a & b \\ a & y & c \\ b & c & z \end{bmatrix}}_{\text{对称矩阵 Symmetric}}
\;\subset\;
\underbrace{\begin{bmatrix} a & b & c \\ d & e & f \\ g & h & i \end{bmatrix}}_{\text{一般方阵 Square}}
$$

普通方阵的特征值可能是复数，特征向量也可能是斜的、甚至凑不够 $n$ 个；但**只要矩阵是实对称的，立刻拥有两大“免死金牌”**：

#### 性质 1：实对称矩阵的所有特征值都是实数（Part 1, p. 26）

**证明（一步不跳）**：设 $A$ 为实对称矩阵，$Av = \lambda v$（$v \neq 0$，允许 $\lambda, v$ 暂时为复数）。利用实对称矩阵的**自伴性（Self-Adjointness）** $\langle Ax, y \rangle = \langle x, Ay \rangle$（因为 $(Ax)^{\top} \bar{y} = x^{\top} A^{\top} \bar{y} = x^{\top} A \bar{y}$），取 $x = y = v$：

$$
\langle Av, v \rangle = \langle v, Av \rangle
\;\Longrightarrow\; \langle \lambda v, v \rangle = \langle v, \lambda v \rangle
\;\Longrightarrow\; \lambda \langle v, v \rangle = \bar{\lambda} \langle v, v \rangle
$$

（注意复内积 $\langle u, w \rangle = u^{\top} \bar{w}$ 中，从右边提标量 $\lambda$ 出来要取复共轭 $\bar{\lambda}$！）

因为 $v \neq 0$，所以 $\|v\|^2 = \langle v, v \rangle > 0$，两边消去 $\|v\|^2$ 得：

$$
\lambda = \bar{\lambda} \;\Longrightarrow\; \lambda \in \mathbb{R} \qquad \blacksquare
$$

#### 性质 2：不同特征值对应的特征向量必然正交（Part 1, p. 27）

**证明**：设 $Av_1 = \lambda_1 v_1$，$Av_2 = \lambda_2 v_2$，且 $\lambda_1 \neq \lambda_2$。同样利用 $\langle Ax, y \rangle = \langle x, Ay \rangle$：

$$
\langle Av_1, v_2 \rangle = \langle v_1, Av_2 \rangle
\;\Longrightarrow\; \langle \lambda_1 v_1, v_2 \rangle = \langle v_1, \lambda_2 v_2 \rangle
\;\Longrightarrow\; (\lambda_1 - \lambda_2) \langle v_1, v_2 \rangle = 0
$$

由于 $\lambda_1 \neq \lambda_2$，故必然有 $\langle v_1, v_2 \rangle = 0$，即 $v_1 \perp v_2$。$\blacksquare$

> [!important] 核心推论（Part 1, p. 28）
> 任何 $n \times n$ 实对称矩阵的特征向量，**总可以选出一组构成 $\mathbb{R}^n$ 的标准正交基**（不同特征值之间天然正交；如果遇到重根，在该特征子空间内部用一次 Gram–Schmidt 即可变成正交基）。

### 4.2 正交矩阵（Orthogonal Matrix）

> [!info]- 🔧 前置知识速补：为什么 $Q^{\top}Q = I$ 的矩阵不改变任何向量的长度和夹角？
> 想象把一把塑料三角尺在三维空间里任意旋转（或照镜子翻转），尺子本身不会变长、不会变短，直角依然是 $90^{\circ}$。
> 数学上验证一下把向量 $x, y$ 经过 $Q$ 变换后的内积和长度：
> - **保内积（从而保夹角）**：$\langle Qx, Qy \rangle = (Qx)^{\top}(Qy) = x^{\top} \underbrace{(Q^{\top}Q)}_{I} y = x^{\top}y = \langle x, y \rangle$。
> - **保长度（保范数）**：$\|Qx\|^2 = \langle Qx, Qx \rangle = \|x\|^2 \implies \|Qx\| = \|x\|$。
>
> 因为它**绝不拉伸或压缩任何方向**，在计算机数值计算中，乘以正交矩阵就像“只转视角不改数据”，**永远不会把微小的舍入误差放大**！这就是 QR、谱分解、SVD 数值极其稳定的终极秘密。

> [!note] 定义 4.2（正交矩阵，Part 1 p. 28）
> 一个 $n \times n$ 实方阵 $Q$ 称为**正交矩阵（Orthogonal Matrix）**，如果它满足：
> $$Q^{\top} Q = I$$
> - **列视角解读**：把 $Q$ 按列写为 $[Q_1, Q_2, \dots, Q_n]$，则 $(Q^{\top}Q)_{ij} = Q_i^{\top} Q_j = \langle Q_i, Q_j \rangle = \delta_{ij}$。因此 **$Q$ 是正交矩阵 $\iff$ $Q$ 的列向量构成 $\mathbb{R}^n$ 的一组标准正交基**。
> - **免费求逆**：因为 $Q$ 是方阵且 $Q^{\top}Q = I$，立得 **$Q^{-1} = Q^{\top}$**——求逆只需转置，零计算量！
> - **行列式**：由 $\det(Q^{\top}Q) = (\det Q)^2 = 1$ 知 $\det(Q) = \pm 1$（$+1$ 对应纯旋转，$-1$ 对应含镜像反射的旋转）。

### 4.3 对称矩阵的正交对角化（Orthogonal Diagonalisation）

> [!note] 命题 4.3（Part 1 p. 29）
> 设 $A \in \mathbb{R}^{n \times n}$ 为实对称矩阵，则必存在正交矩阵 $Q$ 使得：
> $$Q^{\top} A Q = \Lambda = \operatorname{diag}(\lambda_1, \lambda_2, \dots, \lambda_n)$$

**证明**：由 §4.1 推论，取 $A$ 的标准正交特征向量 $v_1, \dots, v_n$（满足 $Av_i = \lambda_i v_i$），拼成矩阵 $Q = [v_1, v_2, \dots, v_n]$。于是 $Q^{\top}Q = I$，且：

$$
AQ = A[v_1, \dots, v_n] = [\lambda_1 v_1, \dots, \lambda_n v_n] = [v_1, \dots, v_n] \operatorname{diag}(\lambda_1, \dots, \lambda_n) = Q\Lambda
$$

两边左乘 $Q^{-1} = Q^{\top}$，即得 $Q^{\top} A Q = \Lambda$。$\blacksquare$（这正是 §6 谱分解的原型！）

### 4.4 通往 SVD 的黄金桥梁：$A^{\top}A$ 与 $AA^{\top}$

任意一个长方形、不对称的“丑矩阵” $A \in \mathbb{R}^{m \times n}$，既不能算特征值，也不能做谱分解。但只要让它和自己的转置相乘，奇迹就会发生：

> [!note] 命题 4.4（Part 1 p. 30）
> 对**任意**实矩阵 $A \in \mathbb{R}^{m \times n}$：
> 1. $A^{\top} A$（$n \times n$）与 $AA^{\top}$（$m \times m$）**都是实对称矩阵**，因此特征值全为实数；
> 2. 它们的**所有特征值都非负（$\lambda \ge 0$）**；
> 3. 它们拥有**完全相同的非零特征值**（且个数等于 $\operatorname{rank}(A)$）。

**证明（特征值非负性）**：设 $A^{\top}Av = \lambda v$（$v \in \mathbb{R}^n, v \neq 0$）。两边左乘 $v^{\top}$：

$$
v^{\top} A^{\top} A v = v^{\top} (\lambda v) \;\Longleftrightarrow\; (Av)^{\top}(Av) = \lambda (v^{\top} v) \;\Longleftrightarrow\; \|Av\|^2 = \lambda \|v\|^2
$$

因为 $\|v\|^2 > 0$ 且 $\|Av\|^2 \ge 0$，所以必有 $\lambda = \frac{\|Av\|^2}{\|v\|^2} \ge 0$。$\blacksquare$

> **为什么这条命题如此重要？** 因为 $\lambda \ge 0$，我们才**一定能放心开根号** $\sigma_i = \sqrt{\lambda_i}$！这就是 §7 中**奇异值（Singular Values）** 的诞生之源。

### 4.5 反对称矩阵（Skew-Symmetric Matrix）与矩阵拆分

> [!note] 定义 4.5（反对称矩阵，Part 2 p. 6–7）
> 若实方阵 $W \in \mathbb{R}^{n \times n}$ 满足 $W^{\top} = -W$（即 $w_{ij} = -w_{ji}$，从而主对角线全为 $0$），则称 $W$ 为**反对称矩阵（Skew-Symmetric Matrix）**。

**三大核心结论**（将在 [Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/) 刚体角速度叉乘矩阵 $[\omega]_{\times}$ 中高频重逢！）：
1. **反对称矩阵的二次型恒为 $0$**：对任意 $x \in \mathbb{R}^n$，$x^{\top} W x = 0$。
   *证明*：标量 $s = x^{\top} W x$ 的转置等于它自己，故 $s = s^{\top} = (x^{\top} W x)^{\top} = x^{\top} W^{\top} x = -x^{\top} W x = -s \implies 2s = 0 \implies s = 0$。$\square$
2. **任意实方阵 $M$ 都能唯一拆成“对称部分 + 反对称部分”**：
   $$M = \underbrace{\frac{M + M^{\top}}{2}}_{\text{对称部分（Symmetric Part）}} + \underbrace{\frac{M - M^{\top}}{2}}_{\text{反对称部分（Skew-Symmetric Part）}}$$
3. **二次型只看得见矩阵的对称部分**：对任意方阵 $M$，
   $$x^{\top} M x = x^{\top}\left(\frac{M + M^{\top}}{2}\right)x + \underbrace{x^{\top}\left(\frac{M - M^{\top}}{2}\right)x}_{=0} = x^{\top}\left(\frac{M + M^{\top}}{2}\right)x$$
   因此，**讨论二次型时，永远默认中间矩阵是对称的！**

### 4.6 二次型（Quadratic Form）

> [!info]- 🔧 前置知识速补：把二次型 $Q(x) = x^{\top} A x$ 想象成“三维碗与马鞍”
> 给你一个向量 $x = [x_1, x_2]^{\top}$，计算 $Q(x) = x^{\top} A x$ 会得到一个**只含二次项的标量函数**（例如 $4x_1^2 + 3x_2^2$），你可以把 $z = Q(x_1, x_2)$ 画成 $(x_1, x_2)$ 平面上方的一张地形曲面：
> - 如果无论往哪个方向走（只要 $x \neq 0$），海拔 $z$ 都严格上升（像一只开口朝上的**汤碗**，碗底在原点 $0$ 处最低），这就是 **正定（Positive Definite）**！例如机器人动能 $\frac{1}{2}\dot{q}^{\top} M(q)\dot{q} > 0$。
> - 如果某些方向往上弯、另一些方向完全是平的（像一条**U 形山谷/水槽**，槽底一整条线海拔都是 $0$），这就是 **半正定（Positive Semi-Definite）**。
> - 如果一个方向往上弯、另一个方向往下弯（像一块**薯片/马鞍**），这就是 **不定（Indefinite）**。

> [!note] 定义 4.6（二次型，Part 1 p. 31）
> 设 $M \in \mathbb{R}^{n \times n}$ 为实方阵，$x \in \mathbb{R}^n$，则标量函数 $Q(x) = x^{\top} M x$ 称为一个**二次型（Quadratic Form）**。最简单的非零二次型是 $Q(x) = x^{\top} I x = \|x\|^2$。

**课件三道手算示例（Part 1, p. 32–36）**：

1. **对角矩阵 $\implies$ 无交叉项**：
   $$A = \begin{bmatrix} 4 & 0 \\ 0 & 3 \end{bmatrix} \;\implies\; x^{\top}Ax = \begin{bmatrix} x_1 & x_2 \end{bmatrix} \begin{bmatrix} 4x_1 \\ 3x_2 \end{bmatrix} = 4x_1^2 + 3x_2^2$$
2. **非对角对称矩阵 $\implies$ 出现交叉项**：
   $$A = \begin{bmatrix} 3 & -2 \\ -2 & 7 \end{bmatrix} \;\implies\; x^{\top}Ax = \begin{bmatrix} x_1 & x_2 \end{bmatrix} \begin{bmatrix} 3x_1 - 2x_2 \\ -2x_1 + 7x_2 \end{bmatrix} = 3x_1^2 - 2x_1x_2 - 2x_2x_1 + 7x_2^2 = 3x_1^2 - 4x_1x_2 + 7x_2^2$$
   > **规律**：交叉项 $x_i x_j$ 的系数等于对称位置两项之和 $a_{ij} + a_{ji}$！
3. **逆向题：把多项式 $Q(x) = 5x_1^2 + 3x_2^2 + 2x_3^2 - x_1x_2 + 8x_2x_3$ 写成对称矩阵二次型 $x^{\top}Ax$**：
   - 平方项系数直接放主对角线：$a_{11}=5, a_{22}=3, a_{33}=2$；
   - 交叉项系数**平分**放到对称位置：$-x_1x_2 \Rightarrow a_{12}=a_{21}=-\frac{1}{2}$；$8x_2x_3 \Rightarrow a_{23}=a_{32}=4$；缺少 $x_1x_3 \Rightarrow a_{13}=a_{31}=0$：
   $$Q(x) = \begin{bmatrix} x_1 & x_2 & x_3 \end{bmatrix} \begin{bmatrix} 5 & -1/2 & 0 \\ -1/2 & 3 & 4 \\ 0 & 4 & 2 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \\ x_3 \end{bmatrix}$$

### 4.7 正定矩阵（Positive Definite）与半正定矩阵（Positive Semi-Definite）

> [!note] 定义与定理 4.7（Part 1 p. 35–36）
> 设 $P \in \mathbb{R}^{n \times n}$ 为**实对称矩阵**（$P = P^{\top}$）：
> 1. **正定矩阵（Positive Definite, SPD）**：对所有非零向量 $x \neq 0$，均有 $x^{\top} P x > 0$，记作 $P \succ 0$（或 $P > 0$）。
>    - **充要条件**：$P \succ 0 \iff$ $P$ 的**所有特征值严格大于 $0$**（$\lambda_i > 0, \forall i$）。
> 2. **半正定矩阵（Positive Semi-Definite, PSD）**：对所有 $x \in \mathbb{R}^n$，均有 $x^{\top} P x \ge 0$，记作 $P \succeq 0$（或 $P \ge 0$）。
>    - **充要条件**：$P \succeq 0 \iff$ $P$ 的**所有特征值非负**（$\lambda_i \ge 0, \forall i$）。

**为什么特征值的正负号决定了二次型的正负？**
利用正交对角化 $P = Q\Lambda Q^{\top}$，做可逆换元 $z = Q^{\top} x$（旋转坐标系对齐碗的主轴），二次型瞬间去除了所有交叉项，变成**纯平方加权和**：

$$
x^{\top} P x = x^{\top} Q \Lambda Q^{\top} x = (Q^{\top}x)^{\top} \Lambda (Q^{\top}x) = z^{\top} \Lambda z = \sum_{i=1}^{n} \lambda_i z_i^2
$$

只要有一个 $\lambda_k \le 0$，我们就可以取 $z = e_k$ 让上式 $\le 0$；所以必须所有 $\lambda_i > 0$，才能保证无论怎么选 $x \neq 0$，碗底永远严格朝上！

> [!warning] 超级高频易错点！
> **$P \succ 0$（或课件写的 $P > 0$）绝对不等于“矩阵里每个元素都是正数”！**
> - 反例 1（正定但含负数）：$P = \begin{bmatrix} 4 & -2 \\ -2 & 4 \end{bmatrix}$ 特征值为 $6, 2 > 0$，它是正定的！
> - 反例 2（全为正数却不正定）：$P = \begin{bmatrix} 1 & 2 \\ 2 & 1 \end{bmatrix}$ 特征值为 $3, -1$，它不是正定的！

> [!tip] 考试必备：判定对称矩阵 $P$ 正定的四大等价方法
> 1. **定义法**：对任意 $x \neq 0$，$x^{\top}Px > 0$；
> 2. **特征值法**：所有特征值 $\lambda_i > 0$；
> 3. **顺序主子式法（Sylvester 判据）**：左上角所有 $k \times k$ 子矩阵的行列式全部严格大于 $0$（$k=1, \dots, n$）；
> 4. **Cholesky 测试法**：跑一遍 Cholesky 分解（§5），全程开根号内部始终 $> 0$、顺利跑完不崩溃！

### 4.8 矩阵的平方根（Square Roots of a Matrix）

> [!note] 定义与定理 4.8（Part 1 p. 37）
> 若实矩阵 $N$ 满足 $N^{\top} N = P$，则称 $N$ 是实对称矩阵 $P$ 的一个**平方根（Square Root）**。（注意 $(N^{\top}N)^{\top} = N^{\top}N$ 自动对称。）
>
> **定理**：实对称矩阵 $P \succeq 0$（半正定）$\iff$ 存在矩阵 $N$ 使得 $P = N^{\top} N$。

**证明（$\Leftarrow$ 方向）**：

$$
x^{\top} P x = x^{\top} N^{\top} N x = (Nx)^{\top}(Nx) = \|Nx\|^2 \ge 0 \qquad \blacksquare
$$

（$\Rightarrow$ 方向构造：由谱分解 $P = Q\Lambda Q^{\top}$ 且 $\lambda_i \ge 0$，直接取 $N = \Lambda^{1/2} Q^{\top}$ 或对称平方根 $N = Q\Lambda^{1/2}Q^{\top}$，均有 $N^{\top}N = P$。）

> **一句点透**：在实数里，$a \ge 0 \iff a = b^2$；在矩阵世界里，**半正定就是矩阵版的“$\ge 0$”**，$P = N^{\top}N$ 就是矩阵版的“能开平方”！下一节的 Cholesky 分解 $A = LL^{\top}$，就是取 $N = L^{\top}$ 的下三角平方根。

---

## 5. Cholesky 分解（Cholesky Decomposition）与 $LDL^{\top}$ 分解

### 5.1 为什么需要 Cholesky 分解？

如果你手里的矩阵 $A$ 不仅是方阵，而且已经确认是**对称正定矩阵（SPD）**（例如机器人动力学中的质量惯性矩阵 $M(q)$、卡尔曼滤波中的协方差矩阵 $\Sigma$、最小二乘的正规矩阵 $A^{\top}A$），那么直接用普通 LU 分解就太“浪费对称性”了！

**Cholesky 分解**是 LU 分解在对称正定矩阵上的“豪华定制版”：
- **对称性让 $U$ 直接变成 $L^{\top}$**：只需算一个下三角矩阵 $L$，**存储空间减半**；
- **计算量减半**：约 $\frac{1}{3}n^3$ 次浮点运算（是 LU 分解 $\frac{2}{3}n^3$ 的整整一半）；
- **天然数值稳定、无需选主元**：永远不会出现零主元；
- **自带正定性“体检仪”**：算法过程中一旦遇到根号内 $\le 0$，立刻证明原矩阵不是正定的！

### 5.2 严格定理与维度/条件拆解

> [!note] 定理 5.1（Cholesky 分解定理，Part 2 p. 5）
> 每一个实**对称正定（Symmetric Positive Definite, SPD）**方阵 $A \in \mathbb{R}^{n \times n}$ 都存在**唯一（Unique）**的分解：
>
> $$
> A = L L^{\top}
> $$
>
> 其中 $L \in \mathbb{R}^{n \times n}$ 是**主对角线元素全部严格大于 $0$**（$l_{ii} > 0$）的下三角矩阵。

### 5.3 逐列递推算法与公式推导（补全课件 Part 2, p. 8–9）

将 $A = LL^{\top}$ 展开对比元素：

$$
\begin{bmatrix} a_{11} & a_{12} & \cdots & a_{1n} \\ a_{21} & a_{22} & \cdots & a_{2n} \\ \vdots & \vdots & \ddots & \vdots \\ a_{n1} & a_{n2} & \cdots & a_{nn} \end{bmatrix}
=
\begin{bmatrix} l_{11} & 0 & \cdots & 0 \\ l_{21} & l_{22} & \cdots & 0 \\ \vdots & \vdots & \ddots & \vdots \\ l_{n1} & l_{n2} & \cdots & l_{nn} \end{bmatrix}
\begin{bmatrix} l_{11} & l_{21} & \cdots & l_{n1} \\ 0 & l_{22} & \cdots & l_{n2} \\ \vdots & \vdots & \ddots & \vdots \\ 0 & 0 & \cdots & l_{nn} \end{bmatrix}
$$

- 看第 $k$ 行与第 $k$ 列的交点 $a_{kk}$：等于 $L$ 的第 $k$ 行与自身的内积，即 $a_{kk} = \sum_{s=1}^{k} l_{ks}^2 = l_{kk}^2 + \sum_{s=1}^{k-1} l_{ks}^2$。
- 看第 $j$ 行（$j > k$）与第 $k$ 列的交点 $a_{jk}$：等于 $L$ 的第 $j$ 行与第 $k$ 行的内积（$s > k$ 时 $l_{ks}=0$），即 $a_{jk} = \sum_{s=1}^{k} l_{js} l_{ks} = l_{jk} l_{kk} + \sum_{s=1}^{k-1} l_{js} l_{ks}$。

整理得到**逐列计算（从第 $k=1$ 列算到第 $n$ 列）的标准递推公式**（课件 Part 2, p. 9 红框）：

- **先算该列对角元（开根号）**：
  $$l_{kk} = \left( a_{kk} - \sum_{s=1}^{k-1} l_{ks}^2 \right)^{1/2}$$
- **再算该列下方各元素（$j = k+1, \dots, n$，做除法）**：
  $$l_{jk} = \left( a_{jk} - \sum_{s=1}^{k-1} l_{js} l_{ks} \right) \bigg/ l_{kk}$$

### 5.4 一步不跳手算例题：Cholesky 与 $LDL^{\top}$ 实战（补全课件 Part 2, p. 9 & p. 13）

> [!example] 例题 5.1：手算 $3 \times 3$ 对称正定矩阵的 Cholesky 分解与 $LDL^{\top}$ 分解
> 已知对称矩阵：
> $$
> A = \begin{bmatrix} 4 & 2 & -2 \\ 2 & 10 & 2 \\ -2 & 2 & 5 \end{bmatrix}
> $$
> （1）求其 Cholesky 分解 $A = LL^{\top}$；（2）将其改写为等价的 $A = L_1 D L_1^{\top}$ 形式。

**（1）逐列计算 $L$（与课件 p. 9 表格逐项核对）**

**第 1 列（$k = 1$）**：
1. 对角元 $l_{11} = \sqrt{a_{11}} = \sqrt{4} = 2$
2. 下方元素 $l_{21} = \frac{a_{21}}{l_{11}} = \frac{2}{2} = 1$
3. 下方元素 $l_{31} = \frac{a_{31}}{l_{11}} = \frac{-2}{2} = -1$

**第 2 列（$k = 2$）**：
4. 对角元 $l_{22} = \sqrt{a_{22} - l_{21}^2} = \sqrt{10 - 1^2} = \sqrt{9} = 3$
5. 下方元素 $l_{32} = \frac{a_{32} - l_{31} l_{21}}{l_{22}} = \frac{2 - (-1)(1)}{3} = \frac{3}{3} = 1$

**第 3 列（$k = 3$）**：
6. 对角元 $l_{33} = \sqrt{a_{33} - l_{31}^2 - l_{32}^2} = \sqrt{5 - (-1)^2 - 1^2} = \sqrt{3}$

拼出最终下三角因子 $L$：

$$
L = \begin{bmatrix} 2 & 0 & 0 \\ 1 & 3 & 0 \\ -1 & 1 & \sqrt{3} \end{bmatrix}
$$

> **验算 $LL^{\top} = A$**：
> $$
> \begin{bmatrix} 2 & 0 & 0 \\ 1 & 3 & 0 \\ -1 & 1 & \sqrt{3} \end{bmatrix}
> \begin{bmatrix} 2 & 1 & -1 \\ 0 & 3 & 1 \\ 0 & 0 & \sqrt{3} \end{bmatrix}
> = \begin{bmatrix} 4 & 2 & -2 \\ 2 & 1+9 & -1+3 \\ -2 & -1+3 & 1+1+3 \end{bmatrix}
> = \begin{bmatrix} 4 & 2 & -2 \\ 2 & 10 & 2 \\ -2 & 2 & 5 \end{bmatrix} = A \quad \checkmark
> $$

**（2）改写为 $LDL^{\top}$ 格式（补全课件 p. 13 红框）**

把 $L$ 的每一列都除以该列的对角元（即抽离出对角矩阵 $D' = \operatorname{diag}(2, 3, \sqrt{3})$），得到单位下三角矩阵 $L_1 = L D'^{-1}$ 和正对角矩阵 $D = (D')^2$：

$$
L_1 = \begin{bmatrix} 2/2 & 0 & 0 \\ 1/2 & 3/3 & 0 \\ -1/2 & 1/3 & \sqrt{3}/\sqrt{3} \end{bmatrix}
= \begin{bmatrix} 1 & 0 & 0 \\ 1/2 & 1 & 0 \\ -1/2 & 1/3 & 1 \end{bmatrix}, \qquad
D = \begin{bmatrix} 2^2 & 0 & 0 \\ 0 & 3^2 & 0 \\ 0 & 0 & (\sqrt{3})^2 \end{bmatrix}
= \begin{bmatrix} 4 & 0 & 0 \\ 0 & 9 & 0 \\ 0 & 0 & 3 \end{bmatrix}
$$

**看一眼 $L_1$ 和 $D$！** 原来讨厌的无理数 $\sqrt{3}$ **彻底消失了**，全部变成干净的有理数与整数！这就是为什么工程库非常喜欢用 $LDL^{\top}$ 变体！

### 5.5 存在唯一性证明：从 $LU \to LDL^{\top} \to LL^{\top}$（课件 Part 2, p. 10）

只需 8 步，就能从 LU 分解直接推导出 Cholesky 分解的存在性与唯一性：

1. 因为 $A$ 是 $n \times n$ 实对称正定矩阵（必非奇异，且所有顺序主子式 $>0$），所以存在 LU 分解 $A = LU$；
2. 固定 $L$ 为**单位下三角矩阵**（主对角线全为 $1$）；
3. 在该约定下，LU 分解是**唯一**的；
4. 把 $U$ 的主对角元提取出来组成对角阵 $D = \operatorname{diag}(u_{11}, \dots, u_{nn})$，令 $M^{\top} := D^{-1} U$，则 $M^{\top}$ 是单位上三角矩阵（$M$ 是单位下三角矩阵），且 $U = DM^{\top}$；
5. 于是 $A = L D M^{\top}$。利用对称性 $A = A^{\top}$，得 $L D M^{\top} = (L D M^{\top})^{\top} = M D L^{\top}$；
6. 因为 $L, M$ 都是单位下三角，$DM^{\top}, DL^{\top}$ 都是上三角，由步骤 3 的**唯一性**立得 $L = M$，故 $A = L D L^{\top}$；
7. 因为 $A \succ 0$，令 $z = L^{\top} x$（$L$ 可逆故 $z$ 可取任意非零向量），有 $x^{\top} A x = z^{\top} D z = \sum_{i=1}^n d_{ii} z_i^2 > 0$，因此 **$D$ 的所有对角元 $d_{ii} > 0$**（可以放心开根号！）；
8. 令 $G = L \operatorname{diag}(\sqrt{d_{11}}, \dots, \sqrt{d_{nn}})$，则 $G$ 是主对角元全正的下三角矩阵，且：
   $$A = G G^{\top} \qquad \blacksquare$$

### 5.6 Cholesky 与 $LDL^{\top}$ 的等价互转（课件 Part 2, p. 11–12）

对任何对称正定矩阵 $A$，以下两种唯一分解完全等价、可自由互转：

- **$LDL^{\top} \Longrightarrow LL^{\top}$**：令 $L = L_1 \sqrt{D}$，则 $LL^{\top} = L_1 (\sqrt{D})(\sqrt{D})^{\top} L_1^{\top} = L_1 D L_1^{\top} = A$。
- **$LL^{\top} \Longrightarrow LDL^{\top}$**：设 $D'$ 为与 $L$ 对角元相同的对角阵，令 $L_1 = L (D')^{-1}$（每列除以对角元变单位下三角），$D = (D')^2$，则 $A = (L_1 D')(L_1 D')^{\top} = L_1 D L_1^{\top}$。

> [!tip] 机器人工程关联（Cholesky 分解）
> 1. **机器人动力学求加速度（[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)）**：拉格朗日方程 $M(q)\ddot{q} + C(q,\dot{q})\dot{q} + g(q) = \tau$ 中的质量惯性矩阵 $M(q)$ 永远是**对称正定**的！正向动力学仿真每毫秒都要解 $M(q)\ddot{q} = \tau_{\text{eff}}$，用 Cholesky 分解比 LU 快一倍。
> 2. **状态估计与粒子滤波采样（[Lecture 10 状态观测器与概率估计](/posts/air5023/10-state-observer/)）**：在卡尔曼滤波（Kalman Filter）与蒙特卡洛定位中，如何生成服从多维高斯分布 $\mathcal{N}(\mu, \Sigma)$ 的随机噪声？把协方差矩阵做 Cholesky 分解 $\Sigma = LL^{\top}$，只需采样标准正态向量 $z \sim \mathcal{N}(0, I)$，计算 $x = \mu + Lz$，其协方差恰好为 $L \operatorname{Cov}(z) L^{\top} = LL^{\top} = \Sigma$！

> [!warning] 易错警报（Cholesky 分解）
> - Cholesky 严格要求**对称正定**！如果矩阵只是**半正定**（存在 $0$ 特征值），分母 $l_{kk}$ 会变成 $0$ 导致除零崩溃。此时需加微小正则项 $A + \epsilon I$，或改用带选主元的 $LDL^{\top}$ / 谱分解。

---

## 6. 谱分解（Spectral Decomposition）与相似对角化（Similar Diagonalisation）

### 6.1 为什么需要谱分解？

矩阵乘法最烦人的地方在于“各个维度缠绕在一起”（矩阵有非对角元）。如果让你算 $S^{100}$ 或者控制理论里的状态转移矩阵指数 $e^{St} = I + St + \frac{1}{2!}S^2 t^2 + \cdots$，直接硬乘简直要命！

**谱分解（Spectral Decomposition）** 把矩阵放到它自己的“天然坐标轴（特征向量）”下观察——在这套坐标系里，矩阵变成了一个**纯对角矩阵 $\Lambda$**！于是：

$$
S^k = (Q\Lambda Q^{\top})^k = Q \Lambda^k Q^{\top}, \qquad
e^{S} = Q e^{\Lambda} Q^{\top} = Q \operatorname{diag}(e^{\lambda_1}, \dots, e^{\lambda_m}) Q^{\top}
$$

原本复杂到崩溃的矩阵幂次、矩阵指数、矩阵求逆、矩阵开方，瞬间退化成**对角线上几个实数的普通运算**！

> [!info]- 🔧 前置知识速补：复习特征值与秩-1 外积矩阵 $e_i e_i^{\top}$
> 1. **特征值与特征向量（[Lecture 2](/posts/air5023/02-linear-algebra-i/)）**：如果非零向量 $v$ 被矩阵 $A$ 作用后**方向不变，只变长短（或反向）**，即 $Av = \lambda v$，那么 $\lambda$ 是特征值，$v$ 是特征向量。求解公式：先解特征方程 $\det(\lambda I - A) = 0$ 得 $\lambda$，再解齐次方程 $(\lambda I - A)v = 0$ 得 $v$。
> 2. **内积 vs. 外积（Outer Product）**：
>    - 列向量 $e_i$（$k \times 1$）的**内积** $e_i^{\top} e_i$ 是 $(1\times k)(k\times 1) = 1\times 1$ 的**标量**（长度平方）。
>    - **外积** $e_i e_i^{\top}$ 是 $(k\times 1)(1\times k) = k\times k$ 的**方阵**！它的每一列都是 $e_i$ 的倍数，所以它的**秩永远是 1（Rank-1 Matrix）**，而且它恰恰是把任意向量投影到单位方向 $e_i$ 上的投影矩阵！

### 6.2 实对称矩阵的谱定理（Spectral Theorem）

> [!note] 定理 6.1（谱分解定理，Part 2 p. 15–16）
> 如果 $S \in \mathbb{R}^{m \times m}$ 是**实对称方阵**，则存在（在特征值顺序与特征向量正负号固定意义下唯一的）正交分解：
>
> $$
> S = Q \Lambda Q^{\top}
> $$
>
> 其中：
> - $Q = [e_1, e_2, \dots, e_m]$ 是 $m \times m$ 的**正交矩阵**（$Q^{-1} = Q^{\top}$），各列是 $S$ 的单位化、两两正交的特征向量；
> - $\Lambda = \operatorname{diag}(\lambda_1, \lambda_2, \dots, \lambda_m)$ 是由实特征值组成的对角矩阵。

**秩-1 外积展开形式（补全课件 Part 2, p. 16 图像推导）**：
把 $Q\Lambda Q^{\top}$ 按列乘行展开，任意实对称矩阵都可以写成 **$m$ 个秩-1 投影矩阵的加权和**（这也叫**特征分解定理 Eigen Decomposition Theorem**）：

$$
S_{(m\times m)} = \begin{bmatrix} e_1 & e_2 & \cdots & e_m \end{bmatrix}
\begin{bmatrix} \lambda_1 & & \\ & \ddots & \\ & & \lambda_m \end{bmatrix}
\begin{bmatrix} e_1^{\top} \\ e_2^{\top} \\ \vdots \\ e_m^{\top} \end{bmatrix}
= \lambda_1 e_1 e_1^{\top} + \lambda_2 e_2 e_2^{\top} + \cdots + \lambda_m e_m e_m^{\top}
= \sum_{i=1}^{m} \lambda_i e_i e_i^{\top}
$$

> **核心结论（Part 2, p. 16）**：任何对称矩阵都可以仅用它的特征值和单位特征向量完全重构出来！

### 6.3 一步不跳手算例题 A：实对称矩阵的谱分解

> [!example] 例题 6.1：手算 $2 \times 2$ 实对称矩阵的谱分解与秩-1 重构
> 对实对称矩阵 $S = \begin{bmatrix} 5 & 2 \\ 2 & 2 \end{bmatrix}$ 做谱分解 $S = Q \Lambda Q^{\top}$，并验证其秩-1 外积展开。

**第 1 步：求特征值**

$$
\det(\lambda I - S) = \begin{vmatrix} \lambda - 5 & -2 \\ -2 & \lambda - 2 \end{vmatrix} = (\lambda - 5)(\lambda - 2) - 4 = \lambda^2 - 7\lambda + 6 = (\lambda - 6)(\lambda - 1) = 0
$$

得到两个实特征值：$\lambda_1 = 6, \; \lambda_2 = 1$（全大于 $0$，顺便看出 $S$ 对称正定）。

**第 2 步：求特征向量并单位化**
- 当 $\lambda_1 = 6$ 时，解 $(6I - S)v = 0$：
  $$\begin{bmatrix} 1 & -2 \\ -2 & 4 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix} \implies x_1 = 2x_2 \implies v_1 = \begin{bmatrix} 2 \\ 1 \end{bmatrix}$$
  归一化（长度 $\|v_1\| = \sqrt{2^2+1^2} = \sqrt{5}$）：$q_1 = \frac{1}{\sqrt{5}} \begin{bmatrix} 2 \\ 1 \end{bmatrix}$。
- 当 $\lambda_2 = 1$ 时，解 $(1I - S)v = 0$：
  $$\begin{bmatrix} -4 & -2 \\ -2 & -1 \end{bmatrix} \begin{bmatrix} x_1 \\ x_2 \end{bmatrix} = \begin{bmatrix} 0 \\ 0 \end{bmatrix} \implies x_2 = -2x_1 \implies v_2 = \begin{bmatrix} -1 \\ 2 \end{bmatrix}$$
  归一化（长度 $\|v_2\| = \sqrt{5}$）：$q_2 = \frac{1}{\sqrt{5}} \begin{bmatrix} -1 \\ 2 \end{bmatrix}$。

*验算正交性*：$q_1^{\top} q_2 = \frac{1}{5}(2(-1) + 1(2)) = 0$ ✓！

**第 3 步：拼出 $S = Q\Lambda Q^{\top}$ 与秩-1 重构验证**

$$
Q = \frac{1}{\sqrt{5}} \begin{bmatrix} 2 & -1 \\ 1 & 2 \end{bmatrix}, \qquad
\Lambda = \begin{bmatrix} 6 & 0 \\ 0 & 1 \end{bmatrix}
$$

用秩-1 外积和验证：

$$
\lambda_1 q_1 q_1^{\top} + \lambda_2 q_2 q_2^{\top}
= 6 \cdot \frac{1}{5} \begin{bmatrix} 4 & 2 \\ 2 & 1 \end{bmatrix} + 1 \cdot \frac{1}{5} \begin{bmatrix} 1 & -2 \\ -2 & 4 \end{bmatrix}
= \frac{1}{5} \begin{bmatrix} 24+1 & 12-2 \\ 12-2 & 6+4 \end{bmatrix}
= \begin{bmatrix} 5 & 2 \\ 2 & 2 \end{bmatrix} = S \quad \checkmark
$$

### 6.4 一般非对称方阵的相似对角化（Similar Diagonalisation）

如果方阵 $S \in \mathbb{R}^{n \times n}$ **不是对称矩阵**怎么办？它还能对角化吗？

> [!note] 定理 6.2（相似对角化定理，Part 2 p. 17–19）
> 设 $S \in \mathbb{R}^{n \times n}$ 为一般方阵。$S$ 可以相似对角化的**充要条件**是 **$S$ 拥有 $n$ 个线性无关的特征向量**。此时存在可逆矩阵 $U = [v_1, \dots, v_n]$ 使得：
>
> $$
> S = U \Lambda U^{-1} \qquad (\text{等价于 } U^{-1} S U = \Lambda)
> $$
>
> **与谱分解的根本区别**：这里的 $U$ 只要求**可逆**，**不再是正交矩阵**（$U^{-1} \neq U^{\top}$）！

**推导（Part 2, p. 18）**：把 $S v_i = \lambda_i v_i$ 拼成列矩阵乘法，有 $SU = S[v_1, \dots, v_n] = [\lambda_1 v_1, \dots, \lambda_n v_n] = U\Lambda$；因为 $v_1, \dots, v_n$ 线性无关，$U$ 可逆，两边右乘 $U^{-1}$ 即得 $S = U\Lambda U^{-1}$。$\square$

**考试/做题标准三步判别流程（Part 2, p. 19）**：
1. **先看是否实对称**：若是实对称矩阵 $\implies$ 必可（正交）对角化，直接通关！
2. **再看特征值是否互异**：若 $A$ 有 $n$ 个互不相同的特征值 $\implies$ 必可对角化（**充分非必要条件**）。
3. **若有 $k$ 重特征根 $\lambda^*$**：必须动手求解 $(\lambda^* I - A)x = 0$，检查其解空间维数（**几何重数 Geometric Multiplicity** $= n - \operatorname{rank}(\lambda^* I - A)$）是否等于 $k$（**代数重数 Algebraic Multiplicity**）。相等则可对角化；小于 $k$ 则“特征向量不够用”，不可对角化！

### 6.5 一步不跳手算例题 B：含重根的非对称 $3 \times 3$ 矩阵（课件 Part 2, p. 20）

> [!example] 例题 6.2：判定可对角化并求 $P^{-1}AP = D$
> 已知非对称矩阵：
> $$
> A = \begin{bmatrix} 1 & 2 & -3 \\ -1 & 4 & -3 \\ 1 & -2 & 5 \end{bmatrix}
> $$
> 判断 $A$ 是否可对角化；如果可以，求可逆矩阵 $P$ 使 $P^{-1}AP = D$ 为对角矩阵。

**第 1 步：计算特征多项式（巧用行列式性质，不硬展！）**

$$
\det(\lambda I - A) = \begin{vmatrix} \lambda - 1 & -2 & 3 \\ 1 & \lambda - 4 & 3 \\ -1 & 2 & \lambda - 5 \end{vmatrix}
$$

- 把第 3 行加到第 2 行（不改变行列式值）：
  $$\begin{vmatrix} \lambda - 1 & -2 & 3 \\ 0 & \lambda - 2 & \lambda - 2 \\ -1 & 2 & \lambda - 5 \end{vmatrix} = (\lambda - 2) \begin{vmatrix} \lambda - 1 & -2 & 3 \\ 0 & 1 & 1 \\ -1 & 2 & \lambda - 5 \end{vmatrix}$$
- 把第 2 列从第 3 列减去：
  $$(\lambda - 2) \begin{vmatrix} \lambda - 1 & -2 & 5 \\ 0 & 1 & 0 \\ -1 & 2 & \lambda - 7 \end{vmatrix} = (\lambda - 2)\big[(\lambda - 1)(\lambda - 7) - (-1)(5)\big] = (\lambda - 2)(\lambda^2 - 8\lambda + 12) = (\lambda - 2)^2 (\lambda - 6)$$

得到特征值：$\lambda_1 = \lambda_2 = 2$（二重根），$\lambda_3 = 6$（单根）。

**第 2 步：检验重根 $\lambda = 2$ 能否提供 2 个线性无关的特征向量**

写出齐次方程 $(2I - A)x = 0$ 的系数矩阵：

$$
2I - A = \begin{bmatrix} 1 & -2 & 3 \\ 1 & -2 & 3 \\ -1 & 2 & -3 \end{bmatrix} \;\xrightarrow{\text{行化简}}\; \begin{bmatrix} 1 & -2 & 3 \\ 0 & 0 & 0 \\ 0 & 0 & 0 \end{bmatrix}
$$

系数矩阵的秩为 $1$，自由变量有 $3 - 1 = 2$ 个！几何重数 $2 =$ 代数重数 $2$，**特征向量没有退化，故 $A$ 可对角化！**
由唯一独立方程 $x_1 - 2x_2 + 3x_3 = 0 \implies x_1 = 2x_2 - 3x_3$，任取两组线性无关的自由变量赋值：
- 令 $x_2 = 0, x_3 = 1 \implies x_1 = -3$，得 $v_1 = [-3, 0, 1]^{\top}$；
- 令 $x_2 = 1, x_3 = 0 \implies x_1 = 2$，得 $v_2 = [2, 1, 0]^{\top}$。

**第 3 步：求单根 $\lambda = 6$ 对应的特征向量**

写出 $(6I - A)x = 0$ 的系数矩阵并做行化简：

$$
6I - A = \begin{bmatrix} 5 & -2 & 3 \\ 1 & 2 & 3 \\ -1 & 2 & 1 \end{bmatrix}
\;\xrightarrow{R_1 \leftrightarrow R_2}\;
\begin{bmatrix} 1 & 2 & 3 \\ 5 & -2 & 3 \\ -1 & 2 & 1 \end{bmatrix}
\;\xrightarrow{\substack{R_2 - 5R_1 \\ R_3 + R_1}}\;
\begin{bmatrix} 1 & 2 & 3 \\ 0 & -12 & -12 \\ 0 & 4 & 4 \end{bmatrix}
\;\longrightarrow\;
\begin{bmatrix} 1 & 0 & 1 \\ 0 & 1 & 1 \\ 0 & 0 & 0 \end{bmatrix}
$$

即 $x_1 = -x_3, \; x_2 = -x_3$。取 $x_3 = -1$，得 $v_3 = [1, 1, -1]^{\top}$。

**第 4 步：组装 $P$ 与 $D$**

$$
P = \begin{bmatrix} -3 & 2 & 1 \\ 0 & 1 & 1 \\ 1 & 0 & -1 \end{bmatrix}, \qquad
D = \begin{bmatrix} 2 & 0 & 0 \\ 0 & 2 & 0 \\ 0 & 0 & 6 \end{bmatrix}, \qquad
P^{-1} A P = D
$$

> *温馨提示*：$P$ 的列顺序与 $D$ 的对角元顺序必须**严格一一对应**！

### 6.6 几何直觉、机器人关联与易错警报

- **几何直觉**（课件推荐 B 站视频：`BV1mm4y1i7ex` 从 6:23 开始）：对角化就是“找到矩阵自带的天然坐标系”。沿特征向量方向输入一个向量，矩阵只做纯粹的拉伸或压缩，绝不偏转方向。
- **机器人工程关联**：
  - **刚体惯性张量主轴（[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)）**：三维刚体的转动惯量张量 $I \in \mathbb{R}^{3 \times 3}$ 是**实对称正定矩阵**。对 $I$ 做谱分解 $I = Q \Lambda Q^{\top}$，$Q$ 的三列就是刚体的**惯性主轴（Principal Axes）**，$\Lambda$ 的对角元就是**主转动惯量（Principal Moments of Inertia）**——把连杆坐标系对齐主轴后，欧拉动力学方程里的惯性积交叉项全部消失！
  - **线性系统稳定性分析**：连续系统 $\dot{x} = Ax$ 的解是 $x(t) = e^{At} x(0) = U e^{\Lambda t} U^{-1} x(0)$，系统稳不稳定完全看特征值实部是否全为负。

> [!warning] 易错警报（谱分解与对角化）
> 1. **切勿对非对称矩阵套用 $Q^{\top}$！** 非对称矩阵即使可对角化，也是 $U \Lambda U^{-1}$，其 $U$ 一般**不是正交矩阵**，不能把 $U^{-1}$ 偷懒写成 $U^{\top}$。
> 2. **不是所有方阵都可对角化！** 经典反例——剪切矩阵 $A = \begin{bmatrix} 1 & 1 \\ 0 & 1 \end{bmatrix}$ 有二重根 $\lambda=1$，但 $(I-A)x=0$ 只有 1 个独立特征向量 $[1,0]^{\top}$，无法对角化。

---

## 7. 奇异值分解（Singular Value Decomposition, SVD）——终极万能分解

### 7.1 为什么需要 SVD？

回顾前面四种分解的“准入门槛”：
- LU 要求方阵（且主元非零）；
- Cholesky 要求对称正定方阵；
- 谱分解要求实对称方阵；
- 相似对角化要求方阵且特征向量凑够 $n$ 个。

可是现实世界和机器人学里的矩阵，十有八九都是**既不是方阵、也不对称、甚至还可能不满秩的任意 $m \times n$ 矩阵**（例如：7 自由度冗余机械臂的 $6 \times 7$ 雅可比矩阵 $J$、一张 $720 \times 1080$ 的相机图像矩阵、用户-商品评分矩阵）！

有没有一种像谱分解一样优雅（左右都是正交旋转、中间纯拉伸），却**对矩阵形状、对称性、满不满秩零要求**的终极分解？——答案就是线性代数皇冠上的明珠：**奇异值分解（Singular Value Decomposition, SVD）**！

> [!info]- 🔧 前置知识速补：长方形对角矩阵（Rectangular Diagonal Matrix，Part 2 p. 23）
> 谁说对角矩阵必须是正方形的？只要一个 $m \times n$ 矩阵 $\Sigma$ 满足**所有非对角元 $\Sigma_{ij} = 0$（$i \neq j$）**，它就是**长方形对角矩阵**：
> - **高瘦矩阵（$m > n$）**：上方是一个 $n \times n$ 对角方阵 $\Sigma_d$，下方用零行补齐：$\Sigma = \begin{bmatrix} \Sigma_d \\ 0 \end{bmatrix}$。
> - **矮胖矩阵（$m < n$）**：左方是一个 $m \times m$ 对角方阵 $\Sigma_d$，右方用零列补齐：$\Sigma = \begin{bmatrix} \Sigma_d & 0 \end{bmatrix}$。
>
> 它的对角线共有 $\min(m, n)$ 个位置，其中非零正数的个数恰好等于矩阵的秩 $r = \operatorname{rank}(A)$！

### 7.2 SVD 严格定理与维度图解（补全课件 Part 2, p. 24–25）

> [!note] 定理 7.1（SVD 定理，Part 2 p. 24）
> **任意**实矩阵 $A \in \mathbb{R}^{m \times n}$ 都存在奇异值分解：
>
> $$
> A = U \Sigma V^{\top}
> $$
>
> 其中：
> - **$U \in \mathbb{R}^{m \times m}$**：**正交矩阵**（$UU^{\top} = U^{\top}U = I_m$），其列向量 $u_1, \dots, u_m$ 是 $AA^{\top}$ 的单位正交特征向量，称为**左奇异向量（Left Singular Vectors）**；
> - **$V \in \mathbb{R}^{n \times n}$**：**正交矩阵**（$VV^{\top} = V^{\top}V = I_n$），其列向量 $v_1, \dots, v_n$ 是 $A^{\top}A$ 的单位正交特征向量，称为**右奇异向量（Right Singular Vectors）**；
> - **$\Sigma \in \mathbb{R}^{m \times n}$**：长方形对角矩阵，主对角线上前 $r = \operatorname{rank}(A)$ 个位置存放严格大于 $0$ 的**奇异值（Singular Values）**，按**从大到小降序排列**：
>   $$\sigma_1 \ge \sigma_2 \ge \cdots \ge \sigma_r > 0, \qquad \sigma_i = \sqrt{\lambda_i(A^{\top}A)} = \sqrt{\lambda_i(AA^{\top})}$$
>   其余对角位置（若有）全为 $0$。

**维度结构图解：Full SVD vs. Thin/Reduced SVD（补全课件 Part 2, p. 25 阴影方块图）**

课件第 25 页用两组典型尺寸（高瘦 $5 \times 3$ 与矮胖 $3 \times 5$）揭示了 SVD 的维度对齐秘密：

1. **高瘦矩阵 $A$（$5 \times 3$，$m > n$）**：
   $$
   \underbrace{A}_{5 \times 3} = \underbrace{\begin{bmatrix} u_1 & u_2 & u_3 & \color{gray}{u_4} & \color{gray}{u_5} \end{bmatrix}}_{U\;(5 \times 5)}
   \underbrace{\begin{bmatrix} \sigma_1 & 0 & 0 \\ 0 & \sigma_2 & 0 \\ 0 & 0 & \sigma_3 \\ \color{gray}{0} & \color{gray}{0} & \color{gray}{0} \\ \color{gray}{0} & \color{gray}{0} & \color{gray}{0} \end{bmatrix}}_{\Sigma\;(5 \times 3)}
   \underbrace{\begin{bmatrix} v_1^{\top} \\ v_2^{\top} \\ v_3^{\top} \end{bmatrix}}_{V^{\top}\;(3 \times 3)}
   $$
   注意灰色部分：$U$ 多出来的最后 2 列（左零空间基）在相乘时全部撞上 $\Sigma$ 底部的 2 行全零！因此去掉灰色部分后得到的**精简 SVD（Thin/Economy SVD）** $A = U_{5\times 3} \Sigma_{3\times 3} V^{\top}_{3\times 3}$ 与原矩阵完全相等！

2. **矮胖矩阵 $A$（$3 \times 5$，$m < n$）**：
   $$
   \underbrace{A}_{3 \times 5} = \underbrace{\begin{bmatrix} u_1 & u_2 & u_3 \end{bmatrix}}_{U\;(3 \times 3)}
   \underbrace{\begin{bmatrix} \sigma_1 & 0 & 0 & \color{gray}{0} & \color{gray}{0} \\ 0 & \sigma_2 & 0 & \color{gray}{0} & \color{gray}{0} \\ 0 & 0 & \sigma_3 & \color{gray}{0} & \color{gray}{0} \end{bmatrix}}_{\Sigma\;(3 \times 5)}
   \underbrace{\begin{bmatrix} v_1^{\top} \\ v_2^{\top} \\ v_3^{\top} \\ \color{gray}{v_4^{\top}} \\ \color{gray}{v_5^{\top}} \end{bmatrix}}_{V^{\top}\;(5 \times 5)}
   $$
   同样地，$\Sigma$ 右侧的 2 列全零撞上了 $V^{\top}$ 底部的 2 行（右零空间 $\ker(A)$ 的基向量！）。在工程上，只要保留前 $r = \operatorname{rank}(A)$ 个奇异值，就得到最紧凑的**紧凑 SVD（Compact SVD）**：$A = U_r \Sigma_r V_r^{\top}$。

### 7.3 SVD 的完整推导（从 $A^{\top}A$ 出发一步步构造）

如何把 $U, \Sigma, V$ 严密地“变”出来？只需要三步：

1. **找输入空间的正交主轴 $V$**：由命题 4.4，$A^{\top}A$ 是 $n \times n$ 实对称半正定矩阵，做谱分解得 $A^{\top} A = V \Lambda V^{\top}$，其中 $v_1, \dots, v_n$ 标准正交，特征值降序排列 $\lambda_1 \ge \cdots \ge \lambda_r > 0 = \lambda_{r+1} = \cdots = \lambda_n$。定义奇异值 $\sigma_i = \sqrt{\lambda_i} > 0$（$i=1, \dots, r$）。
2. **用映射定义输出空间的正交主轴 $U$**：对每个 $i = 1, \dots, r$，直接定义：
   $$u_i := \frac{1}{\sigma_i} A v_i \quad \Longleftrightarrow \quad A v_i = \sigma_i u_i$$
   **奇迹验证——这批 $u_i$ 自动标准正交！**
   $$u_i^{\top} u_j = \frac{(Av_i)^{\top}(Av_j)}{\sigma_i \sigma_j} = \frac{v_i^{\top} (A^{\top} A v_j)}{\sigma_i \sigma_j} = \frac{v_i^{\top} (\sigma_j^2 v_j)}{\sigma_i \sigma_j} = \frac{\sigma_j}{\sigma_i} (v_i^{\top} v_j) = \begin{cases} 1, & i = j \\ 0, & i \neq j \end{cases}$$
3. **补全并打包**：把 $u_1, \dots, u_r$ 扩充为 $\mathbb{R}^m$ 的完整标准正交基 $U = [u_1, \dots, u_m]$；注意对 $i > r$ 有 $\|Av_i\|^2 = v_i^{\top} A^{\top} A v_i = 0 \implies A v_i = 0$。将所有 $A v_i = \sigma_i u_i$（$i \le r$）与 $Av_i = 0$（$i > r$）合并写成矩阵乘法，立得 $AV = U\Sigma$，两边右乘 $V^{\top}$ 即证 $A = U \Sigma V^{\top}$！$\blacksquare$

### 7.4 几何意义：“旋转 $\to$ 拉伸 $\to$ 旋转”（单位圆/球 $\to$ 椭圆/椭球）

把任意向量 $x \in \mathbb{R}^n$ 送进线性变换 $Ax = U \Sigma V^{\top} x$，从右往左看，无论矩阵 $A$ 多么歪斜复杂，它对空间做的动作永远只是**三步简单积木**（课件推荐视频 `BV15k4y1p72z` 从 6:00 开始）：

$$
x \;\xrightarrow{\;V^{\top}\;\text{（第 1 步：正交旋转/反射）}}\; \text{对齐输入主轴}
\;\xrightarrow{\;\Sigma\;\text{（第 2 步：沿轴独立拉伸/压缩 }\sigma_i\text{）}}\; \text{变成正放的椭球}
\;\xrightarrow{\;U\;\text{（第 3 步：正交旋转/反射）}}\; \text{转到最终姿态 } Ax
$$

- **核心几何画面**：在输入空间画一个**单位圆（或单位球）**，经 $A$ 映射后必然变成输出空间里的一个**椭圆（或椭球）**！
  - $V$ 的列向量 = 输入空间里将被拉到椭球主轴的那组互相垂直的半径方向；
  - $\sigma_i$ = 椭球各个半轴的长度（即 $A$ 在该方向上的最大“放大倍数/增益”）；
  - $U$ 的列向量 = 输出空间里椭球半轴最终指向的正交方向！

### 7.5 关键辨析：SVD 与谱分解的关系（详解课件 Part 2, p. 26）

> [!warning] 严密辨析课件 Part 2 第 26 页的两个细节！
> 课件第 26 页的 Remark 写道：
> - “If $A$ is symmetric and positive definite, then SVD = Spectral decomposition: $\text{Spectral}(\lambda_i) = \text{SVD}(\sigma_i^2)$.”
> - “Any matrix has a SVD decomposition, but only symmetric positive definite matrices have a spectral decomposition.”
>
> 为了防止在严谨推导或编程验证中踩坑，请务必搞清下面两条精确的数学事实：
> 1. **关于 $\lambda_i$ 与 $\sigma_i$ 的关系**：
>    - 对于**任意矩阵 $A$**，奇异值的平方等于 $A^{\top}A$ 的特征值：$\lambda_i(A^{\top}A) = \sigma_i^2$（课件公式里的 $\lambda_i$ 实指 $A^{\top}A$ 的特征值）。
>    - 而对于**对称正定矩阵 $A$ 本身**，由 $A = Q \Lambda Q^{\top}$ 且 $\Lambda$ 对角元全正（按降序排列），它**本身就已经满足 SVD 的全部定义**（$U = V = Q, \Sigma = \Lambda$）！所以此时 **$A$ 自己的特征值直接等于它的奇异值：$\lambda_i(A) = \sigma_i(A)$**（例如 $A = \operatorname{diag}(9, 4)$，特征值是 $9, 4$，奇异值也是 $9, 4$，而 $A^{\top}A$ 的特征值才是 $81, 16$）。
> 2. **关于存在条件与包含层级**：
>    - 事实上，**所有实对称矩阵**（即使有负特征值，如课件 p. 15 所述）都有谱分解 $S = Q \Lambda Q^{\top}$；只不过如果出现负特征值 $\lambda_i < 0$，奇异值必须非负（$\sigma_i = |\lambda_i|$），负号会被吸收到 $U$ 里导致 $U \neq V$，从而 SVD 与谱分解形式不再完全重合。
>    - 只有当 $A$ 为**对称半正定/正定**时（$\lambda_i \ge 0$），才有 $U = V = Q$ 且 $\Sigma = \Lambda$，SVD 与谱分解**完全合一**！
>
> 由此形成清晰的“包容金字塔”：
> $$\text{SVD（任意 } m\times n \text{ 矩阵）} \;\supset\; \text{谱分解（实对称方阵）} \;\supset\; \text{Cholesky（实对称正定方阵）}$$

### 7.6 一步不跳手算例题（课件例题 + 完整非对角长方形例题）

#### 例题 A：课件数值例题与降序重排（Part 2, p. 28）

> [!example] 例题 7.1：理解符号吸收与奇异值降序规范
> 求 $A = \begin{bmatrix} 2 & 0 \\ 0 & -3 \\ 0 & 0 \end{bmatrix}$ 的 SVD。

- 算 $A^{\top}A = \begin{bmatrix} 4 & 0 \\ 0 & 9 \end{bmatrix}$，特征值为 $4, 9$，故奇异值为 $2, 3$（因为奇异值必须 $\ge 0$，所以 $-3$ 的负号绝不能留在 $\Sigma$ 中，必须扔给 $U$！）。
- **课件初步形式**（为方便看出 $V = I$，暂未重排）：
  $$A = \begin{bmatrix} 1 & 0 & 0 \\ 0 & -1 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 2 & 0 \\ 0 & 3 \\ 0 & 0 \end{bmatrix} \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix}$$
- **严格标准形式（按降序 $\sigma_1 = 3 \ge \sigma_2 = 2$ 重排！）**：交换 $\Sigma$ 的前两个奇异值，同时对应交换 $U$ 的前两列和 $V^{\top}$ 的前两行：
  $$A = \begin{bmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} 3 & 0 \\ 0 & 2 \\ 0 & 0 \end{bmatrix} \begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix}$$
  *验算*：前两项相乘得 $\begin{bmatrix} 0 & 2 \\ -3 & 0 \\ 0 & 0 \end{bmatrix}$，再右乘 $\begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix}$ 交换两列，正好等于 $\begin{bmatrix} 2 & 0 \\ 0 & -3 \\ 0 & 0 \end{bmatrix} = A$ ✓！

#### 例题 B：完整非对角长方形矩阵的 5 步标准手算法（零跳步！）

> [!example] 例题 7.2：从零手算非对角 $2 \times 3$ 矩阵的完整 SVD
> 求矩阵 $A = \begin{bmatrix} 3 & 2 & 2 \\ 2 & 3 & -2 \end{bmatrix}$ 的完整 SVD：$A = U \Sigma V^{\top}$。

**【考场提速秘籍】**：$A$ 是 $2 \times 3$ 矩阵，所以 $A^{\top}A$ 是 $3 \times 3$，而 $AA^{\top}$ 只有 $2 \times 2$！永远**先算维数更小的那个对称矩阵**（这里先算 $AA^{\top}$ 求 $U$，再用公式直接算 $V$，能省一半以上计算量且绝不会搞错正负号！）

**第 1 步：算 $AA^{\top}$（$2 \times 2$）并求特征值与奇异值**

$$
A A^{\top} = \begin{bmatrix} 3 & 2 & 2 \\ 2 & 3 & -2 \end{bmatrix} \begin{bmatrix} 3 & 2 \\ 2 & 3 \\ 2 & -2 \end{bmatrix} = \begin{bmatrix} 9+4+4 & 6+6-4 \\ 6+6-4 & 4+9+4 \end{bmatrix} = \begin{bmatrix} 17 & 8 \\ 8 & 17 \end{bmatrix}
$$

解特征方程：

$$
\det(\lambda I - AA^{\top}) = (\lambda - 17)^2 - 64 = 0 \implies \lambda - 17 = \pm 8 \implies \lambda_1 = 25, \; \lambda_2 = 9
$$

开根号并降序排列得奇异值：$\sigma_1 = \sqrt{25} = 5, \; \sigma_2 = \sqrt{9} = 3$。写出 $2 \times 3$ 的 $\Sigma$：

$$
\Sigma = \begin{bmatrix} 5 & 0 & 0 \\ 0 & 3 & 0 \end{bmatrix}
$$

**第 2 步：求 $AA^{\top}$ 的单位正交特征向量，拼出 $U$**
- $\lambda_1 = 25$：$(25I - AA^{\top})u = \begin{bmatrix} 8 & -8 \\ -8 & 8 \end{bmatrix} u = 0 \implies u_1 = \frac{1}{\sqrt{2}} \begin{bmatrix} 1 \\ 1 \end{bmatrix}$。
- $\lambda_2 = 9$：$(9I - AA^{\top})u = \begin{bmatrix} -8 & -8 \\ -8 & -8 \end{bmatrix} u = 0 \implies u_2 = \frac{1}{\sqrt{2}} \begin{bmatrix} 1 \\ -1 \end{bmatrix}$。

故 $U = \begin{bmatrix} 1/\sqrt{2} & 1/\sqrt{2} \\ 1/\sqrt{2} & -1/\sqrt{2} \end{bmatrix}$（显然 $U^{\top}U = I_2$ ✓）。

**第 3 步：用关系式 $v_i = \frac{1}{\sigma_i} A^{\top} u_i$ 直接算前 $r=2$ 个右奇异向量**
（由 $A = U\Sigma V^{\top} \implies A^{\top} U = V \Sigma^{\top} \implies A^{\top} u_i = \sigma_i v_i$，这保证 $u_i, v_i$ 的正负号严格配对！）

- 求 $v_1$：
  $$v_1 = \frac{1}{5} \begin{bmatrix} 3 & 2 \\ 2 & 3 \\ 2 & -2 \end{bmatrix} \cdot \frac{1}{\sqrt{2}} \begin{bmatrix} 1 \\ 1 \end{bmatrix} = \frac{1}{5\sqrt{2}} \begin{bmatrix} 5 \\ 5 \\ 0 \end{bmatrix} = \begin{bmatrix} 1/\sqrt{2} \\ 1/\sqrt{2} \\ 0 \end{bmatrix}$$
- 求 $v_2$：
  $$v_2 = \frac{1}{3} \begin{bmatrix} 3 & 2 \\ 2 & 3 \\ 2 & -2 \end{bmatrix} \cdot \frac{1}{\sqrt{2}} \begin{bmatrix} 1 \\ -1 \end{bmatrix} = \frac{1}{3\sqrt{2}} \begin{bmatrix} 1 \\ -1 \\ 4 \end{bmatrix} = \begin{bmatrix} 1/(3\sqrt{2}) \\ -1/(3\sqrt{2}) \\ 4/(3\sqrt{2}) \end{bmatrix}$$

*验算*：$\|v_2\|^2 = \frac{1+1+16}{18} = 1$ ✓，$v_1^{\top} v_2 = \frac{1-1+0}{6} = 0$ ✓！

**第 4 步：补全第 3 个右奇异向量 $v_3$（使其与 $v_1, v_2$ 正交，即求 $A$ 的零空间）**
需要满足 $v_1^{\top} v_3 = 0$ 且 $v_2^{\top} v_3 = 0$：

$$
\begin{cases}
x_1 + x_2 = 0 & \implies x_2 = -x_1 \\
x_1 - x_2 + 4x_3 = 0 & \implies 2x_1 + 4x_3 = 0 \implies x_1 = -2x_3
\end{cases}
$$

取 $x_3 = -1$ 得 $[2, -2, -1]^{\top}$，长度 $\sqrt{2^2 + (-2)^2 + (-1)^2} = 3$，归一化得 $v_3 = \begin{bmatrix} 2/3 \\ -2/3 \\ -1/3 \end{bmatrix}$。

**第 5 步：组装完整 SVD 并用秩-1 外积和验算**

$$
A = U \Sigma V^{\top} =
\begin{bmatrix} 1/\sqrt{2} & 1/\sqrt{2} \\ 1/\sqrt{2} & -1/\sqrt{2} \end{bmatrix}
\begin{bmatrix} 5 & 0 & 0 \\ 0 & 3 & 0 \end{bmatrix}
\begin{bmatrix} 1/\sqrt{2} & 1/\sqrt{2} & 0 \\ 1/(3\sqrt{2}) & -1/(3\sqrt{2}) & 4/(3\sqrt{2}) \\ 2/3 & -2/3 & -1/3 \end{bmatrix}
$$

*秩-1 累加验算*：

$$
\sigma_1 u_1 v_1^{\top} + \sigma_2 u_2 v_2^{\top}
= 5 \cdot \frac{1}{2} \begin{bmatrix} 1 & 1 & 0 \\ 1 & 1 & 0 \end{bmatrix} + 3 \cdot \frac{1}{6} \begin{bmatrix} 1 & -1 & 4 \\ -1 & 1 & -4 \end{bmatrix}
= \begin{bmatrix} 2.5 + 0.5 & 2.5 - 0.5 & 0 + 2 \\ 2.5 - 0.5 & 2.5 + 0.5 & 0 - 2 \end{bmatrix}
= \begin{bmatrix} 3 & 2 & 2 \\ 2 & 3 & -2 \end{bmatrix} = A \quad \checkmark
$$

### 7.7 核心应用 1：秩-$r$ 分解、低秩近似与图像压缩（Part 2, p. 27 & p. 29）

> [!note] 定理 7.2（秩-$r$ 外积展开与 Eckart–Young 最优低秩近似定理）
> 若 $\operatorname{rank}(A) = r$，则 $A$ 可精确写成 $r$ 个**秩-1 外积矩阵**的加权和（按奇异值从大到小排序）：
>
> $$
> A = \sum_{i=1}^{r} \sigma_i u_i v_i^{\top} = \sigma_1 u_1 v_1^{\top} + \sigma_2 u_2 v_2^{\top} + \cdots + \sigma_r u_r v_r^{\top}
> $$
>
> 若只保留前 $k$ 项（$k < r$）得到**截断 SVD（Truncated SVD）** $A_k = \sum_{i=1}^{k} \sigma_i u_i v_i^{\top}$，则 **Eckart–Young 定理**保证：$A_k$ 是**所有秩不超过 $k$ 的矩阵中，距离 $A$ 最近的“全局最优近似”**（在谱范数 2-norm 和 Frobenius 范数下均最优）！

**课件图像压缩实例剖析（Part 2, p. 29，Homework 1 必练！）**：
把一张灰度图（或彩色图的 R/G/B 三个通道）看作 $m \times n$ 的像素矩阵 $A$。课件展示了一张满秩为 $720$ 的街景图（左侧有一棵圣诞树、左上角有银行招牌），分别截取前 $k$ 个奇异值重构：
- `rank = 2`：只能看到横竖交错的色块条纹（2 个秩-1 外积叠出来的网格感）；
- `rank = 7`、`rank = 14`：街道、建筑轮廓和灯光迅速浮现，已能辨认场景；
- `rank = 72`（仅用 10% 的秩）：画面已经相当清晰；
- `rank = 288`：肉眼几乎与 `rank = 720 (full rank)` 原图无异！

**压缩存储量怎么算？**
- 原图需要存储 $m \times n$ 个数字；
- 秩-$k$ 截断 SVD 只需存储 $k$ 个奇异值 $\sigma_i$、$k$ 个长度 $m$ 的向量 $u_i$、$k$ 个长度 $n$ 的向量 $v_i$，总计：
  $$\text{存储数字个数} = k + km + kn = k(m + n + 1)$$
- 以课件的 $720 \times 720$ 图像取 $k = 72$ 为例：
  - 原图：$720 \times 720 = 518{,}400$ 个数；
  - 截断 SVD：$72 \times (720 + 720 + 1) = 103{,}752$ 个数——**仅占原图约 $20.0\%$ 的空间（压缩了 80%）**！

### 7.8 核心应用 2：Moore–Penrose 伪逆与机器人逆运动学（衔接 [Lecture 6 逆向运动学与数值 IK](/posts/air5023/06-inverse-kinematics/)）

普通矩阵如果不是方阵或不满秩，就没有逆矩阵 $A^{-1}$。但有了 SVD $A = U \Sigma V^{\top}$，我们可以对**任意矩阵**定义它的**广义逆 / Moore–Penrose 伪逆（Pseudoinverse）** $A^{+}$：

$$
A^{+} = V \Sigma^{+} U^{\top} = \sum_{i=1}^{r} \frac{1}{\sigma_i} v_i u_i^{\top}
$$

其中 $\Sigma^{+}$（$n \times m$）的做法极其简单：**把 $\Sigma$ 转置，然后把所有非零奇异值 $\sigma_i$ 取倒数 $1/\sigma_i$，零位置依然保持为 $0$**！

> [!tip] 机器人工程关联（SVD 的统治级应用）
> 1. **逆运动学与奇异位形分析（[Lecture 6 逆向运动学与数值 IK](/posts/air5023/06-inverse-kinematics/)）**：机械臂末端速度与关节速度满足 $\dot{x} = J(q)\dot{q}$。对雅可比矩阵 $J$ 做 SVD：
>    - 关节速度的最小范数解为 $\dot{q} = J^{+} \dot{x} = \sum_{i=1}^{r} \frac{1}{\sigma_i} v_i (u_i^{\top} \dot{x})$；
>    - **什么是机械臂奇异点（Singularity）？** 就是某个奇异值 $\sigma_i = 0$（或极小）！一旦 $\sigma_i \to 0$，公式里的 $\frac{1}{\sigma_i} \to \infty$，微小的末端速度指令会导致关节电机瞬间狂飙到无穷大转速（工程上用阻尼最小二乘 $\frac{\sigma_i}{\sigma_i^2 + \lambda^2}$ 救场）；
>    - **可操作度椭球（Manipulability Ellipsoid）**：$J$ 的 SVD 画出的那只椭球，直接告诉你机械臂此刻往哪个方向最灵活（$\sigma_{\max}$）、往哪个方向完全动不了（$\sigma_{\min} = 0$）！
> 2. **点云配准（ICP / Kabsch 算法）**：在机器人 3D 抓取与 SLAM 中，求两组点云之间的最优刚体旋转矩阵 $R$，核心就是对协方差矩阵 $H$ 做 SVD，直接闭式解出 $R = V \operatorname{diag}(1, 1, \det(VU^{\top})) U^{\top}$！
> 3. **主成分分析（PCA）**：对中心化数据矩阵做 SVD，右奇异向量 $V$ 就是数据方差最大的主成分方向。

### 7.9 课程推荐参考视频与作业提示

课件（Part 1 p. 40 & Part 2 p. 21, 27, 30）推荐了以下 Bilibili 可视化视频（建议配合本讲复习）：
- 谱分解 / 相似对角化几何直觉：https://www.bilibili.com/video/BV1mm4y1i7ex （从 6:23 开始）
- SVD 几何直觉（旋转→拉伸→旋转）：https://www.bilibili.com/video/BV15k4y1p72z （从 6:00 开始）
- SVD 进阶预习视频 1：https://www.bilibili.com/video/BV1sX4y1t7b8
- SVD 进阶预习视频 2：https://www.bilibili.com/video/BV1Vh4y1R7qe
- **作业提示**：**SVD 低秩近似（Low-Rank Approximation）将在 Assignment 1 中动手编程实践**，务必掌握截断求和与压缩率计算。

---

## 8. 五大矩阵分解终极对比与选型决策树

### 8.1 五大矩阵分解选型决策树（Mermaid）

拿到一个矩阵 $A$ 和具体任务时，顺着下面这棵决策树走，3 秒锁定最佳分解工具：

```mermaid
flowchart TD
    Start["给定实矩阵 A (m×n) 与求解目标"] --> Q1{"A 是方阵 (m = n) 吗？"}

    Q1 -- "否 (m ≠ n，长方形矩阵)" --> Q2{"任务是列满秩超定最小二乘，还是通用分析/秩/压缩/伪逆？"}
    Q2 -- "超定最小二乘 (n > m 且列满秩)" --> QR["选择 QR 分解：A = QR（回代解 R x_hat = Q^T b，无求逆且数值稳）"]
    Q2 -- "低秩近似 / 压缩 / 伪逆 / 任意矩阵" --> SVD["选择 SVD 奇异值分解：A = U Σ V^T（万物皆可分：旋转 → 拉伸 → 旋转）"]

    Q1 -- "是 (m = n，方阵)" --> Q3{"A 是实对称矩阵 (A = A^T) 吗？"}

    Q3 -- "是 (实对称)" --> Q4{"A 是否对称正定 (SPD，全特征值 > 0)？"}
    Q4 -- "是，且目标为高效解 Ax=b / 高斯采样" --> Chol["选择 Cholesky 分解：A = L L^T（或无开方版 L D L^T，比 LU 快一倍）"]
    Q4 -- "否 (或目标是求特征值 / 主轴 / 矩阵函数)" --> Spec["选择 谱分解：S = Q Λ Q^T（正交主轴坐标系，易算 S^k 与 e^S）"]

    Q3 -- "否 (非对称方阵)" --> Q5{"目标是解 Ax=b，还是算幂次/特征值，还是病态/通用分析？"}
    Q5 -- "固定 A 多次换 b 解 Ax=b" --> LU["选择 LU 分解：PA = LU（一次 O(n^3) 分解，每次求解仅 O(n^2)）"]
    Q5 -- "有 n 个独立特征向量，求 A^k 或模态" --> Diag["选择 相似对角化：A = U Λ U^-1（注意 U 仅可逆而非正交）"]
    Q5 -- "矩阵病态 / 秩亏 / 求伪逆或压缩" --> SVD
```

### 8.2 五大分解终极对比速查表

| 分解名称 | 数学形式 | 适用矩阵范围 | 关键因子性质 | 唯一性 | 核心用途与机器人场景 |
|---|---|---|---|---|---|
| **LU 分解** | $A = LU$（带选主元 $PA = LU$） | 非奇异 $m \times m$ 方阵（可推广） | $L$ 下三角，$U$ 上三角；本质是高斯消元 | 一般不唯一；固定 $L$ 为单位下三角时唯一 | 固定 $A$ 多次换 $b$ 解 $Ax=b$（前代 + 回代）；顺算 $\det(A)$ |
| **QR 分解** | $A = QR$ | 列满秩 $n \times m$ 矩阵（$n \ge m$） | $Q^{\top}Q = I_m$（列标准正交），$R$ 上三角可逆；本质是 Gram–Schmidt | 固定 $R$ 对角元 $>0$ 时唯一 | 数值稳定的最小二乘 $R\hat{x} = Q^{\top}b$；避开 $A^{\top}A$ 病态陷阱；SLAM 标定 |
| **Cholesky 分解** | $A = LL^{\top}$（等价 $A = L_1 D L_1^{\top}$） | **实对称正定（SPD）**方阵 | $L$ 下三角且对角元全 $>0$；计算/存储量为 LU 一半 | **严格唯一** | 极速解 SPD 方程（质量矩阵 $M(q)\ddot{q}=\tau$）；多维高斯采样（卡尔曼滤波）；正定性检测 |
| **谱分解** | $S = Q \Lambda Q^{\top} = \sum \lambda_i e_i e_i^{\top}$ | **实对称** $m \times m$ 方阵 | $Q$ 正交（$Q^{-1}=Q^{\top}$），$\Lambda$ 实对角；特征向量自动正交 | 特征值集唯一；排好序与符号后 $Q$ 唯一 | 矩阵幂与指数 $e^S$；二次型去交叉项；刚体惯性张量主轴（[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)） |
| **相似对角化** | $S = U \Lambda U^{-1}$ | 拥有 $n$ 个线性无关特征向量的方阵 | $U$ 仅要求可逆（**非正交**），$\Lambda$ 对角（可能含复数） | 特征值集唯一；$U$ 不唯一 | 一般方阵幂次 $S^k$；线性控制系统的模态稳定性分析 |
| **SVD 奇异值分解** | $A = U \Sigma V^{\top} = \sum_{i=1}^{r} \sigma_i u_i v_i^{\top}$ | **任意 $m \times n$ 矩阵**（零限制！） | $U, V$ 皆方正交阵；$\Sigma$ 长方形对角阵，$\sigma_i = \sqrt{\lambda_i(A^{\top}A)}$ 降序排列 | $\Sigma$ 严格唯一；非重奇异值方向除符号外唯一 | 最优低秩近似与图像压缩；伪逆 $A^+$ 与逆运动学奇异点（[Lecture 6 逆向运动学与数值 IK](/posts/air5023/06-inverse-kinematics/)）；PCA / 点云配准 |

### 8.3 常见易错点与避坑清单

| 常见错误 | 错在哪里？ | 正确做法 |
|---|---|---|
| 对非对称矩阵写 $A = Q \Lambda Q^{\top}$ | 只有**实对称矩阵**才能保证特征向量互相正交（$Q^{-1}=Q^{\top}$） | 一般方阵最多写成 $A = U \Lambda U^{-1}$（且需先检验是否可对角化） |
| 认为“高瘦矩阵 $Q$ 满足 $Q^{\top}Q=I$，所以 $QQ^{\top}=I$” | 当 $n > m$ 时，$QQ^{\top}$ 是秩 $\le m$ 的投影阵，绝不是 $n \times n$ 单位阵 | 记住：**高瘦正交列矩阵只满足 $Q^{\top}Q = I_m$**；方阵才双向都等于 $I$ |
| 认为 $P \succ 0$ 就是矩阵里所有元素都大于 $0$ | 正定说的是对所有非零 $x$ 有 $x^{\top}Px > 0$，不是逐元素正负 | 看特征值是否全 $>0$，或看顺序主子式，或跑 Cholesky |
| 混淆特征值 $\lambda_i$ 与奇异值 $\sigma_i$ | 特征值可正可负甚至为复数且只对方阵存在；奇异值永远 $\ge 0$ 且任意矩阵皆有 | 牢记 $\sigma_i = \sqrt{\lambda_i(A^{\top}A)}$；仅在 SPD 时有 $\sigma_i(A) = \lambda_i(A)$ |
| 认为所有重根矩阵都不可对角化 | 只要重根的几何重数 $=$ 代数重数（如例题 6.2），照样可对角化 | 老老实实解 $(\lambda^* I - A)x = 0$ 数独立解的个数 |
| 对列不满秩矩阵直接套 $(A^{\top}A)^{-1}$ | 列不满秩导致 $A^{\top}A$ 奇异不可逆，强算必炸 | 改用 SVD 伪逆 $A^{+} = V\Sigma^{+}U^{\top}$ |
| 手算 SVD 分别独立解 $AA^{\top}$ 和 $A^{\top}A$ 特征向量后直接拼 $U, V$ | 特征向量乘 $-1$ 仍是特征向量，独立求解极易导致 $Av_i = -\sigma_i u_i$ 符号出错！ | 先算小矩阵得一组（如 $U$），**另一组务必通过 $v_i = \frac{1}{\sigma_i}A^{\top}u_i$（或 $u_i = \frac{1}{\sigma_i}Av_i$）算出**以锁定正负号！ |

### 8.4 机器人后续课程全景联动

- **[Lecture 5 机器人正向运动学](/posts/air5023/05-robot-kinematics/)**：三维旋转矩阵 $R \in SO(3)$ 就是行列式为 $+1$ 的正交矩阵；角速度叉乘矩阵 $[\omega]_{\times}$ 就是 §4.5 的反对称矩阵！
- **[Lecture 6 机器人逆运动学](/posts/air5023/06-inverse-kinematics/)**：冗余机械臂的伪逆控制 $\dot{q} = J^{+}\dot{x}$、阻尼最小二乘与可操作度椭球，全部由 §7 的 SVD 驱动。
- **[Lecture 7 机器人动力学](/posts/air5023/07-dynamics/)**：质量惯性矩阵 $M(q)$ 恒为对称正定（Cholesky 加速求解）；刚体惯性张量 $I$ 的主转动惯量与主轴就是 §6 的谱分解。
- **[Lecture 10 状态观测器与卡尔曼滤波](/posts/air5023/10-state-observer/)**：误差协方差矩阵 $P$ 的对称半正定保持、平方根卡尔曼滤波（SR-UKF）以及高斯噪声采样，直接基于 §4.7–§5 的正定性与 Cholesky 分解。

---

## 9. 零基础自测思考题（Self-Check Quiz）

> **练习 1（概念辨析）**：为什么说“同一个矩阵 $A$ 可能有多个 LU 分解，但对称正定矩阵的 Cholesky 分解 $A = LL^{\top}$ 却是唯一的”？
>
> > [!faq]- 点击查看参考答案
> > 在 $A = LU$ 中，对任意可逆对角阵 $D$，都有 $A = (LD)(D^{-1}U) = L'U'$，所以存在放缩自由度；只有人为规定 $L$ 主对角线全为 $1$（单位下三角）才唯一。
> > 而在 Cholesky 分解 $A = LL^{\top}$ 中，对称性强制把两边的放缩绑在了一起（如果改写成 $(LD)(LD)^{\top} = LD^2L^{\top}$，除非 $D^2 = I$ 即对角元为 $\pm 1$，否则乘积不再等于 $A$），再加上定理要求 **$L$ 的主对角元严格大于 $0$**，连 $\pm 1$ 的符号自由度也彻底锁死，因此 Cholesky 分解严格唯一！

> **练习 2（动手判断）**：矩阵 $A = \begin{bmatrix} 2 & -3 \\ -3 & 2 \end{bmatrix}$ 是不是正定矩阵？请至少用**两种**不同方法验证。
>
> > [!faq]- 点击查看参考答案
> > **不是正定矩阵！**
> > - **方法 1（特征值法）**：$\det(\lambda I - A) = (\lambda - 2)^2 - 9 = 0 \implies \lambda_1 = 5, \; \lambda_2 = -1 < 0$，存在负特征值，故非正定（不定）。
> > - **方法 2（定义/反例法）**：取 $x = [1, 1]^{\top} \neq 0$，计算 $x^{\top}Ax = 2(1)^2 - 6(1)(1) + 2(1)^2 = -2 < 0$，违背正定定义。
> > - **方法 3（Cholesky 体检法）**：$l_{11} = \sqrt{2}$，$l_{21} = -3/\sqrt{2}$，算 $l_{22} = \sqrt{2 - 9/2} = \sqrt{-5/2}$，根号内为负数，直接崩溃，判定非正定！

> **练习 3（最小二乘与 QR）**：假设你在机器人标定中得到一个 $100 \times 4$ 的列满秩方程组 $Ax = b$，已经算出了 QR 分解 $A = QR$。请问 $Q$ 和 $R$ 的维度各是多少？如何用最少步骤算出最小二乘解 $\hat{x}$？为什么不直接算 $(A^{\top}A)^{-1}A^{\top}b$？
>
> > [!faq]- 点击查看参考答案
> > 1. **维度**：$Q$ 是 $100 \times 4$（满足 $Q^{\top}Q = I_4$），$R$ 是 $4 \times 4$ 上三角可逆矩阵。
> > 2. **求解步骤**：先做一次矩阵向量乘法算出 $c = Q^{\top} b$（$4 \times 1$ 向量），然后对 $4 \times 4$ 上三角方程组 $R\hat{x} = c$ 从 $\hat{x}_4$ 到 $\hat{x}_1$ **回代**即可，全程零求逆。
> > 3. **为何不用正规方程**：构造 $A^{\top}A$ 会把矩阵的条件数平方（$\kappa(A^{\top}A) = \kappa(A)^2$），严重放大浮点舍入误差；而 QR 只使用保长保角的正交矩阵 $Q$，数值稳定性远胜正规方程。

> **练习 4（SVD 实战与维度）**：设矩阵 $B = \begin{bmatrix} 0 & 4 \\ 0 & 0 \\ -1 & 0 \end{bmatrix}$，请直接写出它的**严格降序标准 SVD** $B = U\Sigma V^{\top}$，并写出它的 Moore–Penrose 伪逆 $B^{+}$。
>
> > [!faq]- 点击查看参考答案
> > 观察 $B$ 把 $e_2 = [0,1]^{\top}$ 映到 $[4,0,0]^{\top} = 4[1,0,0]^{\top}$，把 $e_1 = [1,0]^{\top}$ 映到 $[0,0,-1]^{\top} = 1[0,0,-1]^{\top}$。
> > 按奇异值降序 $\sigma_1 = 4 > \sigma_2 = 1$ 排列：
> > - $v_1 = [0, 1]^{\top}, \; u_1 = [1, 0, 0]^{\top}$；
> > - $v_2 = [1, 0]^{\top}, \; u_2 = [0, 0, -1]^{\top}$；
> > - 补全 $u_3 = [0, 1, 0]^{\top}$。
> >
> > 故标准 SVD 为：
> >
> > $$B = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & 1 \\ 0 & -1 & 0 \end{bmatrix} \begin{bmatrix} 4 & 0 \\ 0 & 1 \\ 0 & 0 \end{bmatrix} \begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix}$$
> >
> > 伪逆 $B^{+} = V \Sigma^{+} U^{\top}$：
> >
> > $$B^{+} = \begin{bmatrix} 0 & 1 \\ 1 & 0 \end{bmatrix} \begin{bmatrix} 1/4 & 0 & 0 \\ 0 & 1 & 0 \end{bmatrix} \begin{bmatrix} 1 & 0 & 0 \\ 0 & 0 & -1 \\ 0 & 1 & 0 \end{bmatrix} = \begin{bmatrix} 0 & 0 & -1 \\ 1/4 & 0 & 0 \end{bmatrix}$$
> >
> > *验算*：$B^{+} B = \begin{bmatrix} 1 & 0 \\ 0 & 1 \end{bmatrix} = I_2$ ✓！

> **练习 5（SVD 压缩计算）**：现有一张 $1000 \times 500$ 的灰度图像矩阵，假设你希望将其存储量压缩到原图的 $15\%$ 左右，应该保留大约多少个最大奇异值（即截断秩 $k$ 取多少）？
>
> > [!faq]- 点击查看参考答案
> > 原图存储量为 $m \times n = 1000 \times 500 = 500{,}000$ 个数。
> > 秩-$k$ 截断 SVD 的存储量为 $k(m + n + 1) = k(1000 + 500 + 1) = 1501k$。
> > 令 $\frac{1501k}{500{,}000} \approx 0.15 \implies k \approx \frac{75{,}000}{1501} \approx 50$。
> > 因此只需保留前 **$k = 50$** 个最大奇异值及对应的左右奇异向量，即可实现约 $15\%$ 的存储占比（压缩掉 $85\%$ 的数据量）！

---

## 10. 中英双语核心术语表（Bilingual Glossary）

| English Term | 中文术语 | 一句话核心含义 |
|---|---|---|
| Matrix Decomposition / Factorization | 矩阵分解 | 把复杂矩阵拆成三角、对角、正交等简单矩阵的乘积，方便计算与洞察性质 |
| LU Decomposition | LU 分解 | 将方阵拆为下三角 $L$ 与上三角 $U$ 的乘积，是高斯消元法的矩阵形态 |
| Gaussian Elimination | 高斯消元法 | 通过初等行变换把系数矩阵化为上三角阶梯形的经典消元算法 |
| Lower / Upper Triangular Matrix | 下 / 上三角矩阵 | 主对角线右上（或左下）元素全为 $0$ 的矩阵，可用代入法 $O(n^2)$ 速解 |
| Unit Lower Triangular Matrix | 单位下三角矩阵 | 主对角线元素全为 $1$ 的下三角矩阵（用于保证 LU 与 $LDL^{\top}$ 唯一性） |
| Forward / Backward Substitution | 前向代入 / 回代 | 解下三角方程自上而下逐行代入、解上三角方程自下而上逐行代入 |
| Elementary Matrix | 初等变换矩阵 | 单位阵做一次初等行变换得到的矩阵，左乘它等价于对该矩阵做行变换 |
| Pivoting / Permutation Matrix | 选主元 / 置换矩阵 | 交换矩阵行以避开零主元或减小误差，对应分解 $PA = LU$ |
| QR Decomposition | QR 分解 | 将列满秩矩阵拆为标准正交列矩阵 $Q$ 与上三角矩阵 $R$，是 Gram–Schmidt 的矩阵形态 |
| Gram–Schmidt Process | 格拉姆–施密特正交化 | 逐列减去已有正交方向投影再归一化的经典正交化算法 |
| Householder Reflection | 豪斯霍尔德反射 | 工业库中用于计算高精度 QR 分解的镜面反射正交变换方法 |
| Least Squares Problem | 最小二乘问题 | 对无精确解的超定方程组，寻找使残差平方和最小的近似解 $\hat{x}$ |
| Condition Number | 条件数 | 衡量矩阵求逆或解方程对微小噪声敏感程度的指标（$A^{\top}A$ 会使其平方） |
| Symmetric / Skew-Symmetric Matrix | 对称 / 反对称矩阵 | 满足 $A^{\top}=A$（镜像对称）或 $W^{\top}=-W$（二次型恒为 $0$）的方阵 |
| Self-Adjoint | 自伴性 | 实对称矩阵满足 $\langle Ax, y \rangle = \langle x, Ay \rangle$，由此推出实特征值与正交特征向量 |
| Orthogonal Matrix | 正交矩阵 | 满足 $Q^{\top}Q = I$ 的方阵（$Q^{-1}=Q^{\top}$），几何上是保长保角的旋转或反射 |
| Quadratic Form | 二次型 | 标量函数 $x^{\top}Ax$，几何上像三维碗或马鞍，只取决于 $A$ 的对称部分 |
| Symmetric Positive Definite (SPD) | 对称正定矩阵 | 满足对任意非零 $x$ 有 $x^{\top}Px > 0$ 的对称矩阵，等价于所有特征值严格 $> 0$ |
| Positive Semi-Definite (PSD) | 半正定矩阵 | 满足对任意 $x$ 有 $x^{\top}Px \ge 0$ 的对称矩阵，等价于所有特征值 $\ge 0$ |
| Leading Principal Minor | 顺序主子式 | 矩阵左上角各阶子方阵的行列式，全 $>0$ 等价于对称矩阵正定（Sylvester 判据） |
| Matrix Square Root | 矩阵平方根 | 满足 $N^{\top}N = P$ 的矩阵 $N$，其存在性与 $P$ 半正定完全等价 |
| Cholesky Decomposition | Cholesky 分解 | 对称正定矩阵唯一的下三角平方根分解 $A = LL^{\top}$，效率是 LU 的两倍 |
| $LDL^{\top}$ Decomposition | $LDL^{\top}$ 分解 | Cholesky 的免开方等价形式，用单位下三角 $L_1$ 与正对角阵 $D$ 避免根号误差 |
| Spectral Decomposition | 谱分解 | 实对称矩阵的正交对角化 $S = Q\Lambda Q^{\top} = \sum \lambda_i e_i e_i^{\top}$ |
| Similar Diagonalisation | 相似对角化 | 一般方阵拆为 $S = U\Lambda U^{-1}$，充要条件是拥有 $n$ 个线性无关特征向量 |
| Singular Value Decomposition (SVD) | 奇异值分解 | 任意 $m \times n$ 矩阵皆有的终极分解 $A = U\Sigma V^{\top}$，几何上为“旋转→拉伸→旋转” |
| Singular Value / Singular Vector | 奇异值 / 奇异向量 | $\sigma_i = \sqrt{\lambda_i(A^{\top}A)}$ 表示主轴拉伸增益，$u_i, v_i$ 分别是输出/输入主轴方向 |
| Rectangular Diagonal Matrix | 长方形对角矩阵 | 仅主对角线位置允许非零的非方形矩阵 $\Sigma$（高瘦补零行，矮胖补零列） |
| Low-Rank Approximation | 低秩近似 | 截断 SVD 仅保留前 $k$ 个最大奇异值项，实现图像压缩与降维（Eckart–Young 最优） |
| Moore–Penrose Pseudoinverse | Moore–Penrose 伪逆 | 通过 SVD 定义的广义逆 $A^{+} = V\Sigma^{+}U^{\top}$，是机器人逆运动学的核心工具 |
