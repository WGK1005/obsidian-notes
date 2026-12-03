---
title: SLAM 理论基础 Day 01 - 刚体运动与李群李代数入门
date: 2026-12-02
tags:
  - SLAM
  - 李群李代数
  - 数学基础
status: completed
next: "[[DAY2 BCH 近似、左右雅可比与扰动求导]]"
---

> [!abstract] 本日核心目标
> 1. 掌握 SLAM 的两大基本数学方程（运动方程 + 观测方程）。
> 2. 彻底分清**主动/被动变换**与**左乘/右乘**（左世界、右自身）。
> 3. 理解为什么不能对旋转矩阵直接求导，理清 $SO(3)/SE(3)$、单位四元数与李代数 $\mathfrak{so}(3)/\mathfrak{se}(3)$ 的本质区别。
> 4. 走通 $\dot{\boldsymbol{R}} = \boldsymbol{\phi}^\wedge \boldsymbol{R}$ 以及指数映射 $\to$ 罗德里格斯公式的完整推导。

---

## 1. SLAM 的数学骨架

抛开具体工程模块，SLAM 在数学上由两个基本方程描述：

$$
\begin{cases}
\boldsymbol{x}_{k} = f(\boldsymbol{x}_{k-1}, \boldsymbol{u}_{k}, \boldsymbol{w}_{k}), & k = 1, \cdots, K \quad \text{（运动方程）} \\
\boldsymbol{z}_{k,j} = h(\boldsymbol{y}_{j}, \boldsymbol{x}_{k}, \boldsymbol{v}_{k,j}), & (k,j) \in \mathcal{O} \quad \text{（观测方程）}
\end{cases}
$$

- $\boldsymbol{x}_k$：$k$ 时刻机器人的位姿（位置 + 姿态）
- $\boldsymbol{y}_j$：第 $j$ 个环境路标点
- $\boldsymbol{u}_k, \boldsymbol{w}_k$：运动传感器读数（如 IMU、轮式里程计）及过程噪声
- $\boldsymbol{z}_{k,j}, \boldsymbol{v}_{k,j}$：观测传感器读数（如相机、激光雷达）及观测噪声

---

## 2. 反对称矩阵与刚体变换

### 2.1 反对称矩阵（叉乘矩阵化）

将三维向量叉乘写为矩阵乘法形式，便于后续求导与代数化简：

$$
\boldsymbol{a} \times \boldsymbol{b} = \begin{bmatrix} 0 & -a_3 & a_2 \\ a_3 & 0 & -a_1 \\ -a_2 & a_1 & 0 \end{bmatrix} \boldsymbol{b} \triangleq \boldsymbol{a}^\wedge \boldsymbol{b}
$$

- **互逆符号**：$\wedge$（hat）将三维向量映射为 $3\times 3$ 反对称矩阵；$\vee$（vee）将反对称矩阵还原为三维向量。
- **交换变号**：$\boldsymbol{a}^\wedge \boldsymbol{b} = -\boldsymbol{b}^\wedge \boldsymbol{a}$。

> [!warning] 易错性质纠正
> 反对称矩阵满足 $(\boldsymbol{a}^\wedge)^T = -\boldsymbol{a}^\wedge$，且 $\det(\boldsymbol{a}^\wedge) = 0$（不可逆）。切勿与正交矩阵的性质 $\boldsymbol{R}^{-1} = \boldsymbol{R}^T$ 混淆。

### 2.2 旋转矩阵 $SO(3)$ 与变换矩阵 $SE(3)$

设同一点在世界系 $W$ 和机身系 $B$ 下的坐标分别为 $\boldsymbol{p}_w$ 和 $\boldsymbol{p}_b$：

$$
\boldsymbol{p}_w = \boldsymbol{R}_{wb} \boldsymbol{p}_b + \boldsymbol{t}_{wb}
$$

为了将多次刚体变换统一为矩阵连乘，引入**齐次坐标**与 $4\times 4$ 变换矩阵 $\boldsymbol{T}$：

$$
\begin{bmatrix} \boldsymbol{p}_w \\ 1 \end{bmatrix} = \begin{bmatrix} \boldsymbol{R}_{wb} & \boldsymbol{t}_{wb} \\ \boldsymbol{0}^T & 1 \end{bmatrix} \begin{bmatrix} \boldsymbol{p}_b \\ 1 \end{bmatrix} \triangleq \boldsymbol{T}_{wb} \begin{bmatrix} \boldsymbol{p}_b \\ 1 \end{bmatrix}
$$

- **特殊正交群 $SO(3)$**（纯旋转）：
  $$SO(3) = \{ \boldsymbol{R} \in \mathbb{R}^{3\times 3} \mid \boldsymbol{R}\boldsymbol{R}^T = \boldsymbol{I}, \; \det(\boldsymbol{R}) = 1 \}$$
  （注：$\det(\boldsymbol{R}) = -1$ 表示包含镜像反射的瑕旋转，不属于刚体运动。）
- **特殊欧氏群 $SE(3)$**（旋转 + 平移）：
  $$SE(3) = \left\{ \boldsymbol{T} = \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \\ \boldsymbol{0}^T & 1 \end{bmatrix} \in \mathbb{R}^{4\times 4} \;\middle|\; \boldsymbol{R} \in SO(3), \; \boldsymbol{t} \in \mathbb{R}^3 \right\}$$
- **逆变换**（由 $\boldsymbol{p}_b = \boldsymbol{R}^T(\boldsymbol{p}_w - \boldsymbol{t})$ 推导）：
  $$\boldsymbol{T}^{-1} = \begin{bmatrix} \boldsymbol{R}^T & -\boldsymbol{R}^T \boldsymbol{t} \\ \boldsymbol{0}^T & 1 \end{bmatrix}$$

---

## 3. 主动/被动变换与左乘/右乘

### 3.1 主动变换 vs 被动变换

- **主动变换**：坐标系固定，物体/向量自身发生运动（如固定桌面上的机械臂末端旋转抓取）。
- **被动变换**：物体静止，观测坐标系发生运动（如相机/雷达在不同位姿观测同一路标，SLAM 观测模型多属此类）。

### 3.2 左乘 vs 右乘（下标消去法）

约定 $\boldsymbol{R}_{AB}$ 表示从坐标系 $B$ 到坐标系 $A$ 的旋转（$\boldsymbol{p}_A = \boldsymbol{R}_{AB}\boldsymbol{p}_B$），相邻相同下标可消去。设当前机身姿态为 $\boldsymbol{R}_{\text{curr}} = \boldsymbol{R}_{WB_1}$：

| 乘法顺序 | 公式 | 旋转参考系 | 典型工程场景 |
| :--- | :--- | :--- | :--- |
| **左乘** | $\boldsymbol{R}_{W'B_1} = \Delta\boldsymbol{R}_{W'W} \cdot \boldsymbol{R}_{WB_1}$ | 绕**固定世界系**旋转 | 地图整体矫正 |
| **右乘** | $\boldsymbol{R}_{WB_2} = \boldsymbol{R}_{WB_1} \cdot \Delta\boldsymbol{R}_{B_1B_2}$ | 绕**自身局部系**旋转 | IMU 陀螺仪积分 |

> [!tip] 速记口诀
> **左世界，右自身**（Left-Global, Right-Local）。

---

## 4. 三维旋转的四种表达方式对比

| 表达方式 | 参数量 | 直观度 | 奇异性（万向锁） | 能否直接做无约束优化？ | SLAM 中的主要角色 |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **旋转矩阵 $\boldsymbol{R}$** | 9 | 差 | 无 | 不能（加法不封闭，有正交约束） | 坐标变换计算 |
| **欧拉角 (RPY)** | 3 | 极好 | **有**（如 Pitch=$90^\circ$ 丢自由度） | 不能（奇异点不连续） | 仅用于人机交互、日志打印、2D 平面取 Yaw |
| **单位四元数 $\boldsymbol{q}$** | 4 | 差 | **无** | 麻烦（有单位模长约束 $\|\boldsymbol{q}\|=1$） | 姿态存储、球面插值、ROS 消息传递 |
| **旋转向量 / 李代数 $\boldsymbol{\phi}$** | **3** | 一般 | 仅 $2\pi$ 周期性，局部无奇异 | **可以（无约束线性向量空间）** | **后端优化、ESKF 误差状态、求导** |

> [!warning] 关键避坑：单位四元数不是线性空间！
> 单位四元数满足 $\|\boldsymbol{q}\|=1$，在几何上是四维空间中的单位三维球面 $S^3$，**它本身也是李群**。两个单位四元数直接相加后会脱离球面（模长不为 1）。
> - 四元数与旋转轴 $\boldsymbol{n}$、转角 $\theta$ 的关系（半角公式）：$\boldsymbol{q} = \left[\cos\frac{\theta}{2}, \; \boldsymbol{n}\sin\frac{\theta}{2}\right]^T$
> - 点旋转公式（$\boldsymbol{p} = [0, x, y, z]^T$）：$\boldsymbol{p}' = \boldsymbol{q} \otimes \boldsymbol{p} \otimes \boldsymbol{q}^{-1}$，取虚部即旋转后坐标。
> - **工程标准搭配**：用四元数/旋转矩阵存姿态，一旦涉及求导与优化更新，借道**李代数**。

---

## 5. 李群与李代数基础

### 5.1 为什么不能直接对 $\boldsymbol{R}$ 求导？

在位姿估计优化 $\min_{\boldsymbol{T}} \sum_{i=1}^{N} \|\boldsymbol{z}_i - \boldsymbol{T}\boldsymbol{p}_i\|_2^2$ 中，求导需要定义增量 $\boldsymbol{R} + \Delta\boldsymbol{R}$。但 $SO(3)$ 和 $SE(3)$ **对加法不封闭**（$\boldsymbol{R}_1 + \boldsymbol{R}_2 \notin SO(3)$），只对乘法封闭，构成**群（Group）**而非线性空间。

- **李群（Lie Group）**：具有连续光滑性质的群（既是群，又是光滑流形，类比弯曲的地球表面）。
- **李代数（Lie Algebra）**：李群在单位元处的**切空间**（平直的线性向量空间，类比地球表面的局部切平面）。可在切空间中自由加减、求导、定义高斯分布，再通过指数映射贴回李群流形。

### 5.2 从 $\boldsymbol{R}(t)$ 引出李代数 $\mathfrak{so}(3)$

1. 正交性恒成立：$\boldsymbol{R}(t)\boldsymbol{R}(t)^T = \boldsymbol{I}$
2. 两边对时间 $t$ 求导：
   $$\dot{\boldsymbol{R}}(t)\boldsymbol{R}(t)^T + \boldsymbol{R}(t)\dot{\boldsymbol{R}}(t)^T = \boldsymbol{0} \implies \dot{\boldsymbol{R}}(t)\boldsymbol{R}(t)^T = -\left(\dot{\boldsymbol{R}}(t)\boldsymbol{R}(t)^T\right)^T$$
3. 上式表明 $\dot{\boldsymbol{R}}(t)\boldsymbol{R}(t)^T$ 为反对称矩阵，必唯一对应某三维向量 $\boldsymbol{\phi}(t)$：
   $$\dot{\boldsymbol{R}}(t)\boldsymbol{R}(t)^T = \boldsymbol{\phi}(t)^\wedge \implies \dot{\boldsymbol{R}}(t) = \boldsymbol{\phi}(t)^\wedge \boldsymbol{R}(t)$$
4. 在 $t_0 = 0, \boldsymbol{R}(0) = \boldsymbol{I}$ 附近将 $\boldsymbol{\phi}(t)$ 近似视为常向量 $\boldsymbol{\phi}_0$，解一阶微分方程得**指数映射**：
   $$\boldsymbol{R}(t) = \exp(\boldsymbol{\phi}_0^\wedge t)$$

由此定义 $SO(3)$ 对应的李代数：

$$
\mathfrak{so}(3) = \{ \boldsymbol{\phi} \in \mathbb{R}^3, \; \boldsymbol{\Phi} = \boldsymbol{\phi}^\wedge \in \mathbb{R}^{3\times 3} \}
$$

### 5.3 指数映射与罗德里格斯公式推导

将 $\boldsymbol{\phi}$ 拆解为转角 $\theta$ 和单位转轴 $\boldsymbol{a}$（$\boldsymbol{\phi} = \theta\boldsymbol{a}, \; \|\boldsymbol{a}\| = 1$）。利用单位向量反对称矩阵的循环降次性质：

$$
(\boldsymbol{a}^\wedge)^2 = \boldsymbol{a}\boldsymbol{a}^T - \boldsymbol{I}, \qquad (\boldsymbol{a}^\wedge)^3 = -\boldsymbol{a}^\wedge
$$

代入矩阵指数的泰勒展开并按奇偶次幂分组：

$$
\begin{aligned}
\exp(\theta\boldsymbol{a}^\wedge) &= \sum_{n=0}^{\infty} \frac{1}{n!} (\theta\boldsymbol{a}^\wedge)^n \\
&= \boldsymbol{I} + \underbrace{\left(\theta - \frac{\theta^3}{3!} + \frac{\theta^5}{5!} - \cdots\right)}_{\sin\theta} \boldsymbol{a}^\wedge + \underbrace{\left(\frac{\theta^2}{2!} - \frac{\theta^4}{4!} + \cdots\right)}_{1 - \cos\theta} (\boldsymbol{a}^\wedge)^2 \\
&= \boldsymbol{I} + \sin\theta\,\boldsymbol{a}^\wedge + (1 - \cos\theta)(\boldsymbol{a}\boldsymbol{a}^T - \boldsymbol{I}) \\
&= \cos\theta\,\boldsymbol{I} + (1 - \cos\theta)\boldsymbol{a}\boldsymbol{a}^T + \sin\theta\,\boldsymbol{a}^\wedge
\end{aligned}
$$

**结论**：$\mathfrak{so}(3)$ 的指数映射恰好就是**罗德里格斯公式**，$\mathfrak{so}(3)$ 的物理意义就是**旋转向量**。

### 5.4 对数映射与映射性质

从 $\boldsymbol{R} \in SO(3)$ 反推 $\boldsymbol{\phi} = \theta\boldsymbol{a} \in \mathfrak{so}(3)$（对数映射 $\boldsymbol{\phi} = \ln(\boldsymbol{R})^\vee$）：

- **求转角 $\theta$**（对罗德里格斯公式两边取迹 $\operatorname{tr}$）：
  $$\operatorname{tr}(\boldsymbol{R}) = 1 + 2\cos\theta \implies \theta = \arccos\frac{\operatorname{tr}(\boldsymbol{R}) - 1}{2}$$
- **求转轴 $\boldsymbol{a}$**：转轴上的向量旋转后不变，求解 $\boldsymbol{R}\boldsymbol{a} = \boldsymbol{a}$（即特征值 $1$ 对应的单位特征向量）。
- **满射非单射**：由于旋转具有 $2\pi$ 周期性，多个 $\mathfrak{so}(3)$ 元素对应同一个 $SO(3)$ 矩阵；仅当转角限制在 $[-\pi, \pi]$ 内时才一一对应。

### 5.5 初识 $\mathfrak{se}(3)$

$SE(3)$ 对应的李代数 $\mathfrak{se}(3)$ 位于 $\mathbb{R}^6$ 空间：

$$
\mathfrak{se}(3) = \left\{ \boldsymbol{\xi} = \begin{bmatrix} \boldsymbol{\rho} \\ \boldsymbol{\phi} \end{bmatrix} \in \mathbb{R}^6, \; \boldsymbol{\xi}^\wedge = \begin{bmatrix} \boldsymbol{\phi}^\wedge & \boldsymbol{\rho} \\ \boldsymbol{0}^T & 0 \end{bmatrix} \in \mathbb{R}^{4\times 4} \right\}
$$

> [!info] 预告（衔接 Day 02）
> $\mathfrak{se}(3)$ 的前三维 $\boldsymbol{\rho}$ **并不直接等于**变换矩阵中的平移 $\boldsymbol{t}$，二者之间相差一个左雅可比矩阵（$\boldsymbol{t} = \boldsymbol{J}\boldsymbol{\rho}$），将在 [[SLAM_Day02_BCH与右雅可比]] 中深入推导。

---

## 6. 本日验收自测

> [!question]- Q1：IMU 预积分更新姿态时，应该左乘还是右乘？为什么？
> **右乘**（$\boldsymbol{R}_{WB_2} = \boldsymbol{R}_{WB_1} \cdot \Delta\boldsymbol{R}_{B_1B_2}$）。因为 IMU 固连在机身上，测量的是相对自身局部坐标系的旋转增量，遵循“左世界、右自身”。

> [!question]- Q2：既然四元数没有万向锁，为什么优化位姿时还要用李代数？
> 单位四元数受 $\|\boldsymbol{q}\|=1$ 约束，本质上是四维球面 $S^3$（仍是李群），直接加减会脱离球面；而李代数 $\mathfrak{so}(3)$ 是无约束的 3 维平直线型空间，可直接求导和迭代更新。

> [!question]- Q3：指数映射 $\exp: \mathfrak{so}(3) \to SO(3)$ 是一一对应的吗？
> 不是，它是**满射但非单射**（旋转有 $2\pi$ 周期性）。将转角限定在 $[-\pi, \pi]$ 区间内时才是一一对应。