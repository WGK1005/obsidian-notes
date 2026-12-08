---
title: SLAM 理论基础 Day 04 - IMU 误差模型与 ESKF 连续时间状态方程
date: 2026-12-07
tags:
  - SLAM
  - IMU
  - ESKF
  - FAST-LIO
  - 状态估计
status: completed
prev: "[[DAY3 伴随矩阵、不确定性传播与 Sophus]]"
next: "[[DAY5  ESKF 离散化、切空间重置与 FAST-LIO 全流程]]"
---

> [!abstract] 本日核心目标
> 1. 掌握 IMU 的两类随机误差模型（测量白噪声 + 零偏随机游走）及其在 SLAM 中的定位。
> 2. 理解 **ESKF（误差状态卡尔曼滤波）** 将状态拆分为“名义状态 + 误差状态”的四大工程优势。
> 3. 熟悉 18 维状态向量（含重力向量 $\boldsymbol{g}$）及其连续时间运动学方程。
> 4. 不跳步手推核心非线性耦合项：**旋转误差方程 $\delta\dot{\boldsymbol{\theta}}$** 与 **速度误差方程 $\delta\dot{\boldsymbol{v}}$**。

---

## 1. IMU 传感器特性与误差模型

### 1.1 传感器特点与互补性
- **高频输出（100–400 Hz）**：远高于相机与激光雷达（10–30 Hz），可在两帧之间提供高频率运动预测，并用于激光点云运动去畸变。
- **抗环境退化**：不依赖光照和纹理，不受雨雪雾反射干扰。
- **核心短板**：积分漂移随时间快速发散，仅适合短时高频推算，必须依靠雷达或相机观测进行周期性修正。

### 1.2 两类随机误差建模（确定性安装/尺度误差通过离线标定消除）
1. **测量高斯白噪声（White Noise）**：$\boldsymbol{\eta}_a$（加速度计）、$\boldsymbol{\eta}_g$（陀螺仪），直接叠加在每次采样读数上。
2. **零偏随机游走（Bias Random Walk）**：$\boldsymbol{b}_a, \boldsymbol{b}_g$，随温度与时间缓慢变化，建模为布朗运动（导数为高斯白噪声），必须在滤波/优化过程中实时在线估计：
   $$\dot{\boldsymbol{b}}_{a,t} = \boldsymbol{\eta}_{ba}, \qquad \dot{\boldsymbol{b}}_{g,t} = \boldsymbol{\eta}_{bg}$$

---

## 2. 为什么现代 LIO/VIO 普遍采用 ESKF？

传统 EKF 直接估计全局状态量；而 **ESKF** 将真实状态 $\boldsymbol{x}_t$ 拆解为**名义状态 $\boldsymbol{x}$（大信号）**与**误差状态 $\delta\boldsymbol{x}$（小信号）**：

$$
\text{真实状态 } \boldsymbol{x}_t \;=\; \text{名义状态 } \boldsymbol{x} \;\oplus\; \text{误差状态 } \delta\boldsymbol{x}
$$

- **名义状态（Nominal State）**：直接对 IMU 读数积分，承载系统的主要非线性大运动；因未考虑噪声与零偏误差，会随时间累积漂移。
- **误差状态（Error State）**：放入卡尔曼滤波器中估计的微小偏差。每次外部观测更新后，将估计出的 $\delta\boldsymbol{x}$ 注入名义状态，随后将 $\delta\boldsymbol{x}$ **清零重置**。

> [!tip] ESKF 相比传统 EKF 的四大优势
> 1. **旋转参数极简**：误差旋转 $\delta\boldsymbol{\theta}$ 仅需 **3 维李代数向量**（最小参数化），无需 4 维四元数（有模长约束）或 9 维旋转矩阵（有正交约束）。
> 2. **远离奇异点**：每次更新后重置归零，$\delta\boldsymbol{x}$ 始终在原点附近微小波动，线性化近似极准且无万向锁风险。
> 3. **二阶小量可忽略**：$\delta\boldsymbol{\theta}^\wedge\delta\boldsymbol{b}_a$、$\delta\boldsymbol{\theta}^\wedge\boldsymbol{\eta}_a$ 等二阶小量直接舍去，雅可比矩阵形式极简。
> 4. **动力学平缓**：剧烈运动全由名义状态承担，误差状态变化缓慢。

---

## 3. 18 维状态量与连续时间运动学

### 3.1 状态向量定义（18 DOF）

$$
\boldsymbol{x}_t = [\boldsymbol{p}_t,\; \boldsymbol{R}_t,\; \boldsymbol{v}_t,\; \boldsymbol{b}_{a,t},\; \boldsymbol{b}_{g,t},\; \boldsymbol{g}_t]^T \in \mathbb{R}^{15} \times SO(3)
$$

> [!info] 为什么要把常量重力 $\boldsymbol{g}$ 放进状态量？
> 若不估计 $\boldsymbol{g}$，系统启动前必须精确标定 IMU 相对水平面的初始倾斜姿态 $\boldsymbol{R}(0)$；将 $\boldsymbol{g}$ 纳入待估状态后，启动时可直接令 $\boldsymbol{R}(0) = \boldsymbol{I}$，由滤波器在运行过程中自动估计出重力向量方向。

### 3.2 真实状态与名义状态运动学方程

记机身系下加速度计读数为 $\tilde{\boldsymbol{a}}$、陀螺仪读数为 $\tilde{\boldsymbol{\omega}}$：

$$
\begin{cases}
\dot{\boldsymbol{p}}_t = \boldsymbol{v}_t \\
\dot{\boldsymbol{v}}_t = \boldsymbol{R}_t(\tilde{\boldsymbol{a}} - \boldsymbol{b}_{a,t} - \boldsymbol{\eta}_a) + \boldsymbol{g}_t \\
\dot{\boldsymbol{R}}_t = \boldsymbol{R}_t(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_{g,t} - \boldsymbol{\eta}_g)^\wedge \\
\dot{\boldsymbol{b}}_{g,t} = \boldsymbol{\eta}_{bg} \\
\dot{\boldsymbol{b}}_{a,t} = \boldsymbol{\eta}_{ba} \\
\dot{\boldsymbol{g}}_t = \boldsymbol{0}
\end{cases}
$$

**名义状态方程**形式完全相同，只需去掉下标 $t$ 并将所有噪声项 $\boldsymbol{\eta}$ 置零。

### 3.3 误差状态定义（旋转采用右乘扰动）

$$
\begin{gathered}
\boldsymbol{p}_t = \boldsymbol{p} + \delta\boldsymbol{p}, \quad \boldsymbol{v}_t = \boldsymbol{v} + \delta\boldsymbol{v}, \quad \boldsymbol{b}_{a,t} = \boldsymbol{b}_a + \delta\boldsymbol{b}_a, \quad \boldsymbol{b}_{g,t} = \boldsymbol{b}_g + \delta\boldsymbol{b}_g, \quad \boldsymbol{g}_t = \boldsymbol{g} + \delta\boldsymbol{g} \\
\boxed{\boldsymbol{R}_t = \boldsymbol{R}\,\delta\boldsymbol{R} = \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})}
\end{gathered}
$$

线性变量直接求导相减，立即得到 4 条平凡误差方程：

$$
\delta\dot{\boldsymbol{p}} = \delta\boldsymbol{v}, \qquad \delta\dot{\boldsymbol{b}}_g = \boldsymbol{\eta}_{bg}, \qquad \delta\dot{\boldsymbol{b}}_a = \boldsymbol{\eta}_{ba}, \qquad \delta\dot{\boldsymbol{g}} = \boldsymbol{0}
$$

---

## 4. 核心手推：旋转与速度误差方程

### 4.1 旋转误差方程 $\delta\dot{\boldsymbol{\theta}}$ 推导

1. **利用乘积求导法则展开 $\boldsymbol{R}_t = \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})$**（因 $\delta\boldsymbol{\theta}$ 为极小量，$\mathbf{J}_r(\delta\boldsymbol{\theta}) \approx \boldsymbol{I}$，故 $\frac{d}{dt}\text{Exp}(\delta\boldsymbol{\theta}) \approx \text{Exp}(\delta\boldsymbol{\theta})\,\delta\dot{\boldsymbol{\theta}}^\wedge$）：
   $$\dot{\boldsymbol{R}}_t = \dot{\boldsymbol{R}}\,\text{Exp}(\delta\boldsymbol{\theta}) + \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})\,\delta\dot{\boldsymbol{\theta}}^\wedge = \boldsymbol{R}(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\text{Exp}(\delta\boldsymbol{\theta}) + \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})\,\delta\dot{\boldsymbol{\theta}}^\wedge$$
2. **联立真实运动学方程 $\dot{\boldsymbol{R}}_t = \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_{g,t} - \boldsymbol{\eta}_g)^\wedge$**，左约去 $\boldsymbol{R}$ 并移项：
   $$\text{Exp}(\delta\boldsymbol{\theta})\,\delta\dot{\boldsymbol{\theta}}^\wedge = \text{Exp}(\delta\boldsymbol{\theta})(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_{g,t} - \boldsymbol{\eta}_g)^\wedge - (\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\,\text{Exp}(\delta\boldsymbol{\theta})$$
3. **利用 $SO(3)$ 伴随交换性质 $\boldsymbol{\phi}^\wedge\boldsymbol{Q} = \boldsymbol{Q}(\boldsymbol{Q}^T\boldsymbol{\phi})^\wedge$**（令 $\boldsymbol{Q} = \text{Exp}(\delta\boldsymbol{\theta})$，则 $\boldsymbol{Q}^T = \text{Exp}(-\delta\boldsymbol{\theta})$）：
   $$(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\,\text{Exp}(\delta\boldsymbol{\theta}) = \text{Exp}(\delta\boldsymbol{\theta})\left[\text{Exp}(-\delta\boldsymbol{\theta})(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)\right]^\wedge$$
4. **左约去 $\text{Exp}(\delta\boldsymbol{\theta})$ 并去掉反对称符号 $\wedge$**：
   $$\delta\dot{\boldsymbol{\theta}} = (\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_{g,t} - \boldsymbol{\eta}_g) - \text{Exp}(-\delta\boldsymbol{\theta})(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)$$
5. **一阶泰勒展开 $\text{Exp}(-\delta\boldsymbol{\theta}) \approx \boldsymbol{I} - \delta\boldsymbol{\theta}^\wedge$ 并使用叉乘交换变号**：
   $$
   \begin{aligned}
   \delta\dot{\boldsymbol{\theta}} &\approx (\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g - \delta\boldsymbol{b}_g - \boldsymbol{\eta}_g) - (\boldsymbol{I} - \delta\boldsymbol{\theta}^\wedge)(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g) \\
   &= -\delta\boldsymbol{b}_g - \boldsymbol{\eta}_g + \delta\boldsymbol{\theta}^\wedge(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g) \\
   &= \boxed{-(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\delta\boldsymbol{\theta} - \delta\boldsymbol{b}_g - \boldsymbol{\eta}_g}
   \end{aligned}
   $$

### 4.2 速度误差方程 $\delta\dot{\boldsymbol{v}}$ 推导

1. **一阶展开 $\text{Exp}(\delta\boldsymbol{\theta}) \approx \boldsymbol{I} + \delta\boldsymbol{\theta}^\wedge$**：
   $$
   \begin{aligned}
   \dot{\boldsymbol{v}}_t &= \boldsymbol{R}\,\text{Exp}(\delta\boldsymbol{\theta})(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a - \delta\boldsymbol{b}_a - \boldsymbol{\eta}_a) + \boldsymbol{g} + \delta\boldsymbol{g} \\
   &\approx \boldsymbol{R}(\boldsymbol{I} + \delta\boldsymbol{\theta}^\wedge)(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a - \delta\boldsymbol{b}_a - \boldsymbol{\eta}_a) + \boldsymbol{g} + \delta\boldsymbol{g}
   \end{aligned}
   $$
2. **展开括号并忽略二阶小量（$\delta\boldsymbol{\theta}^\wedge\delta\boldsymbol{b}_a$ 与 $\delta\boldsymbol{\theta}^\wedge\boldsymbol{\eta}_a$）**：
   $$\dot{\boldsymbol{v}}_t \approx \underbrace{\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a) + \boldsymbol{g}}_{\dot{\boldsymbol{v}}} + \boldsymbol{R}\delta\boldsymbol{\theta}^\wedge(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a) - \boldsymbol{R}\delta\boldsymbol{b}_a - \boldsymbol{R}\boldsymbol{\eta}_a + \delta\boldsymbol{g}$$
3. **减去名义导数 $\dot{\boldsymbol{v}}$ 并叉乘交换变号**（各向同性零均值白噪声经正交阵 $\boldsymbol{R}$ 旋转后协方差不变，常将 $-\boldsymbol{R}\boldsymbol{\eta}_a$ 简记为 $-\boldsymbol{\eta}_a$）：
   $$\boxed{\delta\dot{\boldsymbol{v}} = -\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)^\wedge\delta\boldsymbol{\theta} - \boldsymbol{R}\delta\boldsymbol{b}_a - \boldsymbol{\eta}_a + \delta\boldsymbol{g}}$$

---

## 5. 汇总：连续时间线性误差状态方程

$$
\begin{cases}
\delta\dot{\boldsymbol{p}} = \delta\boldsymbol{v} \\
\delta\dot{\boldsymbol{v}} = -\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)^\wedge\delta\boldsymbol{\theta} - \boldsymbol{R}\delta\boldsymbol{b}_a - \boldsymbol{\eta}_a + \delta\boldsymbol{g} \\
\delta\dot{\boldsymbol{\theta}} = -(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\delta\boldsymbol{\theta} - \delta\boldsymbol{b}_g - \boldsymbol{\eta}_g \\
\delta\dot{\boldsymbol{b}}_g = \boldsymbol{\eta}_{bg} \\
\delta\dot{\boldsymbol{b}}_a = \boldsymbol{\eta}_{ba} \\
\delta\dot{\boldsymbol{g}} = \boldsymbol{0}
\end{cases}
$$

---

## 6. 本日验收自测与解析

> [!question]- Q1：为什么机器人静止在地面上时，只要姿态角有一点点误差 $\delta\boldsymbol{\theta}$，速度误差就会迅速发散？
> 静止时加速度计测量的并非 $0$，而是向上的地面支持力（比力 $\tilde{\boldsymbol{a}} - \boldsymbol{b}_a \approx -\boldsymbol{R}^T\boldsymbol{g}$，模长约 $9.8\text{ m/s}^2$）。在速度更新 $\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a) + \boldsymbol{g}$ 中，若姿态 $\boldsymbol{R}$ 存在微小倾斜误差 $\delta\boldsymbol{\theta}$，重力在水平方向上的投影就无法被完全抵消，会残留下一个虚假的水平加速度（量级约 $g\delta\theta$）。经过一次积分变成随时间线性增长的速度漂移（$g\delta\theta \cdot t$），二次积分变成平方级的位置发散（$\frac{1}{2}g\delta\theta \cdot t^2$）。

> [!question]- Q2：推导 $\delta\dot{\boldsymbol{\theta}}$ 时，为什么必须用到 $SO(3)$ 的伴随交换性质？
> 联立真实与名义旋转导数时，等式左侧是 $\text{Exp}(\delta\boldsymbol{\theta})\,\delta\dot{\boldsymbol{\theta}}^\wedge$，而右侧名义角速度项为 $(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\text{Exp}(\delta\boldsymbol{\theta})$，其中 $\text{Exp}(\delta\boldsymbol{\theta})$ 位于矩阵右侧。由于矩阵乘法不可交换，必须借助伴随性质 $\boldsymbol{\phi}^\wedge\boldsymbol{Q} = \boldsymbol{Q}(\boldsymbol{Q}^T\boldsymbol{\phi})^\wedge$ 将 $\text{Exp}(\delta\boldsymbol{\theta})$ 搬运到最左侧，才能两边同时消去并提取出 $\delta\dot{\boldsymbol{\theta}}$。