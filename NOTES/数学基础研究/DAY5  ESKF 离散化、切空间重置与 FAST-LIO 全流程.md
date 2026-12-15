---
title: SLAM 理论基础 Day 05 - ESKF 离散化、切空间重置与 FAST-LIO 全流程
date: 2026-12-08
tags:
  - SLAM
  - ESKF
  - FAST-LIO
  - 卡尔曼滤波
  - 点云去畸变
status: completed
prev: "[[DAY4  IMU 误差模型与 ESKF 连续时间状态方程]]"
next: "[[DAY6 - 点云预处理、3D-3D 配准与激光 SLAM 框架]]"
---


> [!abstract] 本日核心目标
> 1. 掌握连续时间 ESKF 方程的**欧拉离散化**方法，明确 $18\times 18$ 状态转移矩阵 $\boldsymbol{F}$ 与过程噪声协方差 $\boldsymbol{Q}$ 的构造。
> 2. 理解观测更新后的状态注入（$\boxplus$）、均值清零以及**协方差切空间投影重置（$\boldsymbol{P}_{\text{reset}}$）**的推导与工程意义。
> 3. 串联 **FAST-LIO** 紧耦合架构全流程（前向传播、反向传播去畸变、IEKF 迭代更新与降维卡尔曼增益）。

---

## 1. 从连续到离散：ESKF 预测步

设相邻两帧 IMU 采样时间间隔为 $\Delta t$，采用欧拉积分将 Day 04 的连续时间方程离散化。

### 1.1 名义状态离散递推（不考虑噪声）

$$\begin{cases} \boldsymbol{p}(t + \Delta t) = \boldsymbol{p}(t) + \boldsymbol{v}\Delta t + \frac{1}{2}\big(\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)\big)\Delta t^2 + \frac{1}{2}\boldsymbol{g}\Delta t^2 \\ \boldsymbol{v}(t + \Delta t) = \boldsymbol{v}(t) + \boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)\Delta t + \boldsymbol{g}\Delta t \\ \boldsymbol{R}(t + \Delta t) = \boldsymbol{R}(t)\,\text{Exp}\!\big((\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)\Delta t\big) \\ \boldsymbol{b}_a(t + \Delta t) = \boldsymbol{b}_a(t), \quad \boldsymbol{b}_g(t + \Delta t) = \boldsymbol{b}_g(t), \quad \boldsymbol{g}(t + \Delta t) = \boldsymbol{g}(t) \end{cases}$$

### 1.2 误差状态离散递推与状态转移矩阵 $\boldsymbol{F}$

旋转误差 $\delta\dot{\boldsymbol{\theta}} = -(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)^\wedge\delta\boldsymbol{\theta} - \delta\boldsymbol{b}_g - \boldsymbol{\eta}_g$ 为一阶线性矩阵微分方程，在 $\Delta t$ 内积分得到矩阵指数项 $\text{Exp}\!\big(-(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)\Delta t\big)$：

$$\begin{cases} \delta\boldsymbol{p}(t + \Delta t) = \delta\boldsymbol{p} + \delta\boldsymbol{v}\Delta t \\ \delta\boldsymbol{v}(t + \Delta t) = \delta\boldsymbol{v} + \big(-\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)^\wedge \delta\boldsymbol{\theta} - \boldsymbol{R}\delta\boldsymbol{b}_a + \delta\boldsymbol{g}\big)\Delta t + \boldsymbol{\eta}_v \\ \delta\boldsymbol{\theta}(t + \Delta t) = \text{Exp}\!\big(-(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)\Delta t\big)\delta\boldsymbol{\theta} - \delta\boldsymbol{b}_g\Delta t - \boldsymbol{\eta}_\theta \\ \delta\boldsymbol{b}_a(t + \Delta t) = \delta\boldsymbol{b}_a + \boldsymbol{\eta}_a, \quad \delta\boldsymbol{b}_g(t + \Delta t) = \delta\boldsymbol{b}_g + \boldsymbol{\eta}_g, \quad \delta\boldsymbol{g}(t + \Delta t) = \delta\boldsymbol{g} \end{cases}$$

将误差状态向量按 $\delta\boldsymbol{x} = [\delta\boldsymbol{p},\, \delta\boldsymbol{v},\, \delta\boldsymbol{\theta},\, \delta\boldsymbol{b}_a,\, \delta\boldsymbol{b}_g,\, \delta\boldsymbol{g}]^T \in \mathbb{R}^{18}$ 排列，提取线性系数即得状态转移矩阵 $\boldsymbol{F}$：

$$\boldsymbol{F} = \begin{bmatrix} \boldsymbol{I} & \boldsymbol{I}\Delta t & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} \\ \boldsymbol{0} & \boldsymbol{I} & -\boldsymbol{R}(\tilde{\boldsymbol{a}} - \boldsymbol{b}_a)^\wedge \Delta t & -\boldsymbol{R}\Delta t & \boldsymbol{0} & \boldsymbol{I}\Delta t \\ \boldsymbol{0} & \boldsymbol{0} & \text{Exp}(-(\tilde{\boldsymbol{\omega}} - \boldsymbol{b}_g)\Delta t) & \boldsymbol{0} & -\boldsymbol{I}\Delta t & \boldsymbol{0} \\ \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{I} & \boldsymbol{0} & \boldsymbol{0} \\ \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{I} & \boldsymbol{0} \\ \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{I} \end{bmatrix}$$

### 1.3 过程噪声协方差 $\boldsymbol{Q}$ 与预测公式

- **离散噪声标准差缩放**：连续白噪声方差随积分时间线性累积，故离散标准差需乘以 $\sqrt{\Delta t}$：
  $$\sigma(\boldsymbol{\eta}_v) = \sqrt{\Delta t}\sigma_a, \quad \sigma(\boldsymbol{\eta}_\theta) = \sqrt{\Delta t}\sigma_g, \quad \sigma(\boldsymbol{\eta}_g) = \sqrt{\Delta t}\sigma_{bg}, \quad \sigma(\boldsymbol{\eta}_a) = \sqrt{\Delta t}\sigma_{ba}$$
- **过程噪声协方差矩阵**（位置与重力方程无直接输入噪声，首尾块为零）：
  $$\boldsymbol{Q} = \text{diag}\big(\boldsymbol{0}_3,\, \text{Cov}(\boldsymbol{\eta}_v),\, \text{Cov}(\boldsymbol{\eta}_\theta),\, \text{Cov}(\boldsymbol{\eta}_a),\, \text{Cov}(\boldsymbol{\eta}_g),\, \boldsymbol{0}_3\big)$$
- **预测步计算**：由于每次更新后误差状态会被清零，预测均值恒为 $\delta\boldsymbol{x}_{\text{pred}} = \boldsymbol{0}$，核心计算为名义状态积分与协方差传播：
  $$\boldsymbol{P}_{\text{pred}} = \boldsymbol{F}\boldsymbol{P}\boldsymbol{F}^T + \boldsymbol{Q}$$

---

## 2. 观测更新与切空间投影重置（Reset）

### 2.1 卡尔曼增益与误差更新

当外部观测 $\boldsymbol{z} = h(\boldsymbol{x}) + \boldsymbol{v}$（$\boldsymbol{v} \sim \mathcal{N}(\boldsymbol{0}, \boldsymbol{V})$）到达时，计算观测残差对误差状态的雅可比 $\boldsymbol{H} = \frac{\partial h}{\partial \delta\boldsymbol{x}}$：

$$\begin{cases} \boldsymbol{K} = \boldsymbol{P}_{\text{pred}}\boldsymbol{H}^T(\boldsymbol{H}\boldsymbol{P}_{\text{pred}}\boldsymbol{H}^T + \boldsymbol{V})^{-1} \\ \delta\boldsymbol{x}_k = \boldsymbol{K}\big(\boldsymbol{z} - h(\hat{\boldsymbol{x}})\big) \\ \boldsymbol{P} = (\boldsymbol{I} - \boldsymbol{K}\boldsymbol{H})\boldsymbol{P}_{\text{pred}} \end{cases}$$

### 2.2 状态注入与切空间投影重置

1. **注入名义状态（广义加法 $\boldsymbol{x}_{k+1} = \boldsymbol{x}_k \boxplus \delta\boldsymbol{x}_k$）**：
   $$\boldsymbol{R}_{k+1} = \boldsymbol{R}_k\,\text{Exp}(\delta\boldsymbol{\theta}_k), \qquad \boldsymbol{p}_{k+1} = \boldsymbol{p}_k + \delta\boldsymbol{p}_k, \quad \text{其余线性量直接相加}$$
2. **误差均值清零**：$\delta\boldsymbol{x} \leftarrow \boldsymbol{0}$。
3. **协方差切空间投影重置**：
   - 更新后名义旋转变为 $\boldsymbol{R}^+ = \boldsymbol{R}_k\text{Exp}(\delta\boldsymbol{\theta}_k)$，原切空间的高斯分布需投影至新切空间。
   - 由真值不变性 $\boldsymbol{R}^+\text{Exp}(\delta\boldsymbol{\theta}^+) = \boldsymbol{R}_k\text{Exp}(\delta\boldsymbol{\theta}) \implies \text{Exp}(\delta\boldsymbol{\theta}^+) = \text{Exp}(-\delta\boldsymbol{\theta}_k)\text{Exp}(\delta\boldsymbol{\theta})$，利用一阶 BCH 展开并求偏导得：
     $$\boldsymbol{J}_\theta = \frac{\partial \delta\boldsymbol{\theta}^+}{\partial \delta\boldsymbol{\theta}} \approx \boldsymbol{I} - \frac{1}{2}\delta\boldsymbol{\theta}_k^\wedge$$
   - 构造 $18\times 18$ 雅可比 $\boldsymbol{J}_k = \text{diag}(\boldsymbol{I}_3, \boldsymbol{I}_3, \boldsymbol{J}_\theta, \boldsymbol{I}_3, \boldsymbol{I}_3, \boldsymbol{I}_3)$，重置协方差：
     $$\boldsymbol{P}_{\text{reset}} = \boldsymbol{J}_k \boldsymbol{P} \boldsymbol{J}_k^T$$

> [!info] 工程实践：ESKF vs 迭代卡尔曼滤波（IEKF）
> 在普通单次更新 ESKF 中，由于 $\delta\boldsymbol{\theta}_k$ 极小，$\boldsymbol{J}_k \approx \boldsymbol{I}$，多数实现可省略该步；但在 **FAST-LIO** 等需要多次迭代的 **IEKF** 框架中，每次迭代都会切换线性化切空间，必须进行切空间投影以保证一致性。

---

## 3. 实战合体：FAST-LIO 紧耦合全流程

```text
IMU 数据流 (200Hz) ──► [1. 前向传播] ──► 积分名义状态 + 传播协方差 P (记录每帧 IMU 预测位姿)
                                              │
LiDAR 点云 (10-50Hz) ─► [2. 反向传播去畸变] ◄─┘
                            │ (将整帧扫描点统一变换至扫描结束时刻 t_k 的雷达系)
                            ▼
                       [3. 特征提取 & 残差构建] ──► 提取角点/面点，在子地图中找近邻平面算点面残差
                            │
                            ▼
                       [4. IEKF 迭代更新] ──► 迭代收敛后输出里程计，并将去畸变点云插入全局地图