---
title: SLAM 理论基础 Day 12 - IMU 预积分完整原理、推导与工程落地
date: 2026-12-19
tags:
  - SLAM
  - 后端优化
  - IMU
  - 预积分
  - 因子图
  - VINS-Mono
  - LIO-SAM
status: completed
prev: "[[DAY11 - 稀疏线性代数、舒尔补与边缘化]]"
next: "[[DAY13 - 回环检测与全局位姿图优化]]"
---

> [!abstract] 本日核心目标
> 1. 理解直接将世界系 IMU 积分放入因子图优化时的两大算力痛点（起点位姿耦合与零偏更新耦合）。
> 2. 掌握**坐标系解耦**核心思想：左乘 $\boldsymbol{R}_i^T$ 将积分切换至第 $i$ 帧机身系，得到与起点位姿及重力无关的预积分量 $(\Delta\boldsymbol{R}_{ij}, \Delta\boldsymbol{v}_{ij}, \Delta\boldsymbol{p}_{ij})$ 及离散递推公式。
> 3. 掌握零偏微调时的**一阶泰勒雅可比修正**公式与重积分（Re-propagation）阈值机制。
> 4. 复用 Day 05 的 ESKF 误差方程模板，建立 **15 维误差状态递推矩阵 $\boldsymbol{F}_k$**，同步递推**协方差 $\Sigma_{i,k}$** 与**零偏雅可比 $\boldsymbol{J}_{i,k}$**，并构造完整的 **15 维 IMU 预积分因子残差**。

---

## 1. 痛点：为什么不能直接把普通 IMU 积分塞进因子图？

关键帧频率通常为 10 Hz（每 0.1 s 一帧），而 IMU 高达 200 Hz，相邻两关键帧 $i, j$ 之间夹着 20–200 帧 IMU 读数。世界系下的普通积分方程为：

$$
\begin{aligned}
\boldsymbol{R}_j &= \boldsymbol{R}_i \prod_{k=i}^{j-1} \text{Exp}\!\big((\tilde{\boldsymbol{\omega}}_k - \boldsymbol{b}_{g,k})\Delta t\big) \\
\boldsymbol{v}_j &= \boldsymbol{v}_i + \boldsymbol{g}\Delta t_{ij} + \int_{t_i}^{t_j} \boldsymbol{R}_t(\tilde{\boldsymbol{a}}_t - \boldsymbol{b}_{a,t})\,dt \\
\boldsymbol{p}_j &= \boldsymbol{p}_i + \boldsymbol{v}_i\Delta t_{ij} + \frac{1}{2}\boldsymbol{g}\Delta t_{ij}^2 + \iint_{t_i}^{t_j} \boldsymbol{R}_t(\tilde{\boldsymbol{a}}_t - \boldsymbol{b}_{a,t})\,dt^2
\end{aligned}
$$

后端优化迭代时，每次微调关键帧 $i$ 的状态都会引爆两个算力痛点：
- **痛点 A（起点位姿耦合）**：积分式内部每一时刻都包含 $\boldsymbol{R}_t$（依赖起点 $\boldsymbol{R}_i$），一旦 $\boldsymbol{R}_i$ 被优化器修改，整段 IMU 数据就必须从头重新积分。
- **痛点 B（零偏更新耦合）**：优化器微调零偏 $\boldsymbol{b}_{a,i}, \boldsymbol{b}_{g,i}$ 后，若直接重积分同样开销巨大。

---

## 2. 破局魔法 1：坐标系解耦（在第 $i$ 帧机身系下预积分）

将所有与起点状态 $(\boldsymbol{p}_i, \boldsymbol{v}_i, \boldsymbol{R}_i)$ 和重力 $\boldsymbol{g}$ 相关的项移至等号左侧，两边同时左乘 $\boldsymbol{R}_i^T$，定义局部相对旋转 $\Delta\boldsymbol{R}_{it} \triangleq \boldsymbol{R}_i^T\boldsymbol{R}_t$，并假设关键帧间隔短时间内零偏恒定（$\boldsymbol{b}_{a,t} \approx \boldsymbol{b}_{a,i}, \; \boldsymbol{b}_{g,t} \approx \boldsymbol{b}_{g,i}$）：

1. **旋转预积分项** $\Delta\boldsymbol{R}_{ij}$：
   $$\Delta\boldsymbol{R}_{ij} \triangleq \boldsymbol{R}_i^T \boldsymbol{R}_j = \prod_{k=i}^{j-1} \text{Exp}\!\big((\tilde{\boldsymbol{\omega}}_k - \boldsymbol{b}_{g,i} - \boldsymbol{\eta}_{g,k})\Delta t\big)$$
2. **速度预积分项** $\Delta\boldsymbol{v}_{ij}$（VINS-Mono 记为 $\boldsymbol{\beta}_{ij}$）：
   $$\Delta\boldsymbol{v}_{ij} \triangleq \boldsymbol{R}_i^T(\boldsymbol{v}_j - \boldsymbol{v}_i - \boldsymbol{g}\Delta t_{ij}) = \int_{t_i}^{t_j} \Delta\boldsymbol{R}_{it}(\tilde{\boldsymbol{a}}_t - \boldsymbol{b}_{a,i} - \boldsymbol{\eta}_{a,t})\,dt$$
3. **位置预积分项** $\Delta\boldsymbol{p}_{ij}$（VINS-Mono 记为 $\boldsymbol{\alpha}_{ij}$）：
   $$\Delta\boldsymbol{p}_{ij} \triangleq \boldsymbol{R}_i^T\!\left(\boldsymbol{p}_j - \boldsymbol{p}_i - \boldsymbol{v}_i\Delta t_{ij} - \frac{1}{2}\boldsymbol{g}\Delta t_{ij}^2\right) = \iint_{t_i}^{t_j} \Delta\boldsymbol{R}_{it}(\tilde{\boldsymbol{a}}_t - \boldsymbol{b}_{a,i} - \boldsymbol{\eta}_{a,t})\,dt^2$$

> [!tip] 物理直觉
> 等号右侧彻底消除了 $\boldsymbol{R}_i, \boldsymbol{v}_i, \boldsymbol{p}_i, \boldsymbol{g}$，仅与 IMU 原始测量和第 $i$ 帧零偏有关——无论载体在世界系何处、朝向如何，在这段时间内“相对出发瞬间转了多少、加速了多少、移动了多远”是完全固定的。

### 2.1 离散递推公式（工程实现）

初始时刻 $k = i$ 置零：$\Delta\boldsymbol{p}_{ii} = \boldsymbol{0}, \; \Delta\boldsymbol{v}_{ii} = \boldsymbol{0}, \; \Delta\boldsymbol{R}_{ii} = \boldsymbol{I}$。每来一帧 IMU 数据按欧拉积分递推（VINS-Mono 工程中常采用精度更高的**中值积分**，思想一致）：

$$
\begin{cases}
\Delta\boldsymbol{p}_{i,k+1} = \Delta\boldsymbol{p}_{i,k} + \Delta\boldsymbol{v}_{i,k}\Delta t + \frac{1}{2}\Delta\boldsymbol{R}_{i,k}(\tilde{\boldsymbol{a}}_k - \bar{\boldsymbol{b}}_{a,i})\Delta t^2 \\
\Delta\boldsymbol{v}_{i,k+1} = \Delta\boldsymbol{v}_{i,k} + \Delta\boldsymbol{R}_{i,k}(\tilde{\boldsymbol{a}}_k - \bar{\boldsymbol{b}}_{a,i})\Delta t \\
\Delta\boldsymbol{R}_{i,k+1} = \Delta\boldsymbol{R}_{i,k}\,\text{Exp}\!\big((\tilde{\boldsymbol{\omega}}_k - \bar{\boldsymbol{b}}_{g,i})\Delta t\big)
\end{cases}
$$

---

## 3. 破局魔法 2：零偏更新的一阶泰勒修正

设预积分计算时使用的旧零偏为 $(\bar{\boldsymbol{b}}_{a,i}, \bar{\boldsymbol{b}}_{g,i})$，优化迭代后更新为 $\boldsymbol{b}_{a,i} = \bar{\boldsymbol{b}}_{a,i} + \delta\boldsymbol{b}_{a,i}$ 与 $\boldsymbol{b}_{g,i} = \bar{\boldsymbol{b}}_{g,i} + \delta\boldsymbol{b}_{g,i}$。当增量较小时，直接利用预存的零偏雅可比做一阶线性修正，避免重积分：

$$
\begin{aligned}
\Delta\hat{\boldsymbol{R}}_{ij}(\boldsymbol{b}_{g,i}) &\approx \Delta\tilde{\boldsymbol{R}}_{ij}(\bar{\boldsymbol{b}}_{g,i})\,\text{Exp}\!\left(\boldsymbol{J}_{\Delta\boldsymbol{R}}^{\boldsymbol{b}_g}\,\delta\boldsymbol{b}_{g,i}\right) \\
\Delta\hat{\boldsymbol{v}}_{ij}(\boldsymbol{b}_{a,i}, \boldsymbol{b}_{g,i}) &\approx \Delta\tilde{\boldsymbol{v}}_{ij}(\bar{\boldsymbol{b}}_{a,i}, \bar{\boldsymbol{b}}_{g,i}) + \boldsymbol{J}_{\Delta\boldsymbol{v}}^{\boldsymbol{b}_a}\,\delta\boldsymbol{b}_{a,i} + \boldsymbol{J}_{\Delta\boldsymbol{v}}^{\boldsymbol{b}_g}\,\delta\boldsymbol{b}_{g,i} \\
\Delta\hat{\boldsymbol{p}}_{ij}(\boldsymbol{b}_{a,i}, \boldsymbol{b}_{g,i}) &\approx \Delta\tilde{\boldsymbol{p}}_{ij}(\bar{\boldsymbol{b}}_{a,i}, \bar{\boldsymbol{b}}_{g,i}) + \boldsymbol{J}_{\Delta\boldsymbol{p}}^{\boldsymbol{b}_a}\,\delta\boldsymbol{b}_{a,i} + \boldsymbol{J}_{\Delta\boldsymbol{p}}^{\boldsymbol{b}_g}\,\delta\boldsymbol{b}_{g,i}
\end{aligned}
$$

- **旋转雅可比的伴随展开形式**（利用 Day 02 右雅可比与 Day 03 伴随搬运）：
  $$\boldsymbol{J}_{\Delta\boldsymbol{R}}^{\boldsymbol{b}_g} = -\sum_{k=i}^{j-1}\Delta\boldsymbol{R}_{k+1,j}^T\,\mathbf{J}_r(\hat{\boldsymbol{\omega}}_k\Delta t)\Delta t, \qquad \hat{\boldsymbol{\omega}}_k = \tilde{\boldsymbol{\omega}}_k - \bar{\boldsymbol{b}}_{g,i}$$
- **依赖关系特征**：$\Delta\hat{\boldsymbol{R}}_{ij}$ 仅依赖 $\delta\boldsymbol{b}_{g,i}$；$\Delta\hat{\boldsymbol{v}}_{ij}$ 与 $\Delta\hat{\boldsymbol{p}}_{ij}$ **同时**依赖 $\delta\boldsymbol{b}_{a,i}$ 与 $\delta\boldsymbol{b}_{g,i}$。

> [!warning] 何时必须触发重积分（Re-propagation）？
> 一阶泰勒展开仅在零偏变化量 $\delta\boldsymbol{b}$ 足够小时准确。工程中（如 VINS-Mono）通常设定零偏变化阈值：平时小幅波动走一阶修正；一旦某轴零偏改变量超过阈值，则必须用新零偏重新积分该段缓存的原始 IMU 数据，并重新计算 $\boldsymbol{J}$ 和 $\Sigma$。

---

## 4. 误差状态、协方差与零偏雅可比同步递推

直接复用 Day 05 的 ESKF 误差方程模板（去掉重力项 $\delta\boldsymbol{g}$，并将 $\boldsymbol{R}$ 替换为 $\Delta\boldsymbol{R}_{i,k}$），定义 **15 维预积分误差状态**：

$$
\delta\boldsymbol{z}_{i,k} = \begin{bmatrix} \delta\boldsymbol{\alpha}_{i,k} & \delta\boldsymbol{\beta}_{i,k} & \delta\boldsymbol{\theta}_{i,k} & \delta\boldsymbol{b}_{a,k} & \delta\boldsymbol{b}_{g,k} \end{bmatrix}^T \in \mathbb{R}^{15}
$$

（$\boldsymbol{\alpha}, \boldsymbol{\beta}, \boldsymbol{\theta}$ 分别对应位置、速度、旋转预积分误差。）记 $\hat{\boldsymbol{a}}_k = \tilde{\boldsymbol{a}}_k - \bar{\boldsymbol{b}}_{a,i}$、$\hat{\boldsymbol{\omega}}_k = \tilde{\boldsymbol{\omega}}_k - \bar{\boldsymbol{b}}_{g,i}$，线性递推方程为：

$$
\delta\boldsymbol{z}_{i,k+1} = \boldsymbol{F}_k\,\delta\boldsymbol{z}_{i,k} + \boldsymbol{V}_k\,\boldsymbol{n}_k
$$

其中 $\boldsymbol{F}_k \in \mathbb{R}^{15\times 15}$ 为（$\Delta t$ 极小时 $\mathbf{J}_r(\hat{\boldsymbol{\omega}}_k\Delta t) \approx \boldsymbol{I}$）：

$$
\boldsymbol{F}_k = \begin{bmatrix}
\boldsymbol{I} & \boldsymbol{I}\Delta t & -\frac{1}{2}\Delta\boldsymbol{R}_{i,k}\hat{\boldsymbol{a}}_k^\wedge\Delta t^2 & -\frac{1}{2}\Delta\boldsymbol{R}_{i,k}\Delta t^2 & \boldsymbol{0} \\
\boldsymbol{0} & \boldsymbol{I} & -\Delta\boldsymbol{R}_{i,k}\hat{\boldsymbol{a}}_k^\wedge\Delta t & -\Delta\boldsymbol{R}_{i,k}\Delta t & \boldsymbol{0} \\
\boldsymbol{0} & \boldsymbol{0} & \text{Exp}(-\hat{\boldsymbol{\omega}}_k\Delta t) & \boldsymbol{0} & -\mathbf{J}_r(\hat{\boldsymbol{\omega}}_k\Delta t)\Delta t \\
\boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{I} & \boldsymbol{0} \\
\boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{I}
\end{bmatrix}
$$

### 一次前向循环同步更新两项核心矩阵

1. **预积分协方差矩阵 $\Sigma_{i,k}$**（提供因子信息矩阵 $\boldsymbol{\Omega}_{ij} = \Sigma_{ij}^{-1}$），初值 $\Sigma_{i,i} = \boldsymbol{0}_{15\times 15}$：
   $$\Sigma_{i,k+1} = \boldsymbol{F}_k \Sigma_{i,k} \boldsymbol{F}_k^T + \boldsymbol{V}_k \boldsymbol{Q} \boldsymbol{V}_k^T$$
   （$\boldsymbol{Q}$ 为加速度计/陀螺仪测量白噪声与零偏随机游走噪声的对角协方差矩阵。）
2. **零偏雅可比矩阵 $\boldsymbol{J}_{i,k}$**，初值 $\boldsymbol{J}_{i,i} = \boldsymbol{I}_{15\times 15}$：
   $$\boldsymbol{J}_{i,k+1} = \boldsymbol{F}_k \boldsymbol{J}_{i,k}$$
   递推至 $k = j$ 时，直接从 $\boldsymbol{J}_{i,j}$ 提取对应 $3\times 3$ 子块，即得 $\boldsymbol{J}_{\Delta\boldsymbol{p}}^{\boldsymbol{b}_a}, \boldsymbol{J}_{\Delta\boldsymbol{p}}^{\boldsymbol{b}_g}, \boldsymbol{J}_{\Delta\boldsymbol{v}}^{\boldsymbol{b}_a}, \boldsymbol{J}_{\Delta\boldsymbol{v}}^{\boldsymbol{b}_g}, \boldsymbol{J}_{\Delta\boldsymbol{R}}^{\boldsymbol{b}_g}$。

---

## 5. 塞进因子图：15 维 IMU 预积分残差与 ESKF 对比

### 5.1 完整 15 维预积分因子残差

用待估状态计算出的相对量减去零偏修正后的预积分测量值，并拼接两帧零偏随机游走约束：

$$
\boldsymbol{r}_{\mathcal{I}_{ij}} = \begin{bmatrix}
\boldsymbol{r}_{\Delta\boldsymbol{p}_{ij}} \\
\boldsymbol{r}_{\Delta\boldsymbol{v}_{ij}} \\
\boldsymbol{r}_{\Delta\boldsymbol{R}_{ij}} \\
\boldsymbol{r}_{\boldsymbol{b}_{a,ij}} \\
\boldsymbol{r}_{\boldsymbol{b}_{g,ij}}
\end{bmatrix} = \begin{bmatrix}
\boldsymbol{R}_i^T\!\left(\boldsymbol{p}_j - \boldsymbol{p}_i - \boldsymbol{v}_i\Delta t_{ij} - \frac{1}{2}\boldsymbol{g}\Delta t_{ij}^2\right) - \Delta\hat{\boldsymbol{p}}_{ij} \\
\boldsymbol{R}_i^T\!\left(\boldsymbol{v}_j - \boldsymbol{v}_i - \boldsymbol{g}\Delta t_{ij}\right) - \Delta\hat{\boldsymbol{v}}_{ij} \\
\log\!\left(\Delta\hat{\boldsymbol{R}}_{ij}^T\,\boldsymbol{R}_i^T\,\boldsymbol{R}_j\right) \\
\boldsymbol{b}_{a,j} - \boldsymbol{b}_{a,i} \\
\boldsymbol{b}_{g,j} - \boldsymbol{b}_{g,i}
\end{bmatrix} \in \mathbb{R}^{15}
$$

套入 Day 10 的非线性最小二乘目标函数，该因子贡献的代价项为：

$$
\boldsymbol{r}_{\mathcal{I}_{ij}}^T\,\Sigma_{ij}^{-1}\,\boldsymbol{r}_{\mathcal{I}_{ij}}
$$

### 5.2 横向对比：ESKF vs IMU 预积分

| 维度 | ESKF / IEKF（如 FAST-LIO） | IMU 预积分 + 因子图（如 VINS-Mono / LIO-SAM） |
| :--- | :--- | :--- |
| **后端架构** | 递归滤波（仅维护当前帧状态） | 非线性图优化 / 滑动窗口（保留多帧联合优化） |
| **IMU 角色** | 前向预测步 + 反向点云去畸变 | 两关键帧之间的**二元约束因子**（15 维残差） |
| **迭代状态修改** | 更新后重置清零，不回改历史帧 | 通过**坐标系解耦 + 零偏一阶雅可比修正**避免重复积分 |
| **重力向量 $\boldsymbol{g}$** | 放入 18 维状态量中实时估计 | 通常初始化时对齐至世界系 Z 轴并固定，约束中直接传入 |

---

## 6. 本日验收自测与解析

> [!question]- Q1：紧耦合因子图优化中，为什么不直接用世界系下的普通 IMU 积分作为约束，而要左乘 $\boldsymbol{R}_i^T$ 做预积分？
> 在世界系普通积分中，速度和位置的积分内部处处乘着 $\boldsymbol{R}_t$（依赖起点姿态 $\boldsymbol{R}_i$）。图优化每次迭代都会微调历史帧位姿 $\boldsymbol{R}_i$，若采用普通积分，每迭代一次就必须将两关键帧间几十上百帧 IMU 读数全部从头重积分，算力开销无法承受。左乘 $\boldsymbol{R}_i^T$ 将积分切换至第 $i$ 帧局部机身系后，预积分量 $(\Delta\boldsymbol{R}_{ij}, \Delta\boldsymbol{v}_{ij}, \Delta\boldsymbol{p}_{ij})$ 仅依赖原始 IMU 读数与零偏，与起点位姿及重力彻底解耦，避免重复积分。

> [!question]- Q2：零偏一阶泰勒修正中，为什么 $\Delta\hat{\boldsymbol{R}}_{ij}$ 只依赖 $\delta\boldsymbol{b}_{g,i}$，而 $\Delta\hat{\boldsymbol{v}}_{ij}$ 和 $\Delta\hat{\boldsymbol{p}}_{ij}$ 同时依赖 $\delta\boldsymbol{b}_{a,i}$ 和 $\delta\boldsymbol{b}_{g,i}$？
> 旋转预积分 $\Delta\boldsymbol{R}_{ij}$ 仅对陀螺仪角速度 $(\tilde{\boldsymbol{\omega}}_k - \boldsymbol{b}_{g,i})$ 进行积分，与加速度计及其零偏完全无关；而速度和位置预积分对旋转后的加速度 $\Delta\boldsymbol{R}_{it}(\tilde{\boldsymbol{a}}_t - \boldsymbol{b}_{a,i})$ 进行积分，既直接受到加速度计零偏 $\delta\boldsymbol{b}_{a,i}$ 的影响，也会因为陀螺仪零偏 $\delta\boldsymbol{b}_{g,i}$ 改变了中间姿态 $\Delta\boldsymbol{R}_{it}$ 而使加速度投影方向发生偏转。

> [!question]- Q3：如果优化器在某一轮大幅修改了陀螺仪零偏 $\boldsymbol{b}_{g,i}$，继续只用一阶泰勒展开修正预积分还靠谱吗？工程上如何处理？
> 不靠谱。一阶泰勒近似仅在 $\delta\boldsymbol{b}_{g,i}$ 足够小时成立；若零偏跳变幅度过大，忽略的高阶项和旋转/加速度耦合误差会迅速放大，导致预积分失真。工程中（如 VINS-Mono）会预设零偏变化阈值：小改动直接套用一阶雅可比修正；一旦改动量超过阈值，立即触发**重积分（Re-propagation）**，用最新零偏重新积分缓存的原始 IMU 数据并更新 $\boldsymbol{J}$ 与 $\Sigma$。
