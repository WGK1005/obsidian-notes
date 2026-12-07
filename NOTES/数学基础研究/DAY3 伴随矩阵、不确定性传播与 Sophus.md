---
title: SLAM 理论基础 Day 03 - 伴随矩阵、不确定性传播与 Sophus
date: 2026-12-02
tags:
  - SLAM
  - 李群李代数
  - 伴随表示
  - 不确定性传播
  - Sophus
status: completed
prev: "[[DAY2 BCH 近似、左右雅可比与扰动求导]]"
next: "[[DAY4 - IMU 误差模型与 ESKF 连续时间状态方程]]"
---

> [!abstract] 本日核心目标
> 1. 理解**伴随矩阵 $\text{Ad}_{\boldsymbol{T}}$** 的作用：合法地将微小扰动在矩阵左右两侧自由搬运。
> 2. 掌握 $SO(3)$ 与 $SE(3)$ 伴随矩阵的表达式及杠杆耦合项 $\boldsymbol{t}^\wedge\boldsymbol{R}$ 的物理含义。
> 3. 掌握流形上的高斯分布定义，独立推导**复合位姿的不确定性（协方差）传播公式**。
> 4. 熟悉 C++ **Sophus** 库的常用核心接口及新旧版本差异。

---

## 1. 伴随表示（Adjoint）：扰动的左右搬运工

### 1.1 核心定义与左右切换公式

由于矩阵乘法不满足交换律，$\boldsymbol{T}\exp(\boldsymbol{\xi}^\wedge) \neq \exp(\boldsymbol{\xi}^\wedge)\boldsymbol{T}$。伴随矩阵 $\text{Ad}_{\boldsymbol{T}}$ 用于把扰动从 $\boldsymbol{T}$ 的一侧等价搬运到另一侧：

$$
\boldsymbol{T} \cdot \exp(\boldsymbol{\xi}^\wedge) \cdot \boldsymbol{T}^{-1} = \exp\!\left((\text{Ad}_{\boldsymbol{T}} \cdot \boldsymbol{\xi})^\wedge\right)
$$

两边右乘 $\boldsymbol{T}$，得到推导中最常用的**左右扰动切换公式**：

$$
\boxed{\underbrace{\boldsymbol{T} \cdot \exp(\boldsymbol{\xi}^\wedge)}_{\text{右扰动}} = \underbrace{\exp\!\left((\text{Ad}_{\boldsymbol{T}} \cdot \boldsymbol{\xi})^\wedge\right) \cdot \boldsymbol{T}}_{\text{左扰动（扰动量变为 }\text{Ad}_{\boldsymbol{T}}\boldsymbol{\xi}\text{）}}}
$$

- **物理直觉**：在局部坐标系下迈出一小步（右扰动 $\boldsymbol{\xi}$），等价于在世界坐标系下迈出经过 $\text{Ad}_{\boldsymbol{T}}$ 变换后的对应一步（左扰动 $\text{Ad}_{\boldsymbol{T}}\boldsymbol{\xi}$）。

### 1.2 $SO(3)$ 的伴随矩阵

对于纯旋转 $\boldsymbol{R} \in SO(3)$，伴随矩阵就是 $\boldsymbol{R}$ 本身：

$$
\text{Ad}_{\boldsymbol{R}} = \boldsymbol{R} \quad \Longleftrightarrow \quad \boldsymbol{R} \cdot \exp(\boldsymbol{\phi}^\wedge) \cdot \boldsymbol{R}^T = \exp\!\left((\boldsymbol{R}\boldsymbol{\phi})^\wedge\right)
$$

> [!tip] 衔接 Day 04（ESKF 推导必用性质）
> 由反对称矩阵性质 $\boldsymbol{R}\boldsymbol{\phi}^\wedge\boldsymbol{R}^T = (\boldsymbol{R}\boldsymbol{\phi})^\wedge$，两边右乘 $\boldsymbol{R}$ 可得：
> $$\boldsymbol{\phi}^\wedge \boldsymbol{R} = \boldsymbol{R}(\boldsymbol{R}^T\boldsymbol{\phi})^\wedge$$
> 明天推导 ESKF 旋转误差方程 $\delta\dot{\boldsymbol{\theta}}$ 时，需用此式将 $\text{Exp}(\delta\boldsymbol{\theta})$ 移到最左侧消去。

### 1.3 $SE(3)$ 的伴随矩阵

设李代数 $\boldsymbol{\xi} = \begin{bmatrix} \boldsymbol{\rho} \\ \boldsymbol{\phi} \end{bmatrix} \in \mathbb{R}^6$（前三维平移、后三维旋转），变换矩阵 $\boldsymbol{T} = \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \\ \boldsymbol{0}^T & 1 \end{bmatrix} \in SE(3)$，其 $6\times 6$ 伴随矩阵为：

$$
\boxed{\text{Ad}_{\boldsymbol{T}} = \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t}^\wedge \boldsymbol{R} \\ \boldsymbol{0}_{3\times 3} & \boldsymbol{R} \end{bmatrix} \in \mathbb{R}^{6\times 6}}
$$

作用在李代数上展开：

$$
\text{Ad}_{\boldsymbol{T}} \begin{bmatrix} \boldsymbol{\rho} \\ \boldsymbol{\phi} \end{bmatrix} = \begin{bmatrix} \boldsymbol{R}\boldsymbol{\rho} + \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{\phi} \\ \boldsymbol{R}\boldsymbol{\phi} \end{bmatrix}
$$

- **旋转分量 $\boldsymbol{R}\boldsymbol{\phi}$**：仅对旋转轴进行旋转。
- **平移分量 $\boldsymbol{R}\boldsymbol{\rho} + \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{\phi}$**：除平移向量本身被旋转外，还包含**杠杆耦合项 $\boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{\phi}$**（旋转经力臂 $\boldsymbol{t}$ 放大后产生额外的平移分量）。

---

## 2. 流形上的高斯分布与协方差转换

由于李群对加法不封闭，无法直接写 $\boldsymbol{X} \sim \mathcal{N}(\bar{\boldsymbol{X}}, \Sigma)$，必须在平直的切空间（李代数）上定义零均值高斯扰动，再通过指数映射投射回李群：

- **右扰动模型（SLAM 主流）**：
  $$\boldsymbol{X} = \bar{\boldsymbol{X}} \cdot \text{Exp}(\boldsymbol{\epsilon}), \qquad \boldsymbol{\epsilon} \sim \mathcal{N}(\boldsymbol{0}, \Sigma_{\text{right}})$$
- **左扰动模型**：
  $$\boldsymbol{X} = \text{Exp}(\boldsymbol{\epsilon}') \cdot \bar{\boldsymbol{X}}, \qquad \boldsymbol{\epsilon}' \sim \mathcal{N}(\boldsymbol{0}, \Sigma_{\text{left}})$$

由伴随切换关系 $\boldsymbol{\epsilon}' = \text{Ad}_{\bar{\boldsymbol{X}}}\boldsymbol{\epsilon}$，可得左右扰动协方差的换算公式：

$$
\boxed{\Sigma_{\text{left}} = \text{Ad}_{\bar{\boldsymbol{X}}} \cdot \Sigma_{\text{right}} \cdot \text{Ad}_{\bar{\boldsymbol{X}}}^T}
$$

> [!warning] 工程避坑：多传感器融合前必须统一协方差定义侧
> 不同传感器或算法模块输出的协方差可能定义在不同侧（左/右扰动）或不同参考系下，直接相加会导致物理意义错乱，必须先用伴随矩阵 $\text{Ad}$ 统一到同一侧。

---

## 3. 复合位姿的不确定性传播

已知两段带独立噪声的位姿 $\boldsymbol{X}_1 = \bar{\boldsymbol{X}}_1 \text{Exp}(\boldsymbol{\epsilon}_1)$（$\Sigma_1$）和 $\boldsymbol{X}_2 = \bar{\boldsymbol{X}}_2 \text{Exp}(\boldsymbol{\epsilon}_2)$（$\Sigma_2$），求复合位姿 $\boldsymbol{Y} = \boldsymbol{X}_1 \boldsymbol{X}_2 = \bar{\boldsymbol{Y}}\text{Exp}(\boldsymbol{\epsilon}_Y)$ 的协方差 $\Sigma_Y$：

1. **展开乘积**：
   $$\boldsymbol{Y} = \bar{\boldsymbol{X}}_1 \text{Exp}(\boldsymbol{\epsilon}_1) \cdot \bar{\boldsymbol{X}}_2 \text{Exp}(\boldsymbol{\epsilon}_2)$$
2. **用伴随将 $\text{Exp}(\boldsymbol{\epsilon}_1)$ 搬过 $\bar{\boldsymbol{X}}_2$**（利用 $\text{Exp}(\boldsymbol{\epsilon}_1)\bar{\boldsymbol{X}}_2 = \bar{\boldsymbol{X}}_2\text{Exp}(\text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}}\boldsymbol{\epsilon}_1)$）：
   $$\boldsymbol{Y} = \bar{\boldsymbol{X}}_1 \bar{\boldsymbol{X}}_2 \cdot \text{Exp}\!\left(\text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}}\boldsymbol{\epsilon}_1\right) \cdot \text{Exp}(\boldsymbol{\epsilon}_2)$$
3. **一阶 BCH 合并两个小扰动**（忽略二阶交叉项）：
   $$\boldsymbol{Y} \approx \underbrace{\bar{\boldsymbol{X}}_1 \bar{\boldsymbol{X}}_2}_{\bar{\boldsymbol{Y}}} \cdot \text{Exp}\!\left(\underbrace{\text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}}\boldsymbol{\epsilon}_1 + \boldsymbol{\epsilon}_2}_{\boldsymbol{\epsilon}_Y}\right)$$
4. **计算线性组合协方差**（$\boldsymbol{\epsilon}_1, \boldsymbol{\epsilon}_2$ 独立）：
   $$\boxed{\Sigma_Y = \text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}} \Sigma_1 \text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}}^T + \Sigma_2}$$

- **物理直觉**：$\Sigma_1$ 定义在帧 1 坐标系，不能直接与定义在帧 2 的 $\Sigma_2$ 相加；$\text{Ad}_{\bar{\boldsymbol{X}}_2^{-1}}$ 负责将 $\Sigma_1$ 搬运并折算到帧 2 坐标系下，再叠加 $\Sigma_2$。

---

## 4. 工程落地：Sophus 库速查

- **旧版非模板 Sophus**（如 `a621ff`，常见于 ROS 1 老工程）：头文件 `"sophus/so3.h"`，类型 `Sophus::SO3` / `Sophus::SE3`。
- **新版模板 Sophus**（如 `1.22.10`，ROS 2 常用）：头文件 `"sophus/so3.hpp"` / `"sophus/se3.hpp"`，类型 `Sophus::SO3d` / `Sophus::SE3d`。

```cpp
#include <sophus/se3.hpp>

// 1. 构造 SE(3)
Sophus::SE3d T(R, t);

// 2. 对数映射：SE(3) -> 6维李代数 se(3)
Eigen::Matrix<double, 6, 1> xi = T.log();

// 3. 指数映射：6维李代数 -> SE(3)
Sophus::SE3d T_from_xi = Sophus::SE3d::exp(xi);

// 4. 右扰动迭代更新
Sophus::SE3d T_updated = T * Sophus::SE3d::exp(delta_xi);

// 5. 直接获取 6x6 伴随矩阵 Ad_T
Eigen::Matrix<double, 6, 6> Ad_T = T.Adj();