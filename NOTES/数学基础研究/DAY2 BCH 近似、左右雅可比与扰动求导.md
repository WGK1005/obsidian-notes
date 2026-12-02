---
title: SLAM 理论基础 Day 02 - BCH 近似、左右雅可比与扰动求导
date: 2026-12-02
tags:
  - SLAM
  - 李群李代数
  - BCH
  - 扰动模型
status: completed
prev: "[[SLAM_Day01_刚体运动与李群入门]]"
next: "[[SLAM_Day03_伴随矩阵与不确定性传播]]"
---

> [!abstract] 本日核心目标
> 1. 理解矩阵指数不可直接相加的原因，掌握 **BCH 一阶线性近似**。
> 2. 掌握 $SO(3)$ **右雅可比 $\mathbf{J}_r$**、**左雅可比 $\mathbf{J}_l$** 的物理意义、闭合公式与转换关系。
> 3. 掌握**扰动模型**求导（工程主流），明确何时必须用到 $\mathbf{J}_r$。
> 4. 掌握小角度 $0/0$ 奇异的泰勒展开工程处理与 Eigen 实现。

---

## 1. BCH 公式与一阶线性近似

### 1.1 为什么 $e^{\boldsymbol{A}}e^{\boldsymbol{B}} \neq e^{\boldsymbol{A}+\boldsymbol{B}}$？

矩阵乘法不满足交换律（$\boldsymbol{A}\boldsymbol{B} \neq \boldsymbol{B}\boldsymbol{A}$），因此李群上的乘法并不等于李代数上的直接加法：

$$
\exp(\boldsymbol{\phi}_1^\wedge)\exp(\boldsymbol{\phi}_2^\wedge) \neq \exp((\boldsymbol{\phi}_1 + \boldsymbol{\phi}_2)^\wedge)
$$

**Baker-Campbell-Hausdorff (BCH) 公式**给出了精确展开：

$$
\ln\!\left(\exp(\boldsymbol{\phi}_1^\wedge)\exp(\boldsymbol{\phi}_2^\wedge)\right)^\vee = \boldsymbol{\phi}_1 + \boldsymbol{\phi}_2 + \frac{1}{2}[\boldsymbol{\phi}_1, \boldsymbol{\phi}_2] + \frac{1}{12}\big([\boldsymbol{\phi}_1, [\boldsymbol{\phi}_1, \boldsymbol{\phi}_2]] + [\boldsymbol{\phi}_2, [\boldsymbol{\phi}_2, \boldsymbol{\phi}_1]]\big) + \cdots
$$

- 在 $\mathfrak{so}(3)$ 中，李括号即向量叉乘：$[\boldsymbol{\phi}_1, \boldsymbol{\phi}_2] = \boldsymbol{\phi}_1 \times \boldsymbol{\phi}_2 = \boldsymbol{\phi}_1^\wedge \boldsymbol{\phi}_2$。
- **几何直觉**：若两次旋转绕同一轴（$\boldsymbol{\phi}_1 \parallel \boldsymbol{\phi}_2$），叉乘为 $\boldsymbol{0}$，高阶项全部消失，退化为直接相加；只要转轴不平行，余项即刻出现。

### 1.2 一阶线性近似（SLAM 优化核心）

在 SLAM 迭代优化中，通常是一个**大旋转 $\boldsymbol{\phi}$** 叠加一个**微小扰动 $\delta\boldsymbol{\phi}$**。忽略 $\delta\boldsymbol{\phi}$ 的二阶及以上小量，将只含 $\boldsymbol{\phi}$ 的系数矩阵打包记为 $\mathbf{J}_r^{-1}(\boldsymbol{\phi})$ 和 $\mathbf{J}_l^{-1}(\boldsymbol{\phi})$：

$$
\begin{cases}
\ln\!\left(\exp(\boldsymbol{\phi}^\wedge)\exp(\delta\boldsymbol{\phi}^\wedge)\right)^\vee \approx \boldsymbol{\phi} + \mathbf{J}_r^{-1}(\boldsymbol{\phi})\,\delta\boldsymbol{\phi} & \text{（右乘小扰动）} \\[0.6em]
\ln\!\left(\exp(\delta\boldsymbol{\phi}^\wedge)\exp(\boldsymbol{\phi}^\wedge)\right)^\vee \approx \boldsymbol{\phi} + \mathbf{J}_l^{-1}(\boldsymbol{\phi})\,\delta\boldsymbol{\phi} & \text{（左乘小扰动）}
\end{cases}
$$

反向写法（将李代数里的微小加法拆成李群乘法）：

$$
\begin{cases}
\exp\!\left((\boldsymbol{\phi} + \delta\boldsymbol{\phi})^\wedge\right) \approx \exp(\boldsymbol{\phi}^\wedge)\exp\!\left((\mathbf{J}_r(\boldsymbol{\phi})\,\delta\boldsymbol{\phi})^\wedge\right) & \text{（右雅可比定义）} \\[0.6em]
\exp\!\left((\boldsymbol{\phi} + \delta\boldsymbol{\phi})^\wedge\right) \approx \exp\!\left((\mathbf{J}_l(\boldsymbol{\phi})\,\delta\boldsymbol{\phi})^\wedge\right)\exp(\boldsymbol{\phi}^\wedge) & \text{（左雅可比定义）}
\end{cases}
$$

---

## 2. 右雅可比 $\mathbf{J}_r$ 与左雅可比 $\mathbf{J}_l$

### 2.1 物理直觉

$\mathbf{J}_r(\boldsymbol{\phi})$ 是非线性指数映射 $\exp: \mathfrak{so}(3) \to SO(3)$ 在 $\boldsymbol{\phi}$ 处的局部线性修正矩阵：
- 在原点 $\boldsymbol{\phi} = \boldsymbol{0}$ 处，流形尚未弯曲，$\mathbf{J}_r(\boldsymbol{0}) = \boldsymbol{I}$。
- 旋转角 $\theta = \|\boldsymbol{\phi}\|$ 越大，弯曲越明显，$\mathbf{J}_r$ 偏离单位阵越远。

### 2.2 闭合公式与推导要点

从级数定义出发：

$$
\mathbf{J}_r(\boldsymbol{\phi}) = \sum_{n=0}^{\infty} \frac{(-1)^n}{(n+1)!}(\boldsymbol{\phi}^\wedge)^n = \boldsymbol{I} - \frac{1}{2!}\boldsymbol{\phi}^\wedge + \frac{1}{3!}(\boldsymbol{\phi}^\wedge)^2 - \frac{1}{4!}(\boldsymbol{\phi}^\wedge)^3 + \cdots
$$

利用反对称矩阵循环降次性质 $(\boldsymbol{\phi}^\wedge)^3 = -\theta^2 \boldsymbol{\phi}^\wedge$（$\theta = \|\boldsymbol{\phi}\|$），按奇偶项分组凑出 $\sin\theta$ 与 $\cos\theta$ 级数，得**闭合形式**：

$$
\boxed{\mathbf{J}_r(\boldsymbol{\phi}) = \boldsymbol{I} - \frac{1 - \cos\theta}{\theta^2}\boldsymbol{\phi}^\wedge + \frac{\theta - \sin\theta}{\theta^3}(\boldsymbol{\phi}^\wedge)^2}
$$

对应的**右雅可比逆**：

$$
\boxed{\mathbf{J}_r^{-1}(\boldsymbol{\phi}) = \boldsymbol{I} + \frac{1}{2}\boldsymbol{\phi}^\wedge + \left(\frac{1}{\theta^2} - \frac{1 + \cos\theta}{2\theta\sin\theta}\right)(\boldsymbol{\phi}^\wedge)^2}
$$

### 2.3 左右雅可比的 3 条常用恒等式

1. **符号互换**：$\mathbf{J}_l(\boldsymbol{\phi}) = \mathbf{J}_r(-\boldsymbol{\phi}) = \boldsymbol{I} + \frac{1 - \cos\theta}{\theta^2}\boldsymbol{\phi}^\wedge + \frac{\theta - \sin\theta}{\theta^3}(\boldsymbol{\phi}^\wedge)^2$（仅中间 $\boldsymbol{\phi}^\wedge$ 项变号）
2. **与旋转矩阵关系**：$\mathbf{J}_l(\boldsymbol{\phi}) = \boldsymbol{R}\,\mathbf{J}_r(\boldsymbol{\phi})$，其中 $\boldsymbol{R} = \exp(\boldsymbol{\phi}^\wedge)$
3. **转置关系**：$\mathbf{J}_l(\boldsymbol{\phi}) = \mathbf{J}_r(\boldsymbol{\phi})^T$

> [!info] 衔接 Day 01 的 $\mathfrak{se}(3)$
> 在 $SE(3)$ 指数映射 $\exp(\boldsymbol{\xi}^\wedge) = \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \\ \boldsymbol{0}^T & 1 \end{bmatrix}$ 中，平移向量 $\boldsymbol{t}$ 与李代数前三维 $\boldsymbol{\rho}$ 的精确关系即为 $\boldsymbol{t} = \mathbf{J}_l(\boldsymbol{\phi})\,\boldsymbol{\rho}$。

---

## 3. 李代数求导 vs 扰动模型

以求解旋转后的点 $\boldsymbol{R}\boldsymbol{p}$ 对旋转的导数为例：

| 求导方式         | 增量形式                                                                     | 最终导数                                                                     | 特点                                                      |
| :----------- | :----------------------------------------------------------------------- | :----------------------------------------------------------------------- | :------------------------------------------------------ |
| **直接对李代数求导** | $\exp((\boldsymbol{\phi}+\delta\boldsymbol{\phi})^\wedge)\boldsymbol{p}$ | $-(\boldsymbol{R}\boldsymbol{p})^\wedge \mathbf{J}_l(\boldsymbol{\phi})$ | 拖着 $\mathbf{J}_l$，计算繁琐                                  |
| **左扰动模型**    | $\exp(\delta\boldsymbol{\phi}^\wedge)\boldsymbol{R}\boldsymbol{p}$       | $-(\boldsymbol{R}\boldsymbol{p})^\wedge$                                 | 省去 $\mathbf{J}_l$，形式简洁                                  |
| **右扰动模型**    | $\boldsymbol{R}\exp(\delta\boldsymbol{\phi}^\wedge)\boldsymbol{p}$       | $-\boldsymbol{R}\boldsymbol{p}^\wedge$                                   | **SLAM 社区主流**（ORB-SLAM3 / GTSAM / VINS-Mono / FAST-LIO） |

> [!tip] 什么时候绕不开 $\mathbf{J}_r$？
> 对 $\boldsymbol{R}\boldsymbol{p}$ 用扰动模型可以避开 $\mathbf{J}_r$；但只要遇到**对数映射内部残差求导**（如位姿图相对位姿误差 $\boldsymbol{e} = \ln(\Delta\boldsymbol{R}^T\boldsymbol{R}_1^T\boldsymbol{R}_2)^\vee$ 或 IMU 预积分对陀螺仪零偏求导），就必须用到 $\mathbf{J}_r$ 和 $\mathbf{J}_r^{-1}$。
> 为什么都是右扰动？
> 因为主要是左世界右自身，imu等传感器天然是右耦合，并且这样可以将所有的误差都收至自身
> 



---

## 4. 工程避坑：小角度奇异与 Eigen 实现

> [!danger] 编程陷阱：$\theta \approx 0$ 时闭合公式触发 $0/0$ 导致 NaN
> 当机器人静止或匀速直线运动时，$\|\boldsymbol{\phi}\| \to 0$，闭合公式分母中的 $\theta^2, \theta^3, \theta\sin\theta$ 趋近于 0，浮点计算会直接产生 `NaN`/`Inf`。
>
> **正确做法**：设置阈值 $\epsilon = 10^{-8}$，当 $\theta < \epsilon$ 时切回泰勒展开前两项：
> - $\mathbf{J}_r(\boldsymbol{\phi}) \approx \boldsymbol{I} - \frac{1}{2}\boldsymbol{\phi}^\wedge + \frac{1}{6}(\boldsymbol{\phi}^\wedge)^2$
> - $\mathbf{J}_r^{-1}(\boldsymbol{\phi}) \approx \boldsymbol{I} + \frac{1}{2}\boldsymbol{\phi}^\wedge + \frac{1}{12}(\boldsymbol{\phi}^\wedge)^2$

```cpp
#include <Eigen/Core>
#include <cmath>

Eigen::Matrix3d hat(const Eigen::Vector3d& v) {
    Eigen::Matrix3d m;
    m <<     0, -v.z(),  v.y(),
         v.z(),      0, -v.x(),
        -v.y(),  v.x(),      0;
    return m;
}

Eigen::Matrix3d rightJacobian(const Eigen::Vector3d& phi) {
    double theta = phi.norm();
    Eigen::Matrix3d phi_hat = hat(phi);
    Eigen::Matrix3d phi_hat2 = phi_hat * phi_hat;

    if (theta < 1e-8) {
        return Eigen::Matrix3d::Identity() - 0.5 * phi_hat + (1.0 / 6.0) * phi_hat2;
    }
    double c1 = (1.0 - std::cos(theta)) / (theta * theta);
    double c2 = (theta - std::sin(theta)) / (theta * theta * theta);
    return Eigen::Matrix3d::Identity() - c1 * phi_hat + c2 * phi_hat2;
}

Eigen::Matrix3d rightJacobianInverse(const Eigen::Vector3d& phi) {
    double theta = phi.norm();
    Eigen::Matrix3d phi_hat = hat(phi);
    Eigen::Matrix3d phi_hat2 = phi_hat * phi_hat;

    if (theta < 1e-8) {
        return Eigen::Matrix3d::Identity() + 0.5 * phi_hat + (1.0 / 12.0) * phi_hat2;
    }
    double c2 = 1.0 / (theta * theta) - (1.0 + std::cos(theta)) / (2.0 * theta * std::sin(theta));
    return Eigen::Matrix3d::Identity() + 0.5 * phi_hat + c2 * phi_hat2;
}
