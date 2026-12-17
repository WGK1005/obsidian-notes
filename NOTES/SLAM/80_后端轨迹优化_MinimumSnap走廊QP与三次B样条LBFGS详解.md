---
title: 80_后端轨迹优化_MinimumSnap走廊QP与三次B样条LBFGS详解
tags:
  - 轨迹优化
  - MinimumSnap
  - 微分平坦
  - 安全飞行走廊
  - 时间归一化
  - B样条优化
  - L-BFGS
  - my_nav
  - SCU-TDT
created: 2026-12-17
aliases:
  - 后端轨迹优化
  - MinimumSnap与B样条详解
---

> [!abstract] 本章定位与双路线对照
> 第 70 章前端输出的折线拐点处航向与加速度导数不连续（曲率无穷大），直接跟踪必然引起电机打滑或足式步态冲击。
> 本章聚焦规划流水线的**第二层——连续轨迹优化后端**，完整覆盖工程体系中的两条核心优化范式：
> 1. **2D 高速平面路线（`SCU-TDT-V1`）**：基于**微分平坦性**的 **Minimum Snap / Jerk 分段多项式二次规划（QP）**，结合方形安全飞行走廊（`SfcSquare`）、无量纲时间归一化（$\tau = t/T_k$）、零空间闭式求解与碰撞交替迭代；
> 2. **2.5D 足式地形路线（`my_nav`）**：基于局部支撑性极佳的**均匀三次 B 样条 + 五项解析梯度 L-BFGS 无约束优化**，同步融合 ESDF 避障推力、曲率上限约束与 2.5D 地形可通行梯度。
>
> 关联总纲：[[00_SLAM全栈学习路径与建图项目总览]] · 上一章：[[70_前端搜索工程_势场地形A星_防切台阶LOS与DP路径化简详解]] · 下一章：[[90_局部控制与脱困_SCURM梯度脱困_纯跟踪与MPPI随机最优控制详解]]

---

## 一、路线选型对比：硬走廊 QP vs 梯度软代价 B 样条

| 维度 | `Minimum Snap + SfcSquare`（2D 轮式） | `均匀三次 B 样条 + L-BFGS`（2.5D 足式） |
| :--- | :--- | :--- |
| **数学载体** | 分段 5 次/7 次幂基多项式 + 显式连续性等式约束 | 均匀三次 B 样条（天然满足 $C^2$ 连续，无需等式拼接） |
| **避障方式** | 四向膨胀方形走廊 **硬不等式约束** $\mathbf{low} \le \mathbf{A}\mathbf{x} \le \mathbf{up}$ | 基于 `Signed ESDF` 解析梯度的 **软惩罚梯度推离** |
| **对 2.5D 地形支持** | 仅支持二值占据走廊，无法在走廊内顺应坡度/台阶梯度滑移 | 直接引入 `getTraversabilityWithGrad()`，平滑拉向低代价地面 |
| **求解器与耗时** | OSQP (ADMM) / `FullPivLU` 零空间闭式解（$1\sim 15\text{ ms}$） | 纯头文件 `lbfgs` 拟牛顿法（$2\sim 10\text{ ms}$） |
| **核心适配场景** | 2D 平地竞速，强调固定时间分配下时间导数（Jerk/Snap）极小 | 复杂三维地形，后续交由 20Hz MPPI 进行局部动力学修正 |

---

## 二、2D 范式：微分平坦性与 Minimum Snap / Jerk 走廊 QP

### 2.1 微分平坦性与变分法 $2n-1$ 定理

若系统所有状态量与输入量都能写成少数**平坦输出变量** $(x(t), y(t))$ 及其有限阶导数的代数函数，则只需优化平坦输出的平滑轨迹即可满足动力学可行性。最小化第 $n$ 阶导数能量积分 $\int (p^{(n)}(t))^2 dt$ 时，由欧拉-拉格朗日方程可严格证明：最优极值函数必然是**最高 $2n-1$ 次多项式**（Minimum Jerk 对应 $n=3 \implies 5$ 次多项式、6 个系数；Minimum Snap 对应 $n=4 \implies 7$ 次多项式、8 个系数）。

在 [`scu_recovery_tracker.hpp:91-92`](file:///home/wgk/decision_planning/SCU-TDT-V1/include/scu_tdt_v1/scu_recovery_tracker.hpp#L91-L92) 中设置 `setOrder(6)` 与 `setMaxDx(3)`，针对地面机器人最稳健的 **Minimum Jerk（5 次多项式）** 建模。

### 2.2 QP 标准型与海森矩阵 $\mathbf{Q}$ 积分推导

标准二次规划形式（$X, Y$ 轴可复用同一 $\mathbf{Q}, \mathbf{A}$ 分开求解）：
$$\min_{\mathbf{x}} \frac{1}{2} \mathbf{x}^T \mathbf{Q} \mathbf{x} \quad \text{s.t.} \quad \mathbf{low} \le \mathbf{A}\mathbf{x} \le \mathbf{up}$$
对第 $k$ 段多项式 $p_k(t) = \sum_{i=0}^{N-1} a_i t^i$ 求 $r$ 阶导得 $p_k^{(r)}(t) = \sum_{i=r}^{N-1} A_i^r a_i t^{i-r}$（其中下降阶乘 $A_i^r = \frac{i!}{(i-r)!}$），代入能量积分得 $\mathbf{Q}_k$ 解析元素（[`minimumSnap.cpp:346-347`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/MinimumSnapOsqp/minimumSnap.cpp#L346-L347)）：
$$\mathbf{subQ}(i, l) = A_i^r A_l^r \cdot \frac{T_k^{i + l - 2r + 1}}{i + l - 2r + 1} \quad (i, l \ge r)$$

> [!example] 手算核验示例
> 取 $N=6, r=3, T_k = 0.5\text{ s}$，计算 $\mathbf{subQ}(4, 5)$：
> $A_4^3 = 24,\; A_5^3 = 60$，幂次 $4+5-6+1 = 4 \implies 24 \times 60 \times \frac{0.5^4}{4} = 1440 \times 0.015625 = 22.5$。

约束矩阵 $\mathbf{A}$ 垂直拼接起点位置/速度、途经点位置/走廊界限、终点状态以及段间 $0 \sim r-1$ 阶导数连续等式 $p_k^{(j)}(T_k) - p_{k+1}^{(j)}(0) = 0$。

### 2.3 三大工业改良：方形安全走廊、时间归一化与零空间求解

1. **方形安全走廊（[`SfcSquare`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/MinimumSnapOsqp/sfcSquare.cpp#L144-L234)）**：
   以每个中间控制点为种子，向上下左右四方向整行/整列贪心步进扩张至碰触障碍边缘，生成最大无碰轴对齐矩形 $[x_{\min}, y_{\min}, x_{\max}, y_{\max}]$，将点等式约束 $\mathbf{low}=\mathbf{up}=x_k$ 放宽为盒子不等式约束 $x_{\min} \le p_k(T_k) \le x_{\max}$，消除“强行穿点导致过弯反向甩尾撞墙”。
2. **无量纲时间归一化（$\tau = t/T_k \in [0, 1]$）**：
   长段（$T_1=4\text{ s} \implies 4^5=1024$）与短弯（$T_2=0.2\text{ s} \implies 0.2^5=3.2\times 10^{-4}$）直接相拼会让矩阵条件数恶化超 $10^6$ 倍导致 OSQP 发散。通过系数换元 $b_j = a_j T_k^j$ 与链式法则 $\frac{d^r p_k}{dt^r} = T_k^{-r}\frac{d^r p_k}{d\tau^r}$，归一化子矩阵化为：
   $$\mathbf{subQ}_{\text{norm}}(i, l) = T_k^{1-2r} \cdot A_i^r A_l^r \cdot \frac{1}{i+l-2r+1}$$
   再配合矩阵行范数缩放，所有矩阵元素均落于良态区间 $[-1, 1]$，OSQP 收敛率达 100%。
3. **双后端与交替碰撞迭代（`closeSolver` + `iterate`）**：
   - 无走廊不等式约束时，通过全主元 LU 求特解 $\mathbf{x}_0$ 与零空间基底 $\mathbf{N} = \text{kernel}(\mathbf{A}_{\text{eq}})$，参数化 $\mathbf{x} = \mathbf{x}_0 + \mathbf{N}\mathbf{z}$，一步 COD 求解极小线性系统 $(\mathbf{N}^T \mathbf{Q}\mathbf{N})\mathbf{z} = -\mathbf{N}^T\mathbf{Q}\mathbf{x}_0$（耗时 $< 1\text{ ms}$）；
   - 求解后按 50ms 采样作 Bresenham 碰撞检验，若偶发鼓包撞角则**交替重构**：偶数轮插入中点劈分时间，奇数轮收缩走廊宽度或压缩 20% 时长，2~3 轮内确保 100% 安全。

---

## 三、2.5D 范式：均匀三次 B 样条与 L-BFGS 解析优化（`my_nav`）

在足式 2.5D 地形下，[`BSplineOptimizer`](file:///home/wgk/my_nav_ws/src/my_nav/src/bspline_optimizer.cpp#L77-L559) 摒弃硬盒子走廊与时间分配强耦合，转而发挥均匀三次 B 样条的**天然 $C^2$ 连续性、凸包性与局部支撑性**。

### 3.1 均匀三次 B 样条基函数与型值点反解参数化

局部参数 $s \in [0, 1]$ 上的每一段曲线仅受连续 4 个二维控制点 $\mathbf{P}_i, \mathbf{P}_{i+1}, \mathbf{P}_{i+2}, \mathbf{P}_{i+3} \in \mathbb{R}^2$ 影响：
$$\mathbf{p}(s) = \begin{bmatrix} \mathbf{P}_i & \mathbf{P}_{i+1} & \mathbf{P}_{i+2} & \mathbf{P}_{i+3} \end{bmatrix} \mathbf{B}_{\text{pos}}(s)$$
基函数及其一、二阶导数基向量分别为：
$$\mathbf{B}_{\text{pos}}(s) = \frac{1}{6} \begin{bmatrix} (1-s)^3 \\ 3s^3 - 6s^2 + 4 \\ -3s^3 + 3s^2 + 3s + 1 \\ s^3 \end{bmatrix}, \quad \mathbf{B}_{\text{vel}}(s) = \begin{bmatrix} -\frac{1}{2}(1-s)^2 \\ \frac{3}{2}s^2 - 2s \\ -\frac{3}{2}s^2 + s + \frac{1}{2} \\ \frac{1}{2}s^2 \end{bmatrix}, \quad \mathbf{B}_{\text{acc}}(s) = \begin{bmatrix} 1-s \\ 3s - 2 \\ 1 - 3s \\ s \end{bmatrix}$$

将前端路标点按 `input_path_step`（`0.20 m`）等距重采样为 $K$ 个型值点 $\mathbf{q}_0, \dots, \mathbf{q}_{K-1}$，利用节点插值公式 $\frac{1}{6}\mathbf{P}_i + \frac{4}{6}\mathbf{P}_{i+1} + \frac{1}{6}\mathbf{P}_{i+2} = \mathbf{q}_i$ 联立首尾切向速度方程 $\frac{1}{2t_s}(\mathbf{P}_2 - \mathbf{P}_0) = \mathbf{v}_{\text{start}}$，通过 `ColPivHouseholderQR` 求解 $(K+2)\times(K+2)$ 线性方程组得到精确拟合初始控制多边形 $\mathbf{P}^{\text{ref}}$。优化阶段锁定首尾各 `fixed_boundary_points = 3` 个控制点，确保起始姿态和端点位置严格不动。

### 3.2 五项加权 L-BFGS 目标函数与解析梯度推导

构造总目标函数：
$$J(\mathbf{P}) = \lambda_s J_{\text{smooth}} + \lambda_d J_{\text{dist}} + \lambda_r J_{\text{ref}} + \lambda_\kappa J_{\text{curv}} + \lambda_t J_{\text{trav}}$$

1. **控制点二阶差分平滑代价（`computeSmoothnessCost`，默认 $\lambda_s = 1.0$）**：
   $$J_{\text{smooth}} = \sum_{i} \big\|\mathbf{P}_{i+2} - 2\mathbf{P}_{i+1} + \mathbf{P}_i\big\|_2^2$$
2. **Signed ESDF 障碍排斥代价（`computeDistanceCost`，默认 $\lambda_d = 5.0$）**：
   在每段以 `samples_per_span = 3` 采样 $\mathbf{p}$，当 $d(\mathbf{p}) < d_{\text{obs}}$（`0.45 m`）时施加单侧二次推力：
   $$j_d(\mathbf{p}) = \big(d_{\text{obs}} - d(\mathbf{p})\big)^2, \qquad \frac{\partial j_d}{\partial \mathbf{P}_{i+l}} = B_{\text{pos}, l}(s) \cdot \Big(-2\big(d_{\text{obs}} - d(\mathbf{p})\big)\nabla d(\mathbf{p})\Big)$$
   若采样点落出地图边界，返回大惩罚 `1.0e12` 触发线搜索回退。
3. **参考路径死区约束（`computeReferenceCost`，默认 $\lambda_r = 0.08$）**：
   在容差 $r_{\text{tol}} = 0.20\text{ m}$ 之内无惩罚允许自由绕障；超出容差才施加 $(\|\mathbf{p}-\mathbf{p}_{\text{ref}}\| - r_{\text{tol}})^2$ 拉回。
4. **平面几何曲率上限惩罚（`computeCurvatureCost`，默认 $\lambda_\kappa = 0.002$）**：
   定义正则化有符号曲率（$\tilde{v}^2 = \|\mathbf{v}\|^2 + \epsilon^2$）：
   $$\kappa(\mathbf{v}, \mathbf{a}) = \frac{v_x a_y - v_y a_x}{(\tilde{v}^2)^{3/2}}$$
   当 $|\kappa| > \kappa_{\max}$ (`1.2 m^-1`) 时，对控制点回传精确链式梯度：
   $$\frac{\partial \kappa}{\partial \mathbf{v}} = \frac{\begin{bmatrix} a_y \\ -a_x \end{bmatrix}}{(\tilde{v}^2)^{3/2}} - \frac{3(v_x a_y - v_y a_x)}{(\tilde{v}^2)^{5/2}}\mathbf{v}, \qquad \frac{\partial \kappa}{\partial \mathbf{a}} = \frac{\begin{bmatrix} -v_y \\ v_x \end{bmatrix}}{(\tilde{v}^2)^{3/2}}$$
   $$\frac{\partial j_\kappa}{\partial \mathbf{P}_{i+l}} = 2(|\kappa| - \kappa_{\max})\text{sign}(\kappa)\Big(B_{\text{vel}, l}(s)\frac{\partial \kappa}{\partial \mathbf{v}} + B_{\text{acc}, l}(s)\frac{\partial \kappa}{\partial \mathbf{a}}\Big)$$
5. **2.5D 可通行软代价梯度（`computeTraversabilityCost`，默认 $\lambda_t = 0.30$）**：
   对每段采样点施加 $j_t = T(\mathbf{p})^2$，结合第 50 章双线性解析梯度 $\nabla T(\mathbf{p})$ 将路径自动滑向低地形代价区域，完美承接第 70 章“防切台阶 LOS”保护出的平地绕行路线。

求解收敛后以 `output_path_step = 0.05 m` 等弧长重采样输出，强制锁定首尾物理端点，并设有历史最优回退与折线降级保护。
