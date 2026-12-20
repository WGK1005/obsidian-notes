---
title: SLAM 理论基础 Day 11 - 稀疏线性代数、舒尔补与边缘化
date: 2026-12-19
tags:
  - SLAM
  - 后端优化
  - 稀疏矩阵
  - 舒尔补
  - 边缘化
  - Fill-in
  - FEJ
  - BundleAdjustment
status: completed
prev: "[[DAY10 - 因子图、MAP 到非线性最小二乘与 GN LM 优化]]"
next: "[[DAY12 - IMU 预积分完整原理、推导与工程落地]]"
---

> [!abstract] 本日核心目标
> 1. 理解大规模视觉 BA 中正规方程矩阵 $\boldsymbol{H}$ 的**箭头形（Arrowhead）稀疏结构**及其可加速的根本原因。
> 2. 结合二元一次方程直觉与分块矩阵消元，掌握**舒尔补（Schur Complement）**求解 BA 的三步法。
> 3. 理解**边缘化（Marginalization）**如何将历史旧帧约束浓缩为先验因子 $(\boldsymbol{H}_{\text{prior}}, \boldsymbol{b}_{\text{prior}})$，并掌握其两大核心副作用：**填充（Fill-in）**与 **FEJ（First-Estimates Jacobian）**。
> 4. 掌握纯位姿图后端求解的标准流程：**变量重排序（AMD / COLAMD）+ 稀疏 Cholesky 分解**。

---

## 1. 算力危机与 $\boldsymbol{H}$ 的箭头形稀疏结构

以典型视觉 Bundle Adjustment（BA）为例：
- **100 个相机位姿**（每个 6 DOF $\implies 600$ 维）
- **10,000 个三维路标点**（每个 3 DOF $\implies 30,000$ 维）

直接拼出的海森矩阵 $\boldsymbol{H}$ 尺寸高达 **$30600 \times 30600$**，按稠密矩阵 $O(n^3)$ 消元计算量完全无法承受。

但由因子图可知：**路标点与路标点之间从不直接互相观测**。将相机位姿增量 $\Delta\boldsymbol{x}_c$ 排在前、路标点增量 $\Delta\boldsymbol{x}_p$ 排在后，$\boldsymbol{H}$ 天然呈**箭头形（Arrowhead）稀疏分块结构**：

```text
          相机(600)      路标点(30000)
        ┌───────────┬─────────────────────┐
相机    │     B     │          E          │  ← B 尺寸小（600×600）
(600)   │  (稠密小) │     (稀疏跨界块)     │  ← E 稀疏（仅在共视处非零）
        ├───────────┼─────────────────────┤
路标点  │           │ ■ 0  0  0  ...      │
(30000) │    E^T    │ 0 ■  0  0  ...      │  ← C 极大（30000×30000），但是
        │           │ 0 0  ■  0  ...      │    严格块对角（每个 ■ 仅 3×3）
        └───────────┴─────────────────────┘
```

- **核心突破口**：右下角 $\boldsymbol{C}$ 虽占矩阵绝大部分面积，但对角线上仅排布着 10,000 个相互独立的 $3\times 3$ 小方块，求逆只需对这 10,000 个独立小块分别求逆，复杂度仅为 $O(k)$，且天然支持并行。

---

## 2. 先建立直觉：用初中消元法看穿舒尔补

将 $x$ 视作**相机**、$y$ 视作**路标点**，考虑方程组：

$$\begin{cases} 5x + 2y = 11 & \text{（方程 1）} \\ 2x + 4y = 8 & \text{（方程 2）} \end{cases}$$

1. **从方程 2 解出易消去的 $y$**：$y = \frac{1}{4}(8 - 2x)$。
2. **代回方程 1 消元**：
   $$5x + 2 \cdot \frac{1}{4}(8 - 2x) = 11 \implies \underbrace{\left(5 - 2 \cdot \frac{1}{4} \cdot 2\right)}_{\text{舒尔补 } =\, 4} x = \underbrace{11 - 2 \cdot \frac{1}{4} \cdot 8}_{=\, 7} \implies x = 1.75$$
3. **回代求出 $y$**：$y = \frac{1}{4}(8 - 2 \times 1.75) = 1.125$。

- **核心动作**：先把右下角容易求逆的 $y$ 用 $x$ 表示，代回左上角消去 $y$，先解规模小的 $x$，再回代得到 $y$。

---

## 3. BA 中的舒尔补加速（三步法）

将上述操作推广至分块正规方程（若采用 LM，对角块 $\boldsymbol{B}, \boldsymbol{C}$ 已加入阻尼项 $\lambda\boldsymbol{I}$，$\boldsymbol{C}$ 仍严格块对角且更易稳定求逆）：

$$\begin{bmatrix} \boldsymbol{B} & \boldsymbol{E} \\ \boldsymbol{E}^T & \boldsymbol{C} \end{bmatrix} \begin{bmatrix} \Delta\boldsymbol{x}_c \\ \Delta\boldsymbol{x}_p \end{bmatrix} = \begin{bmatrix} \boldsymbol{v} \\ \boldsymbol{w} \end{bmatrix}$$

左乘块消元矩阵 $\begin{bmatrix} \boldsymbol{I} & -\boldsymbol{E}\boldsymbol{C}^{-1} \\ \boldsymbol{0} & \boldsymbol{I} \end{bmatrix}$，消去右上角的 $\boldsymbol{E}$：

$$\begin{bmatrix} \boldsymbol{B} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T & \boldsymbol{0} \\ \boldsymbol{E}^T & \boldsymbol{C} \end{bmatrix} \begin{bmatrix} \Delta\boldsymbol{x}_c \\ \Delta\boldsymbol{x}_p \end{bmatrix} = \begin{bmatrix} \boldsymbol{v} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{w} \\ \boldsymbol{w} \end{bmatrix}$$

### 求解三步流水线

1. **极速求 $\boldsymbol{C}^{-1}$**：并行求逆 10,000 个独立的 $3\times 3$ 小矩阵，复杂度 $O(k)$。
2. **求解降维后的相机方程（Reduced Camera System）**：
   $$\boxed{\underbrace{\big(\boldsymbol{B} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T\big)}_{\text{舒尔补矩阵 } \boldsymbol{S}} \Delta\boldsymbol{x}_c = \boldsymbol{v} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{w}}$$
   矩阵规模从 $30600 \times 30600$ 坍缩至 $600 \times 600$（单看三次方消元量级，$(30600/600)^3 = 51^3 \approx \mathbf{13\text{ 万倍}}$ 加速）。
3. **回代求解全部路标点增量**：
   $$\Delta\boldsymbol{x}_p = \boldsymbol{C}^{-1}\big(\boldsymbol{w} - \boldsymbol{E}^T\Delta\boldsymbol{x}_c\big)$$

> [!tip] 对应求解器库名
> Ceres Solver 中的 `DENSE_SCHUR` / `SPARSE_SCHUR` 以及 g2o 中标记 `setMarginalized(true)` 的路标点顶点，底层执行的正是上述三步舒尔补消元（Marginalizing out landmarks）。

---

## 4. 滑动窗口的灵魂：边缘化（Marginalization）

### 4.1 保留历史信息但不增加窗口尺寸

滑窗优化（如 VINS-Mono、OKVIS、DSO）只保留最近 $N$ 个关键帧。新帧进入时，若直接 `pop_front()` 删除最老帧及其因子，会导致历史位置、航向及 IMU 零偏约束全部丢失，轨迹迅速漂移。

将变量划分为**保留变量 $\boldsymbol{x}_r$（Retained）**与**待剔除变量 $\boldsymbol{x}_m$（Marginalized）**，套用同样的舒尔补消元，即可得到浓缩历史约束的**先验因子（Prior Factor）**：

$$\boxed{\boldsymbol{H}_{\text{prior}} = \boldsymbol{B} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T, \qquad \boldsymbol{b}_{\text{prior}} = \boldsymbol{v} - \boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{w}}$$

- **概率论等价性**：对联合高斯分布积分消去旧变量 $p(\boldsymbol{x}_r) = \int p(\boldsymbol{x}_r, \boldsymbol{x}_m)\,d\boldsymbol{x}_m$。
- **线性化点移动时的右端项更新**：后续迭代中若 $\boldsymbol{x}_r$ 相对边缘化时刻移动了 $\delta\boldsymbol{x}_r$，先验残差对应右端项需同步修正为：
  $$\boldsymbol{b}_{\text{prior}}' = \boldsymbol{b}_{\text{prior}} - \boldsymbol{H}_{\text{prior}}\delta\boldsymbol{x}_r$$

### 4.2 副作用 1：填充（Fill-in）与稀疏性破坏

```text
边缘化之前（稀疏）：                     边缘化掉 x_0 之后（产生 Fill-in 新边）：

  (x_1) ─── (x_0) ─── (x_2)               (x_1) ═══ (x_2)
               │                            ║    ╳    ║
             (x_3)                          ╚══ (x_3) ╝
```

- 凡是此前**同时与被边缘化变量 $\boldsymbol{x}_m$ 相连的保留变量**，在舒尔补项 $-\boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T$ 中都会乘出非零交叉项，原本为零的位置被填上非零值（**Fill-in**），使剩余变量两两全连接、破坏矩阵稀疏性。
- **工程权衡（以 VINS-Mono 两种边缘化策略为例）**：
  - **边缘化最老关键帧（`MARGIN_OLD`）**：连同其绑定的视觉路标点一并舒尔补进稠密先验（滑窗仅约 10 帧，可承受）。
  - **边缘化次新帧（`MARGIN_SECOND_NEW`）**：当最新帧视差不足不选作关键帧时，**直接丢弃次新帧的视觉观测特征、仅保留其 IMU 约束**，防止引入大量 Fill-in 破坏稀疏性。

### 4.3 副作用 2：线性化点不一致与 FEJ（First-Estimates Jacobian）

> [!danger] 高频面试坑：为什么边缘化会产生“虚假置信度”？
> - 边缘化生成 $(\boldsymbol{H}_{\text{prior}}, \boldsymbol{b}_{\text{prior}})$ 时，旧约束被永久冻结在了**当时的旧位姿线性化点**。
> - 后续新帧到来时，保留变量 $\boldsymbol{x}_r$ 被推向新位姿，新因子在**新位姿处**重新线性化。
> - **后果**：同一系统中新旧雅可比线性化点不一致，会破坏系统原有的零空间结构，导致原本物理上**不可观的方向**（如全局绝对平移与全局 Yaw 航向角）凭空获得虚假信息，使估计器变得过度自信并损失精度。
> - **解决方案（FEJ）**：对于已被边缘化因子涉及的相关变量，在计算其后续雅可比时，强制锁定在该变量**第一次被线性化时的估计值**处，以维持零空间维度一致性（OKVIS、DSO 等经典系统均采用此策略）。

---

## 5. 纯位姿图求解：重排序 + 稀疏 Cholesky

在激光回环优化等**纯位姿图（Pose Graph，如 LIO-SAM、g2o）**中，图里几乎没有海量路标点可供舒尔补消元，但 $\boldsymbol{H}$ 依然高度稀疏且对称正定。主流稀疏求解库（Eigen Sparse / SuiteSparse CHOLMOD / CSparse）的标准流程为：

1. **变量重排序（Ordering，如 AMD / COLAMD）**：矩阵行列同步置换不改变方程组的解，但会极大影响分解时的 Fill-in 数量；先用图算法对节点重编号以最小化 Fill-in。
2. **稀疏 Cholesky 分解**：将对称正定矩阵分解为下三角形式 $\boldsymbol{H} = \boldsymbol{L}\boldsymbol{L}^T$，再通过前代与回代快速求出 $\Delta\boldsymbol{x}$。

### 三类主流后端求解策略对比

| 求解策略 | 典型场景 | 核心加速原理 | 关键副作用 / 注意点 |
| :--- | :--- | :--- | :--- |
| **稠密直接求逆 / Cholesky** | 小规模问题（几十维以内，如 FAST-LIO 的 $18\times 18$） | 直接硬算 | 大规模矩阵 $O(n^3)$ 算力爆炸 |
| **舒尔补（`DENSE_SCHUR` / `SPARSE_SCHUR`）** | 视觉 BA、滑动窗口边缘化 | 利用 $\boldsymbol{C}$ 块对角先消去海量路标点，仅解小矩阵 $\boldsymbol{S}$ | 产生 **Fill-in**；滑窗边缘化需关注 **FEJ** 一致性 |
| **重排序 + 稀疏 Cholesky** | 纯位姿图（回环优化、LIO-SAM） | AMD/COLAMD 重排压制 Fill-in，再做稀疏 $\boldsymbol{L}\boldsymbol{L}^T$ 分解 | 高度依赖原图拓扑的稀疏程度 |

---

## 6. 本日验收自测与解析

> [!question]- Q1：在视觉 BA 中组成 $\boldsymbol{H} = \begin{bmatrix}\boldsymbol{B} & \boldsymbol{E} \\ \boldsymbol{E}^T & \boldsymbol{C}\end{bmatrix}$ 时，为什么右下角体积最大的 $\boldsymbol{C}$ 块可以极速求逆？
> 因为在 BA 因子图中，三维路标点只会被相机通过重投影因子观测，**路标点之间不存在任何直接约束边**。因此 $\boldsymbol{C}$ 矩阵虽然总维度极大，却呈**严格块对角结构**（非对角区域全为零，对角线上仅由相互独立的 $3\times 3$ 小块组成）。对 $k$ 个独立的 $3\times 3$ 小矩阵分别求逆仅需 $O(k)$ 计算量，还可轻松多线程并行（且 LM 阻尼项保障每个小块严格正定可逆）。

> [!question]- Q2：舒尔补用在 BA 求解器里与用在滑动窗口边缘化里，公式相同但目的有何区别？如果滑窗直接 `pop_front()` 删除最老帧而不边缘化，会发生什么？
> - **目的区别**：
>   - **BA 求解器中的舒尔补**：纯粹为了**加速单次线性方程组求解**——先消去路标点算出相机增量 $\Delta\boldsymbol{x}_c$，紧接着**立刻回代**算出所有路标点增量 $\Delta\boldsymbol{x}_p$，不丢弃任何变量。
>   - **滑窗边缘化中的舒尔补**：为了**固定窗口规模并永久保留历史约束**——将待移除旧变量消元转化为先验因子 $(\boldsymbol{H}_{\text{prior}}, \boldsymbol{b}_{\text{prior}})$ 留给后续优化，不再回代旧变量。
> - **直接 `pop_front()` 的后果**：等同于直接扔掉所有连接旧帧的历史观测与先验约束，会丢失已积累的位置、航向、尺度及 IMU 零偏约束信息，导致滑窗估计退化、轨迹漂移显著加剧。

> [!question]- Q3：关键帧 $x_0$ 同时观测到路标点 $l_1, l_2$，且 $x_1, x_2$ 也都观测到了这两个点。将 $x_0$ 边缘化后，剩余变量间会发生什么变化？为什么说边缘化会破坏稀疏性？
> - 若仅边缘化 $x_0$（保留 $l_1, l_2$）：原本没有直接连线的 $l_1$ 与 $l_2$ 因为共同连接过 $x_0$，会在舒尔补项 $-\boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T$ 中产生直接耦合边（Fill-in）。
> - 若将 $x_0$ 及其关联观测到的路标点 $l_1, l_2$ 一并边缘化（滑窗典型做法）：由于 $x_1$ 与 $x_2$ 曾共同观测过这些被消去的变量，舒尔补会在 **$x_1$ 与 $x_2$ 之间直接产生新的稠密交叉耦合项**（若滑窗内多帧共视，这些帧彼此之间将两两全连接）。
> - 这种在原本为零的矩阵位置不断填入非零耦合项的现象称为 **Fill-in**，它会使稀疏海森矩阵逐步退化为稠密块，显著增加后续求解的计算开销。
