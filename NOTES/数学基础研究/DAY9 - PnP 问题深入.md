---
title: SLAM 理论基础 Day 09 - PnP 问题深入（P3P / EPnP / DLT / LM）
date: 2026-12-16
tags:
  - SLAM
  - 视觉SLAM
  - PnP
  - P3P
  - EPnP
  - DLT
  - RANSAC
status: completed
prev: "[[DAY8 - ORB 特征提取匹配与 2D-2D 对极几何]]"
next: "[[DAY10 - 因子图、MAP 到非线性最小二乘与 GN LM 优化]]"
---

> [!abstract] 本日核心目标
> 1. 掌握 **PnP（Perspective-n-Point）** 的问题定义，彻底辨析 **已标定 PnP（6 DOF）**、**未标定 DLT（11 DOF）** 与 **3D-3D ICP** 的本质区别。
> 2. 理解 **P3P** 的余弦定理几何推导、最多 4 组解的消歧机制，以及在 **RANSAC** 循环中的迭代次数优势。
> 3. 掌握 **EPnP** 利用 4 个虚拟控制点重心坐标将 $O(n^3)$ 降维至严格 **$O(n)$** 复杂度的核心思想。
> 4. 掌握 **ORB-SLAM3 工业级 PnP 组合流水线**（RANSAC + P3P $\to$ EPnP $\to$ LM 精化）及**共面退化**工程排坑方法。

---

## 1. PnP 问题定义与核心概念辨析

**PnP** 是视觉 SLAM 追踪（Tracking）阶段每帧必跑的核心算法：在已知相机内参矩阵 $\boldsymbol{K}$，以及 $n$ 组 3D 世界坐标点 $\boldsymbol{P}_i = [X_i, Y_i, Z_i]^T$ 与图像 2D 像素点 $\boldsymbol{p}_i = [u_i, v_i]^T$ 对应关系的前提下，求解世界系到相机系的绝对位姿 $\boldsymbol{T}_{cw} = [\boldsymbol{R} \mid \boldsymbol{t}]$：

$$s_i \begin{bmatrix} u_i \\ v_i \\ 1 \end{bmatrix} = \boldsymbol{K} \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \end{bmatrix} \begin{bmatrix} X_i \\ Y_i \\ Z_i \\ 1 \end{bmatrix}$$

> [!warning] 高频概念辨析：PnP 到底是 6 个自由度还是 12 个未知数？
> - **已标定相机的 PnP 只有 6 个自由度（6 DOF）**：旋转矩阵 $\boldsymbol{R} \in SO(3)$ 受正交约束仅有 3 DOF，平移向量 $\boldsymbol{t} \in \mathbb{R}^3$ 有 3 DOF。
> - **12 个未知数的由来**：$3\times 4$ 投影矩阵 $\boldsymbol{P} = \boldsymbol{K}[\boldsymbol{R} \mid \boldsymbol{t}]$ 共有 12 个元素（齐次缩放后 **11 DOF**），其中包含了内参 $\boldsymbol{K}$ 的 5 个自由度，仅在相机**未标定**（$\boldsymbol{K}$ 未知）时使用 DLT 求解。
> - **与 ICP 的本质区别**：PnP 处理 **3D-2D** 透视投影对应；而 **ICP** 处理 **3D-3D** 空间点云刚体配准，不涉及相机投影模型，也不需要内参 $\boldsymbol{K}$（仅适用于双目、RGB-D 或已三角化恢复 3D 坐标的场景）。

---

## 2. P3P：RANSAC 筛选外点的极速最小求解器

每组 3D-2D 匹配提供 2 个投影方程，求解 6 DOF 至少需要 3 组点（提供 6 个方程），即 **P3P（Perspective-3-Point）**。

### 2.1 几何构造与多解消歧

设 3 个 3D 地图点为 $A, B, C$，相机光心为 $O$，待求深度为 $s_1 = \vert{}OA\vert{}, \; s_2 = \vert{}OB\vert{}, \; s_3 = \vert{}OC\vert{}$：

1. **计算视线夹角**：利用已知内参 $\boldsymbol{K}$ 将像素反投影为单位方向向量 $\hat{\boldsymbol{v}}_i = \frac{\boldsymbol{K}^{-1}\tilde{\boldsymbol{p}}_i}{\Vert{}\boldsymbol{K}^{-1}\tilde{\boldsymbol{p}}_i\Vert{}}$，求两两夹角余弦 $\cos\alpha, \cos\beta, \cos\gamma$。
2. **列写余弦定理方程组**（3D 点间物理距离 $d_{AB}, d_{BC}, d_{AC}$ 已知）：
   $$\begin{cases} d_{AB}^2 = s_1^2 + s_2^2 - 2s_1 s_2 \cos\alpha \\ d_{BC}^2 = s_2^2 + s_3^2 - 2s_2 s_3 \cos\beta \\ d_{AC}^2 = s_1^2 + s_3^2 - 2s_1 s_3 \cos\gamma \end{cases}$$
3. **消元求解与第 4 点消歧**：令 $u = s_1/s_3, \; v = s_2/s_3$ 消去 $s_3$，化简为一元四次多项式，最多产生 **4 组正实根（4 个候选位姿）**。工程上必须引入**第 4 个点**验证重投影误差，选取误差最小的唯一真解。

### 2.2 为什么 RANSAC 循环内部首选 P3P？

设特征匹配中的内点比例为 $w$，每次采样 $n$ 个点，要以置信度 $p$ 至少抽中一次全内点样本，所需迭代次数为：

$$k = \frac{\log(1 - p)}{\log(1 - w^n)}$$

当内点率 $w = 50\%$、置信度 $p = 99\%$ 时：
- **3 点法（P3P）**：$k = \frac{\log(0.01)}{\log(1 - 0.5^3)} \approx \mathbf{35}$ 次迭代；
- **6 点法（DLT）**：$k = \frac{\log(0.01)}{\log(1 - 0.5^6)} \approx \mathbf{293}$ 次迭代（计算开销相差 8 倍以上）。

---

## 3. EPnP：将复杂度降至 $O(n)$ 的高效算法

**EPnP（Efficient PnP, Lepetit et al. 2009）** 通过重心坐标表示，将任意 $n$ 个 3D 点的求解问题转化为固定的 12 个标量求解，实现严格 **$O(n)$** 复杂度：

1. **定义 4 个虚拟控制点与重心坐标**：在世界系下选取 4 个不共面控制点 $\boldsymbol{c}_1^w, \dots, \boldsymbol{c}_4^w$（通常取点集质心加主成分方向），将每个 3D 点表示为控制点的加权和：
   $$\boldsymbol{P}_i^w = \sum_{j=1}^{4} \alpha_{ij} \boldsymbol{c}_j^w, \qquad \sum_{j=1}^{4} \alpha_{ij} = 1$$
2. **刚体变换保持重心坐标不变**：同一组权重 $\alpha_{ij}$ 在相机系下依然成立，即 $\boldsymbol{P}_i^c = \sum_{j=1}^{4} \alpha_{ij} \boldsymbol{c}_j^c$。未知数转化为 4 个控制点在相机系下的坐标（共 **12 个未知标量**）。
3. **固定 $12\times 12$ 特征分解求解**：
   - 将 $\boldsymbol{P}_i^c$ 代入投影方程消去深度 $s_i$，每个点生成 2 个线性方程，拼成 $\boldsymbol{M}\boldsymbol{x} = \boldsymbol{0}$（$\boldsymbol{M} \in \mathbb{R}^{2n \times 12}$）。
   - 对固定尺寸的 $12\times 12$ 矩阵 $\boldsymbol{M}^T\boldsymbol{M}$ 做特征值分解（$O(1)$ 开销），解位于零特征值对应的核空间张成中：$\boldsymbol{x} = \sum_{k=1}^{N} \beta_k \boldsymbol{v}_k$。
   - 利用控制点间距离在刚体变换下不变的二次约束 $\Vert{}\boldsymbol{c}_i^c - \boldsymbol{c}_j^c\Vert{}^2 = \Vert{}\boldsymbol{c}_i^w - \boldsymbol{c}_j^w\Vert{}^2$ 求解 $\beta_k$，最后由两组控制点恢复 $[\boldsymbol{R} \mid \boldsymbol{t}]$。

---

## 4. DLT、LM 迭代精修与工业级流水线

### 4.1 DLT（直接线性变换）与 LM 非线性迭代
- **DLT**：适用于**未标定相机**（$\boldsymbol{K}$ 未知），将 $3\times 4$ 投影矩阵 $\boldsymbol{P} = \boldsymbol{K}[\boldsymbol{R} \mid \boldsymbol{t}]$ 拉成 12 维向量，至少需要 **6 组点**（12 个方程）通过 SVD 求解，再对前 $3\times 3$ 子矩阵做 **RQ 分解**分离出 $\boldsymbol{K}$ 和 $\boldsymbol{R}$。因未利用 $\boldsymbol{R} \in SO(3)$ 的正交约束，精度低于 EPnP。
- **Levenberg-Marquardt（LM）精化**：P3P 和 EPnP 给出的是代数解，并非统计最优解。工程上以代数解为初值，在李代数 $\mathfrak{se}(3)$ 上最小化所有内点的重投影误差（即 OpenCV `SOLVEPNP_ITERATIVE`）：
  $$\min_{\boldsymbol{\xi} \in \mathfrak{se}(3)} E(\boldsymbol{\xi}) = \sum_{i=1}^{n} \left\Vert{} \boldsymbol{p}_i - \pi\!\left(\exp(\boldsymbol{\xi}^\wedge)\boldsymbol{P}_i^w\right) \right\Vert{}_2^2$$

### 4.2 工业级标准 PnP 组合流水线（ORB-SLAM3 实战）

```text
3D-2D 初始匹配（含误匹配外点）
       │
       ▼
[1. RANSAC + P3P] ──► 每次随机抽 3 点求候选位姿，统计重投影内点，剔除外点
       │
       ▼
[2. EPnP 全内点重估] ──► 利用所有内点以 O(n) 复杂度重新计算稳健代数位姿初值
       │
       ▼
[3. LM 非线性迭代精化] ──► 在 se(3) 上最小化重投影误差，输出最终高精度位姿 [R | t]
```

### 4.3 五种常用位姿求解方法对比

| 方法 | 对应关系 | 最少点数 | 是否需要已知内参 $\boldsymbol{K}$ | 求解目标与自由度 | 典型应用场景 |
| :--- | :---: | :---: | :---: | :--- | :--- |
| **P3P** | 3D-2D | 3（+1 消歧） | 是 | 位姿 $[\boldsymbol{R}\mid\boldsymbol{t}]$（6 DOF） | RANSAC 循环内部最小采样器 |
| **EPnP** | 3D-2D | $\ge 4$ | 是 | 位姿 $[\boldsymbol{R}\mid\boldsymbol{t}]$（6 DOF） | 内点集 $O(n)$ 快速初值估计 |
| **DLT** | 3D-2D | $\ge 6$ | **否** | 投影矩阵 $\boldsymbol{P}$（11 DOF） | 未标定相机、SfM 初始化 |
| **LM 迭代** | 3D-2D | $\ge 4$ | 是 | 位姿 $[\boldsymbol{R}\mid\boldsymbol{t}]$（6 DOF） | 重投影误差非线性精化 |
| **ICP** | **3D-3D** | $\ge 3$ | 不涉及 | 刚体变换 $[\boldsymbol{R}\mid\boldsymbol{t}]$（6 DOF） | 激光雷达点云或 RGB-D 点云配准 |

> [!danger] 工程避坑指南
> 1. **共面退化（Coplanar Degeneracy）**：当所有 3D 地图点几乎落在同一平面（如相机正对平坦墙壁或垂直俯视地面）时，EPnP 的 4 个控制点无法张成完整三维空间，$\boldsymbol{M}^T\boldsymbol{M}$ 出现额外零特征值导致位姿解算剧烈抖动甚至失效。
>    - **自检方法**：计算 3D 点集协方差矩阵的特征值，若 $\lambda_{\min} / \lambda_{\max} < 0.01$ 则判定为近似共面。
>    - **解决对策**：检测到共面配置时，改用**单应矩阵（Homography）**求解位姿。
> 2. **相机模型解耦（MLPnP）**：传统 EPnP 直接在投影方程中嵌入针孔内参 $\boldsymbol{K}$；在 ORB-SLAM3 中改用 **MLPnP（Maximum Likelihood PnP）**，先通过反投影函数将像素转化为单位投影射线方向，使 PnP 求解器与具体相机模型（如鱼眼镜头）彻底解耦。

---

## 5. 本日验收自测与解析

> [!question]- Q1：用一句话分别说清 EPnP、DLT 和 ICP 在输入数据类型和相机标定前提上的本质区别。
> - **EPnP**：输入 **3D-2D** 对应点，**需要**已知相机内参 $\boldsymbol{K}$，直接求解 6 DOF 纯位姿 $[\boldsymbol{R}\mid\boldsymbol{t}]$。
> - **DLT**：输入 **3D-2D** 对应点，**不需要**已知相机内参 $\boldsymbol{K}$，直接求解包含内参在内的 11 DOF 投影矩阵 $\boldsymbol{P} = \boldsymbol{K}[\boldsymbol{R}\mid\boldsymbol{t}]$。
> - **ICP**：输入 **3D-3D** 三维点云对应，**不涉及**相机投影与内参，直接求解 6 DOF 刚体变换 $[\boldsymbol{R}\mid\boldsymbol{t}]$。

> [!question]- Q2：特征匹配外点率高达 $50\%$ 时，为什么 RANSAC 循环内部普遍用 P3P 而不用 DLT？
> RANSAC 所需迭代次数 $k = \frac{\log(1-p)}{\log(1-w^n)}$ 随每次采样点数 $n$ 呈指数级增长。当内点率 $w=0.5$、置信度 $p=0.99$ 时，3 点法 P3P 仅需迭代 **35 次**，而 6 点法 DLT 需要迭代 **293 次**，计算耗时相差 8 倍以上，无法满足实时 Tracking 要求。

> [!question]- Q3：当无人机单目相机垂直向下俯视平坦地面（所有特征点几乎共面）时，直接跑 EPnP 为什么容易失效？工程上应该如何处理？
> 所有 3D 特征点共面会导致三维空间结构退化，EPnP 的 4 个虚拟控制点实际上退化为 3 个自由度，$\boldsymbol{M}^T\boldsymbol{M}$ 矩阵产生额外的零特征值，导致核空间维度异常、解算位姿不稳定或完全错误。工程上通过检查 3D 点集协方差矩阵特征值比（$\lambda_{\min}/\lambda_{\max} < 0.01$）识别共面退化后，应切换为基于**单应矩阵（Homography）**的模型进行位姿求解。

