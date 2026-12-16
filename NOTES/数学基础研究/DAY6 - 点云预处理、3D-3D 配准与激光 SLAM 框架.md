---
title: SLAM 理论基础 Day 06 - 点云预处理、3D-3D 配准与激光 SLAM 框架
date: 2026-12-09
tags:
  - SLAM
  - 激光SLAM
  - 点云配准
  - ICP
  - GICP
  - NDT
  - LOAM
status: completed
prev: "[[DAY5  ESKF 离散化、切空间重置与 FAST-LIO 全流程]]"
next: "[[DAY7 - 相机成像模型、镜头畸变与张正友标定法]]"
---

> [!abstract] 本日核心目标
> 1. 理解**体素（Voxel）**概念，掌握激光点云的三大预处理流水线（运动去畸变、体素下采样、LOAM 曲率特征提取）。
> 2. 不跳步手推 **Point-to-Point ICP 的 SVD 闭式解**（去中心化质心解耦 + 迹最大化 + 行列式反射修正）及 Eigen 实现。
> 3. 掌握 **Point-to-Plane ICP**、**PL-ICP**、**GICP** 与 **NDT** 的数学原理、概率统一关系及工程调参准则。
> 4. 梳理经典激光 SLAM 框架（**LOAM**、**LeGO-LOAM**、**Cartographer**）的核心架构差异。

---

## 1. 激光雷达模型与点云预处理

### 1.1 激光雷达扫描方式与体素（Voxel）概念
- **雷达硬件类型**：
  - **机械式激光雷达**（如 Velodyne VLP-16）：通过电机带动激光发射器旋转扫描，结构经典但机械部件寿命受限。
  - **混合固态激光雷达**（如大疆 Livox Mid-360）：采用非重复/棱镜扫描，无宏观旋转部件，寿命更长且近距点云更密集。
- **什么是体素（Voxel，Volume Pixel）？**
  - 三维空间中最小的正方体网格单元（类比二维图像中的像素 Pixel）。
  - **在激光 SLAM 中的三大典型用途**：
    1. **体素滤波下采样（`pcl::VoxelGrid`）**：将点云空间划分为边长固定（如 $0.05\text{ m}$）的小立方体，每个体素内用所有点的**重心**代替原始点，大幅压缩点数同时保留几何轮廓。
    2. **NDT 配准概率网格**：将目标点云划分为较大体素（如 $0.5\text{–}2\text{ m}$），统计体素内点集的均值与协方差，构建连续三维高斯分布概率场。
    3. **OctoMap 八叉树建图**：以多分辨率体素存储空间“占据 / 空闲 / 未知”的概率（log-odds），支持三维导航或沿 Z 轴投影生成二维栅格地图 `/projected_map`。

### 1.2 前端三道预处理流水线
1. **运动畸变矫正（去拖影）**：
   - 激光雷达在单帧扫描周期（约 20–100 ms）内随载体运动，导致首尾点云不在同一坐标系下，同一物体会产生错位。
   - **矫正方法**：利用高频 IMU 或轮速里程计计算起止时刻的相对位姿，按时间插值出每个激光点采样瞬间的位姿，将整帧点云统一补偿变换到起始时刻或结束时刻坐标系下。
2. **体素滤波下采样**：
   - 降低点云数量以保证实时性；体素边长不宜设得过大，否则会抹平墙角、边缘等细微几何特征。
3. **LOAM 曲率特征提取**：
   - 在同一条激光线束（scan）上，选取当前点 $i$ 左右各 5 个（共 10 个）邻近点计算局部偏移量平方和（曲率/平滑度）：
     $$c = \left\Vert{} \sum_{j \in \mathcal{S}, \, j \neq i} (\boldsymbol{x}_i - \boldsymbol{x}_j) \right\Vert{}^2$$
   - **角点（Edge）**：曲率 $c$ 较大的点（墙角、柱子边缘），后续构建**点到直线**残差。
   - **面点（Planar）**：曲率 $c$ 较小的点（墙面、地面），后续构建**点到平面**残差。
   - **工程均匀化与坏点剔除**：将单圈点云按角度等分为 4 个扇区，每个扇区内按曲率排序提取固定数量的角点和面点；同时剔除视线近乎平行（易产生拖尾误差）或存在遮挡的坏点。

---

## 2. 核心手推：Point-to-Point ICP 的 SVD 闭式解

ICP（Iterative Closest Point）采用交替迭代框架（EM 思想）：
- **E 步（对应关系估计）**：在当前位姿估计下，为源点云 $\mathcal{P} = \{p_i\}$ 在目标点云 $\mathcal{Q} = \{q_i\}$ 中寻找最近邻对应点。
- **M 步（刚体变换求解）**：固定对应关系，求解最优刚体变换 $(R, t)$ 使对应点欧氏距离平方和最小：

$$\min_{R \in SO(3), \, t \in \mathbb{R}^3} E(R, t) = \sum_{i=1}^{n} \Vert{} q_i - (R p_i + t) \Vert{}^2$$

### 2.1 五步完整推导（Arun et al., 1987）

1. **去中心化，解耦旋转 $R$ 与平移 $t$**：
   分别计算两组点云的质心：
   $$\bar{p} = \frac{1}{n}\sum_{i=1}^{n} p_i, \qquad \bar{q} = \frac{1}{n}\sum_{i=1}^{n} q_i$$
   定义去中心化坐标 $\bar{p}_i = p_i - \bar{p}$、$\bar{q}_i = q_i - \bar{q}$（满足 $\sum_{i=1}^n \bar{p}_i = \boldsymbol{0}$ 且 $\sum_{i=1}^n \bar{q}_i = \boldsymbol{0}$）。将目标函数展开：
   $$\begin{aligned} E(R, t) &= \sum_{i=1}^{n} \left\Vert{} (q_i - \bar{q}) - R(p_i - \bar{p}) - (t + R\bar{p} - \bar{q}) \right\Vert{}^2 \\ &= \sum_{i=1}^{n} \Vert{} \bar{q}_i - R\bar{p}_i \Vert{}^2 + n \Vert{} t - (\bar{q} - R\bar{p}) \Vert{}^2 - 2\underbrace{\left(\sum_{i=1}^{n}(\bar{q}_i - R\bar{p}_i)\right)^T}_{=\,\boldsymbol{0}} (t + R\bar{p} - \bar{q}) \end{aligned}$$
   交叉项严格为零，旋转与平移彻底解耦。先求最小化第一项的 $R$，再令 $t = \bar{q} - R\bar{p}$ 即可使第二项取零。

2. **转化为矩阵迹最大化**：
   展开第一项并利用正交性 $R^T R = I$：
   $$\sum_{i=1}^{n} \Vert{} \bar{q}_i - R\bar{p}_i \Vert{}^2 = \sum_{i=1}^{n} \left( \bar{q}_i^T \bar{q}_i + \bar{p}_i^T \bar{p}_i - 2\bar{q}_i^T R \bar{p}_i \right)$$
   前两项与 $R$ 无关，等价于最大化 $\sum_{i=1}^n \bar{q}_i^T R \bar{p}_i$。利用标量的迹性质及循环置换 $\operatorname{tr}(AB) = \operatorname{tr}(BA)$：
   $$\sum_{i=1}^{n} \bar{q}_i^T R \bar{p}_i = \sum_{i=1}^{n} \operatorname{tr}(\bar{q}_i^T R \bar{p}_i) = \operatorname{tr}\!\left( R \sum_{i=1}^{n} \bar{p}_i \bar{q}_i^T \right) = \operatorname{tr}(H^T R), \qquad H \triangleq \sum_{i=1}^{n} \bar{q}_i \bar{p}_i^T \in \mathbb{R}^{3\times 3}$$

3. **对交叉协方差矩阵 $H$ 做 SVD 分解**：
   设 $H = U \Sigma V^T$（$U, V$ 为正交矩阵，$\Sigma = \operatorname{diag}(\sigma_1, \sigma_2, \sigma_3)$ 且 $\sigma_k \ge 0$），代入迹表达式：
   $$\operatorname{tr}(H^T R) = \operatorname{tr}(V \Sigma U^T R) = \operatorname{tr}(\Sigma \underbrace{U^T R V}_{M})$$
   因 $M = U^T R V$ 为正交矩阵，其对角元满足 $\vert{}m_{kk}\vert{} \le 1$，当且仅当 $M = I$ 时 $\operatorname{tr}(\Sigma M) = \sum \sigma_k m_{kk}$ 取最大值，解得：
   $$U^T R V = I \implies R = U V^T$$

4. **行列式反射修正（确保 $R \in SO(3)$）**：
   正交矩阵行列式可能为 $+1$ 或 $-1$。当点云噪声较大或近似共面时，直接算出的 $UV^T$ 可能出现 $\det(UV^T) = -1$（包含镜像反射的瑕旋转）。需翻转最小奇异值对应列符号，强制拉回 $SO(3)$：
   $$R = U \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & \det(UV^T) \end{bmatrix} V^T$$

5. **回代求平移 $t$**：
   $$t = \bar{q} - R \bar{p}$$

### 2.2 Eigen 单步 SVD 求解实现

```cpp
#include <Eigen/Core>
#include <Eigen/Dense>
#include <vector>

Eigen::Matrix4d solveICP_SVD(const std::vector<Eigen::Vector3d>& src,
                             const std::vector<Eigen::Vector3d>& dst) {
    Eigen::Vector3d p_mean = Eigen::Vector3d::Zero();
    Eigen::Vector3d q_mean = Eigen::Vector3d::Zero();
    const size_t N = src.size();
    for (size_t i = 0; i < N; ++i) {
        p_mean += src[i];
        q_mean += dst[i];
    }
    p_mean /= static_cast<double>(N);
    q_mean /= static_cast<double>(N);

    Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
    for (size_t i = 0; i < N; ++i) {
        H += (dst[i] - q_mean) * (src[i] - p_mean).transpose();
    }

    Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d U = svd.matrixU();
    Eigen::Matrix3d V = svd.matrixV();

    Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
    if ((U * V.transpose()).determinant() < 0) {
        S(2, 2) = -1.0;  // 修正镜像反射，确保 det(R) = +1
    }

    Eigen::Matrix3d R = U * S * V.transpose();
    Eigen::Vector3d t = q_mean - R * p_mean;

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = R;
    T.block<3, 1>(0, 3) = t;
    return T;
}
```

---

## 3. 点云配准全家桶：Point-to-Plane、PL-ICP、GICP 与 NDT

### 3.1 Point-to-Plane ICP（点到面）与 PL-ICP（点到线）
- **Point-to-Plane ICP**：仅惩罚残差在目标表面法向量 $\boldsymbol{n}_i$ 方向上的投影，允许切向自由滑动，收敛速度通常比 Point-to-Point 快约 10 倍，但无闭式解，需用小角度近似 $R \approx I + \boldsymbol{\omega}^\wedge$ 线性化后通过 GN/LM 迭代求解：
  $$E(R, t) = \sum_{i=1}^{n} \Big( \boldsymbol{n}_i^T (R p_i + t - q_i) \Big)^2$$
- **PL-ICP（Point-to-Line ICP）**：计算点到目标点云局部近邻直线的距离作为残差，常见于 2D 激光雷达及 LOAM 边缘角点配准，精度显著高于点到点匹配。

### 3.2 GICP（Generalized ICP，面到面概率统一框架）
为源点和目标点分别赋予局部高斯分布 $p_i \sim \mathcal{N}(\hat{p}_i, C_i^P)$、$q_i \sim \mathcal{N}(\hat{q}_i, C_i^Q)$，最小化残差 $d_i = q_i - (Rp_i + t)$ 的马氏距离：

$$E(R, t) = \sum_{i=1}^{n} d_i^T \left( C_i^Q + R C_i^P R^T \right)^{-1} d_i$$

- **概率统一性**：
  - 取各向同性协方差 $C_i^P = C_i^Q = \sigma^2 I$ $\implies$ 退化为 **Point-to-Point ICP**。
  - 取 $C_i^P = 0$ 且 $C_i^Q$ 仅在法线方向有约束 $\implies$ 退化为 **Point-to-Plane ICP**。
  - 工程上通过 $k$ 近邻 PCA 特征值分解构造局部平面协方差（最小特征值对应的法向方差设为极小值 $\epsilon$，切向两个方向方差设为 $1$），实现 **Plane-to-Plane** 配准。

### 3.3 NDT（Normal Distributions Transform，正态分布变换）
将目标点云划分为体素网格，每个体素 $V_k$ 拟合高斯分布 $\mathcal{N}(\mu_k, \Sigma_k)$，构建连续概率密度场（工程上常混合均匀分布防止概率趋近于 $0$ 或负对数似然发散）。无需逐点搜索最近邻，直接最小化变换后源点在对应体素中的马氏距离：

$$E(T) = \sum_{i=1}^{n} (T p_i - \mu_{k(i)})^T \Sigma_{k(i)}^{-1} (T p_i - \mu_{k(i)})$$

### 3.4 四种配准方法对比总结

| 特性 | Point-to-Point ICP | Point-to-Plane ICP | GICP (Plane-to-Plane) | NDT |
| :--- | :--- | :--- | :--- | :--- |
| **匹配机制** | 逐点找最近邻 | 逐点找最近邻 + 法向量 | 逐点找最近邻 + 局部协方差 | 体素网格高斯概率场（无需最近邻） |
| **求解方式** | **SVD 闭式解析解** | 线性化迭代（GN/LM） | 非线性迭代（GN/LM） | 非线性迭代（牛顿法/LM） |
| **收敛速度** | 慢（约 50 次迭代） | 快（约 5–10 次迭代） | 快 | 快（大规模点云下通常更快） |
| **初值敏感度** | 高（非凸，易陷局部最优） | 中 | 中 | 中–低（高斯场平滑半径更大） |
| **核心调参** | 无 | 法线估计邻域 $k$ | 近邻点数 $k$ | **体素分辨率（voxel size）** |

> [!danger] 工程避坑指南（三大常见陷阱）
> 1. **非凸局部最优与初值依赖**：所有点云配准本质上都是非凸优化，若两帧初始位姿偏差过大（如旋转超过 $30^\circ$），极易陷入局部最优。工程中必须依赖 **IMU 预积分**或**恒速运动模型**提供高质量初值；若运行中残差突然跳变增大，通常意味着陷入了局部最优。
> 2. **NDT 体素分辨率调参**：
>    - **体素过小**（如 `0.1 m`）：单个体素内仅落入 1–2 个点，协方差矩阵 $\Sigma_k$ 秩不足（奇异不可逆），求逆直接触发 `NaN` 崩溃。
>    - **体素过大**（如 `10 m`）：几何细节被完全抹平，精度急剧下降。
>    - **经验法则**：体素边长通常取平均点间距的 5–10 倍，保证每个有效体素至少包含 5–10 个点。16 线机械雷达（**VLP-16**）一般设 **1–2 m**；点云更密集的半固态雷达（**Livox Mid-360**）一般设 **0.5–1 m**。
> 3. **GICP 稀疏点云协方差失真**：在远处稀疏点云区域，$k$ 近邻跨度大，容易跨越不同物体边界拟合出错误的法向量与协方差，此时精度反而不如基础 Point-to-Point ICP，需按距离自适应增大 $k$ 或降权。

---

## 4. 经典激光 SLAM 框架速览

| 框架 | 核心架构与算法亮点 | 主要局限 |
| :--- | :--- | :--- |
| **LOAM (2014)** | 双线程分工：高频前端（~10 Hz）做特征配准求里程计；低频后端（~1 Hz）将点云匹配到全局子地图做高精度精修 | 无回环检测模块，长距离运行存在累积漂移 |
| **LeGO-LOAM (2018)** | 面向地面车辆轻量化：先分割地面点约束 $(z, \text{roll}, \text{pitch})$，再聚类剔除杂点并提取特征，**加入回环检测** | 依赖明显地面特征，不适用于无人机等 6-DOF 剧烈俯仰场景 |
| **Cartographer** | 工程化极强（不依赖 PCL/g2o）：前端 scan-to-submap 匹配（概率栅格 `hit`/`miss` 更新）；后端采用**分支定界（Branch-and-Bound）+ DFS** 实现多分辨率栅格全局回环搜索 | 3D 模式下内存与计算开销较大 |

---

## 5. 本日验收自测与解析

> [!question]- Q1：Point-to-Point ICP 算出 $R = UV^T$ 后，为什么必须检查 $\det(UV^T)$ 的正负？不检查会导致什么错误？
> 正交矩阵的行列式可能是 $+1$（纯旋转）或 $-1$（包含镜像反射的瑕旋转），而 $SO(3)$ 严格要求 $\det(R) = +1$。当点云噪声较大或近似共面退化时，SVD 直接算出的 $UV^T$ 可能满足 $\det(UV^T) = -1$。若不做符号修正，几何上等价于将点云按某个平面做镜像翻转（右手系变成左手系），导致解算出的位姿与建图完全错乱。

> [!question]- Q2：在 VLP-16 上运行 NDT 时将体素分辨率设为 `0.15 m` 导致程序报 `NaN` 崩溃的原因是什么？换用 Livox Mid-360 后体素大小通常如何调整？
> NDT 需要在每个体素内统计足够多的点（通常至少 5–10 个）来计算协方差矩阵 $\Sigma_k$。VLP-16 垂直线束较疏，体素设成 `0.15 m` 过小会导致大量体素内仅有 1–2 个点（或共线点），算出的 $3\times 3$ 协方差矩阵 $\Sigma_k$ 秩不足、奇异不可逆，计算马氏距离对 $\Sigma_k$ 求逆时触发除零错误并产生 `NaN`。
> - **VLP-16** 典型体素大小为 **1–2 m**；
> - 换用近距点云密度更高的 **Livox Mid-360** 后，体素可调小至 **0.5–1 m**，在保证矩阵满秩的同时保留更精细的几何边缘。

> [!question]- Q3：为什么 GICP 在远处稀疏点云上的配准精度有时反而不如基础的 Point-to-Point ICP？
> GICP 依赖每个点的 $k$ 近邻拟合局部平面并构造局部协方差矩阵。在远处稀疏点云区域，相邻点之间的物理跨度很大，$k$ 近邻往往会跨过不同物体边界（如将树枝、墙角与地面点混在一起拟合），导致算出的局部法向量与协方差矩阵严重失真，优化时将点云往错误法向拉扯；而基础 Point-to-Point ICP 只衡量欧氏距离、不依赖局部表面拟合，反而不受法线估计失真的拖累。
