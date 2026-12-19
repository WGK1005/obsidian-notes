---
title: SLAM 理论基础 Day 10 - 因子图、MAP 到非线性最小二乘与 GN / LM 优化
date: 2026-12-17
tags:
  - SLAM
  - 后端优化
  - 因子图
  - MAP
  - 非线性最小二乘
  - 高斯牛顿
  - LM算法
status: completed
prev: "[[DAY9 - PnP 问题深入]]"
next: "[[DAY11 - 稀疏线性代数、舒尔补与边缘化]]"
---

> [!abstract] 本日核心目标
> 1. 理解**后端图优化**相对滤波法（ESKF）的核心价值，掌握**因子图（Factor Graph）**的二分图结构、先验因子与天然稀疏性。
> 2. 结合 **1 维直觉算例**与**多维严格推导**，彻底吃透从 **MAP（最大后验估计）** 到**加权非线性最小二乘**的完整转换链路。
> 3. 理解信息矩阵 $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$ 在置信度加权、跨传感器量纲统一及白化中的作用。
> 4. 掌握从一阶切线近似到**正规方程 $\boldsymbol{H}\Delta\boldsymbol{x} = \boldsymbol{b}$** 的推导，以及 **LM 算法**通过阻尼因子 $\lambda$ 和比例因子 $\rho$ 兼顾正定性与稳健收敛的机制。

---

## 1. 滤波 vs 图优化 & 因子图结构

### 1.1 为什么后端需要图优化？

| 维度 | 滤波法（如 ESKF / FAST-LIO） | 图优化 / 因子图法（如 ORB-SLAM3 BA / LIO-SAM / GTSAM） |
| :--- | :--- | :--- |
| **状态维护** | 马尔可夫假设：只保留当前时刻状态及协方差，旧位姿边缘化丢弃 | 保留滑窗或全局历史关键帧位姿及路标点，统一联合优化 |
| **算力开销** | 单步开销恒定、实时性极高（适合高频里程计） | 变量随时间增长，需依赖**稀疏结构**与滑动窗口控制规模 |
| **历史修正** | 早期线性化误差一旦固化，很难回头修正 | 触发**回环检测**时可将累积偏差均匀分摊修正到整条历史轨迹 |

### 1.2 因子图（Factor Graph）

因子图是一种**二分图**，连线只出现在不同类别的节点之间：
- **变量节点（圆圈 `○`）**：待优化的未知状态，如关键帧位姿 $\boldsymbol{x}_i$、三维路标点 $\boldsymbol{l}_j$、速度及 IMU 零偏。
- **因子节点（方块 `■`）**：传感器观测或先验约束对应的局部概率函数 $\phi_k(\mathcal{X}_k)$，仅与参与本次测量的变量相连。

```text
  [■ 先验因子 φ_0]
         │
         ▼
       ( x_0 ) ──[■ 里程计/预积分 φ_1]── ( x_1 ) ──[■ 里程计/预积分 φ_2]── ( x_2 )
         │  ▲                              │                                │
         │  └────────────────────[■ 回环约束因子 φ_loop]────────────────────┘
         │                                 │
         └───[■ 重投影 φ_3]─── ( l_1 ) ────┴───[■ 重投影 φ_4]
                              (路标点)
```

- **联合概率分解**：$p(\mathcal{X}, \mathcal{Z}) \propto \prod_k \phi_k(\mathcal{X}_k)$，整张图拆解为局部小因子的连乘。
- **天然稀疏性**：绝大多数节点间无直接连线，构造出的雅可比与海森矩阵绝大部分元素为零，是后端高效求解的前提。

> [!info] 为什么要给初始帧挂“先验因子 $\phi_0$”？
> 如果整张图只有相对约束（里程计、重投影、回环），把整条轨迹和地图整体平移旋转，所有相对误差完全不变（规范自由度 / Gauge Freedom）。在 $\boldsymbol{x}_0$ 上挂载高置信度的先验因子，才能钉死全局世界坐标系原点。

---

## 2. 先建立直觉：1 维小车算例

假设小车停在未知位置 $x_1$，两个传感器各报了一个读数：
- **轮子里程计**：报 $10\text{ m}$，易打滑误差大（标准差 $\sigma_1 = 2$，方差 $\sigma_1^2 = 4$），残差 $e_1 = x_1 - 10$。
- **激光雷达**：报 $12\text{ m}$，测量较准（标准差 $\sigma_2 = 1$，方差 $\sigma_2^2 = 1$），残差 $e_2 = x_1 - 12$。

把两条高斯分布相乘求最大概率：

$$p \propto e^{-\frac{1}{2}\frac{(x_1 - 10)^2}{4}} \cdot e^{-\frac{1}{2}\frac{(x_1 - 12)^2}{1}} = e^{-\frac{1}{2}\left[\frac{(x_1 - 10)^2}{4} + \frac{(x_1 - 12)^2}{1}\right]}$$

取负对数 $-\ln(\cdot)$，最大化概率等价于最小化**以方差倒数为权重**的平方和：

$$\min_{x_1} \;\; \frac{1}{2}\left[\frac{1}{4}(x_1 - 10)^2 + 1 \cdot (x_1 - 12)^2\right]$$

求导置零：$\frac{1}{4}(x_1 - 10) + (x_1 - 12) = 0 \implies 1.25 x_1 = 14.5 \implies x_1 = \mathbf{11.6\text{ m}}$。

- 离激光雷达（$12\text{ m}$）差 $0.4\text{ m}$，离里程计（$10\text{ m}$）差 $1.6\text{ m}$——恰好按 $1 : 4$ 的信任比例分配误差。

### 1 维中看清公式符号对应

| 1 维小车例子中的含义 | 多维 SLAM 后端正式符号 |
| :--- | :--- |
| 传感器读数与猜测位置之差（$x_1 - 10$） | 残差 $\boldsymbol{e}_k$ |
| 谁更准谁话语权大（$\frac{1}{4}$ vs $1$） | 信息矩阵 $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$ |
| 弯曲线在当前脚下的斜率（导数） | 雅可比矩阵 $\boldsymbol{J}_k$ |
| “先当成直的”解出的下一步 | 高斯-牛顿正规方程 $\boldsymbol{H}\Delta\boldsymbol{x} = \boldsymbol{b}$ |
| 怕迈大步摔沟里拴上的缰绳 | LM 阻尼因子 $\lambda$：$(\boldsymbol{H} + \lambda\boldsymbol{I})\Delta\boldsymbol{x} = \boldsymbol{b}$ |

---

## 3. 核心推导 1：从 MAP 到加权非线性最小二乘

### 3.1 四步严格推导

1. **贝叶斯公式（舍去与 $\mathcal{X}$ 无关的分母 $p(\mathcal{Z})$）**：
   $$\mathcal{X}^*_{\text{MAP}} = \arg\max_{\mathcal{X}} \; p(\mathcal{X} \mid \mathcal{Z}) = \arg\max_{\mathcal{X}} \; \underbrace{p(\mathcal{Z} \mid \mathcal{X})}_{\text{似然}} \cdot \underbrace{p(\mathcal{X})}_{\text{先验}}$$
   （若先验 $p(\mathcal{X})$ 为均匀分布常数，则退化为**最大似然估计 MLE**。）
2. **因子条件独立拆成连乘**（将先验 $p(\boldsymbol{x}_0)$ 视作第 $0$ 个因子）：
   $$\mathcal{X}^*_{\text{MAP}} = \arg\max_{\mathcal{X}} \; \prod_{k=0}^{m} p(\boldsymbol{z}_k \mid \mathcal{X}_k)$$
3. **代入多元高斯噪声模型**：
   设残差 $\boldsymbol{e}_k(\mathcal{X}_k) = \boldsymbol{z}_k - h_k(\mathcal{X}_k)$，噪声服从 $\mathcal{N}(\boldsymbol{0}, \Sigma_k)$（维度 $d_k$）：
   $$p(\boldsymbol{z}_k \mid \mathcal{X}_k) = \frac{1}{\sqrt{(2\pi)^{d_k}\vert{}\Sigma_k\vert{}}} \exp\!\left(-\frac{1}{2}\boldsymbol{e}_k^T \Sigma_k^{-1} \boldsymbol{e}_k\right)$$
4. **取负对数 $-\ln(\cdot)$**（单调递减函数，连乘变求和，舍去常数项），定义**信息矩阵** $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$：
   $$\boxed{\mathcal{X}^*_{\text{MAP}} = \arg\min_{\mathcal{X}} \; \frac{1}{2} \sum_{k=0}^{m} \boldsymbol{e}_k(\mathcal{X}_k)^T \boldsymbol{\Omega}_k \boldsymbol{e}_k(\mathcal{X}_k) = \arg\min_{\mathcal{X}} \; \frac{1}{2} \sum_{k=0}^{m} \Vert{}\boldsymbol{e}_k(\mathcal{X}_k)\Vert{}_{\Sigma_k}^2}$$

### 3.2 信息矩阵 $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$ 的三大作用

1. **置信度权重**：方差大（不可靠）$\to$ 信息矩阵小、话语权低；方差小（高精度）$\to$ 信息矩阵大、优先满足该约束。
2. **跨传感器量纲统一**：像素（px）、米（m）、弧度（rad）无法直接相加；乘上单位为对应平方倒数的 $\boldsymbol{\Omega}_k$ 后，每一项（马氏距离平方）都变为**无量纲纯标量**。
3. **白化视角（Whitening）**：对正定信息矩阵做 Cholesky 分解 $\boldsymbol{\Omega}_k = \boldsymbol{L}_k\boldsymbol{L}_k^T$（或取对称平方根 $\boldsymbol{W}_k = \Sigma_k^{-1/2}$），令白化残差 $\tilde{\boldsymbol{e}}_k = \boldsymbol{L}_k^T \boldsymbol{e}_k$，目标函数即化为标准无加权最小二乘 $\frac{1}{2}\sum_k \Vert{}\tilde{\boldsymbol{e}}_k\Vert{}_2^2$（GTSAM 底层即基于平方根信息矩阵）。

---

## 4. 核心推导 2：求解非线性最小二乘（GN 与 LM）

由于透视投影、旋转矩阵等观测函数通常非线性，直接求导置零无闭式解，工程上采用局部线性化迭代：$\boldsymbol{x} \leftarrow \boldsymbol{x} \boxplus \Delta\boldsymbol{x}$。

### 4.1 从 1 维切线展开看清 $\boldsymbol{H}$ 和 $\boldsymbol{b}$ 的由来

设 1 维目标函数 $F(x) = \frac{1}{2}\omega e(x)^2$（乘 $\frac{1}{2}$ 是为了求导时约掉平方掉下来的 $2$）。在当前位置画切线 $e(x + \Delta x) \approx e + J\Delta x$，代入展开：

$$F(x + \Delta x) \approx \frac{1}{2}\omega(e + J\Delta x)^2 = \frac{1}{2}\omega e^2 + (\omega J e)\Delta x + \frac{1}{2}(\omega J^2)\Delta x^2$$

对 $\Delta x$ 求导并令其为 $0$：

$$\omega J e + \omega J^2 \Delta x = 0 \implies \underbrace{(J \cdot \omega \cdot J)}_{H}\Delta x = \underbrace{-J \cdot \omega \cdot e}_{b \,=\, -g}$$

- **$b$ 的真实身份**：$J \omega e$ 正是 $F(x)$ 的一阶导数（**梯度 $g$**），所以 **$b = -g$（最陡下坡方向）**。
- **用小车算例验算 GN**：取离谱初值 $x = 0$（$e_1 = -10, e_2 = -12, J_1 = J_2 = 1$）：
  - $H = 1 \cdot \frac{1}{4} \cdot 1 + 1 \cdot 1 \cdot 1 = 1.25$
  - $b = -\big(\frac{1}{4}(-10) + 1(-12)\big) = 14.5$
  - $\Delta x = 14.5 / 1.25 = 11.6 \implies x_{\text{new}} = 0 + 11.6 = 11.6\text{ m}$（因本题本身为线性，一步直达精确解）。

### 4.2 多维高斯-牛顿法（Gauss-Newton, GN）

不对总标量目标做二阶展开，而是先对每个残差向量做一阶泰勒展开 $\boldsymbol{e}_k(\boldsymbol{x} \boxplus \Delta\boldsymbol{x}) \approx \boldsymbol{e}_k + \boldsymbol{J}_k \Delta\boldsymbol{x}$（$\boldsymbol{J}_k = \frac{\partial \boldsymbol{e}_k}{\partial \delta\boldsymbol{x}}$），代入总代价 $F(\boldsymbol{x}) = \frac{1}{2}\sum_k \boldsymbol{e}_k^T\boldsymbol{\Omega}_k\boldsymbol{e}_k$ 展开并对 $\Delta\boldsymbol{x}$ 求导置零，得**正规方程（Normal Equation）**：

$$\boxed{\underbrace{\left(\sum_{k} \boldsymbol{J}_k^T \boldsymbol{\Omega}_k \boldsymbol{J}_k\right)}_{\boldsymbol{H}} \Delta\boldsymbol{x} = \underbrace{-\sum_{k} \boldsymbol{J}_k^T \boldsymbol{\Omega}_k \boldsymbol{e}_k}_{\boldsymbol{b} \,=\, -\boldsymbol{g}}}$$

- **优势**：仅需一阶雅可比 $\boldsymbol{J}_k$ 即可构造近似海森矩阵 $\boldsymbol{H}$，避免牛顿法昂贵的二阶残差导数计算；且对任意向量 $\boldsymbol{v}$ 均有 $\boldsymbol{v}^T\boldsymbol{H}\boldsymbol{v} = \sum_k (\boldsymbol{J}_k\boldsymbol{v})^T\boldsymbol{\Omega}_k(\boldsymbol{J}_k\boldsymbol{v}) \ge 0$，**天然半正定**。
- **两大缺陷**：
  1. **奇异 / 病态不可逆**：$\boldsymbol{H}$ 仅保证半正定；在退化场景（如长走廊、纯旋转）下 $\boldsymbol{J}$ 秩不足，$\boldsymbol{H}$ 不可逆，直接求解会崩溃或数值爆炸。
  2. **步长失控**：线性近似只在局部有效，步长 $\Delta\boldsymbol{x}$ 迈得过大可能跨过谷底，导致更新后代价不降反升而发散。

### 4.3 列文伯格-马夸尔特法（LM）：现代 SLAM 后端默认主力

在正规方程左侧加入**阻尼因子 $\lambda > 0$**（信赖域思想）：

$$\boxed{(\boldsymbol{H} + \lambda \boldsymbol{I})\,\Delta\boldsymbol{x} = \boldsymbol{b}}$$

（Marquardt 改进版常将 $\boldsymbol{I}$ 替换为对角缩放阵 $\boldsymbol{D}^T\boldsymbol{D}$，如 $\operatorname{diag}(\boldsymbol{H})$，以平衡不同量纲变量。）

#### 1 维数值直觉：为何 $\lambda$ 变大就变成“小碎步下坡”？
设某步 $H = 2$，梯度 $g = 6 \implies b = -g = -6$：
- **$\lambda = 0.01$（放松缰绳）**：$(2 + 0.01)\Delta x = -6 \implies \Delta x \approx -2.99$，近似纯 GN（$-6/2 = -3$），大步冲向谷底。
- **$\lambda = 100$（勒紧缰绳）**：$(2 + 100)\Delta x = -6 \implies \Delta x \approx -0.059$，$H$ 被淹没，方程退化为 $\Delta\boldsymbol{x} \approx -\frac{1}{\lambda}\boldsymbol{g}$——**方向拉回纯负梯度下坡、步长自动缩为碎步**，且即使 $H = 0$，分母仍为 $\lambda > 0$，**严格正定可逆**。

#### 比例因子 $\rho$ 动态调节规则

$$\rho = \frac{\text{实际下降量}}{\text{近似模型预测下降量}} = \frac{F(\boldsymbol{x}) - F(\boldsymbol{x} \boxplus \Delta\boldsymbol{x})}{\frac{1}{2}\Delta\boldsymbol{x}^T(\lambda\Delta\boldsymbol{x} + \boldsymbol{b})}$$

- **若 $\rho > 0$（代价确实下降，局部近似靠谱）**：**接受**更新 $\boldsymbol{x} \leftarrow \boldsymbol{x} \boxplus \Delta\boldsymbol{x}$，并**减小 $\lambda$**（放大信赖域，下一步更偏向 GN 加速收敛）。
- **若 $\rho \le 0$（迈大了，代价不降反升）**：**拒绝**本次更新，原地不动，并**增大 $\lambda$**（缩小信赖域，下一步偏向小步梯度下降重试）。

### 4.4 四种无约束优化方法对比

| 算法 | 迭代方程 / 策略 | 正定性保证 | 计算代价与收敛速度 | 核心优缺点 |
| :--- | :--- | :--- | :--- | :--- |
| **最速下降法 (GD)** | $\Delta\boldsymbol{x} = -\alpha\boldsymbol{g}$ | 无需矩阵分解 | 单步极快；收敛极慢 | 稳健简单，但在狭长山谷处易之字形震荡 |
| **牛顿法** | $\boldsymbol{H}_F\Delta\boldsymbol{x} = -\boldsymbol{g}$ | 不保证正定 | 需计算二阶海森，开销大；局部二次收敛 | 收敛最快，但易冲向鞍点且实现复杂 |
| **高斯-牛顿法 (GN)** | $\boldsymbol{H}\Delta\boldsymbol{x} = \boldsymbol{b}$ | 仅半正定（可能奇异） | 仅需一阶雅可比；局部收敛快 | 结构极简，但退化或步长过大时易崩溃发散 |
| **LM 算法** | $(\boldsymbol{H} + \lambda\boldsymbol{I})\Delta\boldsymbol{x} = \boldsymbol{b}$ | **严格正定可逆**（$\lambda > 0$） | 多一次阻尼调节与试探；兼顾稳健与速度 | Ceres / g2o / GTSAM 普遍采用的默认主力 |

---

## 5. 衔接前三阶段与鲁棒核函数

1. **流形上的广义加法 $\boxplus$ 与右扰动雅可比**：
   包含 $SO(3)/SE(3)$ 时不能直接执行 `x += dx`，需用 Day 02 的右扰动更新与求导：
   $$\boldsymbol{T} \leftarrow \boldsymbol{T}\exp(\Delta\boldsymbol{\xi}^\wedge), \qquad \boldsymbol{J}_k = \left.\frac{\partial \boldsymbol{e}_k(\boldsymbol{T}\exp(\delta\boldsymbol{\xi}^\wedge))}{\partial \delta\boldsymbol{\xi}}\right|_{\delta\boldsymbol{\xi}=\boldsymbol{0}}$$
2. **鲁棒核函数（Robust Kernel）**：
   纯最小二乘对大误差敏感（误差放大 10 倍，平方代价暴增 100 倍）。若混入误匹配或错误回环（外点），整张地图会被严重拉歪。工程上在残差平方外层套**鲁棒核函数** $\rho(\cdot)$（如 **Huber 核**：小误差保持二次、大误差退化为线性；**Cauchy 核**：对极端外点压制更强），相当于自动降低疑似外点的权重。

> [!tip] 读 Ceres / g2o / GTSAM 源码的主线心法
> 后端求解器每一轮迭代本质上只干三件事：**遍历所有因子算残差 $\boldsymbol{e}_k$ 与雅可比 $\boldsymbol{J}_k$ $\to$ 累加 $\boldsymbol{H}$ 与 $\boldsymbol{b}$ $\to$ 求解 $(\boldsymbol{H} + \lambda\boldsymbol{I})\Delta\boldsymbol{x} = \boldsymbol{b}$ 并依据 $\rho$ 调整 $\lambda$**。

---

## 6. 本日验收自测与解析

> [!question]- Q1：为什么从 MAP 推导出的加权最小二乘里，权重矩阵是协方差的逆 $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$ 而不是 $\Sigma_k$？
> 1. **置信度直觉**：方差（协方差）越大代表传感器噪声越重、越不可靠，取逆后权重变小，在联合优化中的话语权相应降低；高精度传感器协方差极小，取逆后权重极大，优化会优先贴合它的观测。
> 2. **量纲统一**：不同传感器残差单位不同（视觉为 px、激光为 m、角度为 rad），无法直接相加；乘上单位为对应平方倒数的 $\boldsymbol{\Omega}_k = \Sigma_k^{-1}$ 后，每项马氏距离平方 $\boldsymbol{e}_k^T\boldsymbol{\Omega}_k\boldsymbol{e}_k$ 都化为无量纲标量，使多传感器紧耦合联合优化在数学上合法。

> [!question]- Q2：GN 存在哪两个容易崩溃或发散的缺陷？LM 算法是如何通过 $\lambda$ 和 $\rho$ 同时修补的？
> - **GN 缺陷**：① $\boldsymbol{H} = \sum \boldsymbol{J}_k^T\boldsymbol{\Omega}_k\boldsymbol{J}_k$ 仅半正定，退化场景下矩阵奇异不可逆导致崩溃；② 线性近似仅在局部成立，步长过大可能跨过谷底使代价不降反升。
> - **LM 修补**：引入阻尼项 $(\boldsymbol{H} + \lambda\boldsymbol{I})\Delta\boldsymbol{x} = \boldsymbol{b}$（$\lambda > 0$）使左侧矩阵严格正定可逆；每步试探计算比例因子 $\rho$——若 $\rho > 0$（代价真下降）则接受更新并减小 $\lambda$（偏向 GN 快收敛），若 $\rho \le 0$（代价上升）则拒绝更新并增大 $\lambda$（退化为 $\Delta\boldsymbol{x} \approx -\frac{1}{\lambda}\boldsymbol{g}$ 的小步梯度下降重试）。

> [!question]- Q3：后端位姿图中混入一条错误回环约束时，为什么纯最小二乘会严重拉歪地图？工程上如何防御？
> 纯最小二乘隐含高斯噪声假设，代价函数对残差取平方，一条误差放大 10 倍的外点会产生 100 倍的惩罚代价和极大梯度，迫使优化器牺牲大量正确里程计约束去迁就错误回环，从而扭曲整张地图。工程上通常在残差项外层引入**鲁棒核函数**（如 Huber、Cauchy 核）降低大残差的增长斜率，从机制上削弱外点权重；同时配合回环一致性检验（如 PCM、Switchable Constraints 等）。
