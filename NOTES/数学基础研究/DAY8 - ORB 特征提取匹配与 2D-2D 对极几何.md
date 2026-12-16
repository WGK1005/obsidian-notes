---
title: SLAM 理论基础 Day 08 - ORB 特征提取匹配与 2D-2D 对极几何
date: 2026-12-15
tags:
  - SLAM
  - 视觉SLAM
  - 视觉里程计
  - ORB特征
  - 对极几何
  - 本质矩阵
status: completed
prev: "[[DAY7 - 相机成像模型、镜头畸变与张正友标定法]]"
next: "[[SLAM_Day09_PnP问题深入]]"
---

> [!abstract] 本日核心目标
> 1. 掌握图像特征点的组成与 **ORB（Oriented FAST + Steered BRIEF）** 解决尺度不变性、旋转不变性与二进制极速匹配的工程机制。
> 2. 理解 **2D-2D 对极几何**的四大核心几何概念（基线、极平面、极点、极线）及其将匹配搜索降维为一维极线的价值。
> 3. 不跳步手推**本质矩阵 $\boldsymbol{E}$** 与**基础矩阵 $\boldsymbol{F}$** 的对极约束方程，明确二者的自由度差异。
> 4. 掌握单目 2D-2D 求解的**尺度不确定性**以及**纯旋转退化**、**共面退化**的工程应对策略。

---

## 1. ORB 特征提取与匹配

特征点法视觉里程计（VO）通过提取具有代表性的图像局部特征作为路标（Landmark），解决帧间数据关联与运动估计问题。理想特征点需满足**可重复性、可区别性、高效率、本地性**四大要求，由**关键点（Keypoint）**和**描述子（Descriptor）**两部分构成。

### 1.1 关键点：Oriented FAST

- **原始 FAST 角点检测**：
  - 以像素 $p$ 为中心、半径为 3 的圆周上选取 16 个像素点；若圆周上有连续 $N$ 个点（如 $N=12$，即 FAST-12）的亮度全部显著大于 $I_p + T$ 或小于 $I_p - T$，则判定为角点。
  - **加速预筛选**：FAST-12 先检测圆周上 1、5、9、13 四个正交方向像素，若不足 3 个满足亮度阈值则直接剔除。
- **ORB 的三大工程改进**：
  1. **非极大值抑制（NMS）**：在局部邻域内仅保留响应值最大的角点，防止特征点扎堆分布不均。
  2. **尺度不变性**：构建多尺度**图像金字塔**，在不同分辨率层级上分别检测角点。
  3. **旋转不变性（灰度质心法）**：在局部图像块 $B$ 内计算像素灰度加权质心 $C = \left(\frac{m_{10}}{m_{00}}, \frac{m_{01}}{m_{00}}\right)$，连接几何中心 $O$ 与质心 $C$ 的向量方向 $\theta = \operatorname{atan2}(m_{01}, m_{10})$ 即定义为关键点主方向。

### 1.2 描述子：Steered BRIEF

- **BRIEF 二进制编码**：在关键点邻域内按固定模式选取 $n$ 对点（如 128 或 256 对），比较每对像素的灰度大小（$I(p_i) > I(q_i)$ 记 `1`，否则记 `0`），拼接为二进制比特串。
- **旋转不变性（Steered BRIEF）**：利用灰度质心法求出的主方向 $\theta$，先将采样点对旋转对齐到主方向后再做灰度比较，使描述子具备旋转不变性。
- **极速匹配度量**：二进制描述子使用**汉明距离（Hamming Distance）**衡量相似度（统计两串二进制按位异或 `XOR` 后 `1` 的个数），CPU 单指令即可完成，速度远超 SIFT/SURF 的浮点欧氏距离。

### 1.3 特征匹配方法

- **暴力匹配（Brute-Force）**：逐一计算当前帧每个特征点与参考帧所有特征点的汉明距离，排序取最近邻（常辅以比率测试剔除歧义匹配）；特征点数量庞大时计算开销较高。
- **FLANN（快速近似最近邻）**：通过构建检索索引树加速大规模特征匹配。

---

## 2. 2D-2D 对极几何（Epipolar Geometry）

当仅有两帧单目图像（无 3D 地图点与深度图）时，需通过匹配像素对 $(p_1, p_2)$ 利用对极几何恢复两帧间的相机运动 $(\boldsymbol{R}, \boldsymbol{t})$：

```text
                三维空间点 P
                  /      \
                 /        \
        像素 p1 /          \ 像素 p2
    ───────────●────────────●───────────   <-- 极线 l1, l2（极平面与像平面的交线）
     像平面1  / \          / \  像平面2
             /   e1      e2   \            <-- 极点 e1, e2（基线与像平面的交点）
            O1 ─────────────── O2          <-- 基线 Baseline（两相机光心连线）
```

- **基线（Baseline）**：连接两帧相机光心 $O_1, O_2$ 的线段。
- **极平面（Epipolar Plane）**：由空间点 $P$ 与两光心 $O_1, O_2$ 共同确定的平面。
- **极点（Epipoles $e_1, e_2$）**：基线 $O_1 O_2$ 与两个成像平面的交点。
- **极线（Epipolar Lines $l_1, l_2$）**：极平面与两个成像平面的交线。

> [!tip] 对极几何的搜索降维价值
> 第一帧看到像素 $p_1$ 时，空间点 $P$ 位于射线 $O_1 p_1$ 上；该射线投影到第二帧成像平面上即为极线 $l_2$。因此在第二帧搜索匹配点时，范围从整个 2D 图像平面压缩到了 1D 极线上。

---

## 3. 核心手推：本质矩阵 $\boldsymbol{E}$ 与基础矩阵 $\boldsymbol{F}$

设空间点 $P$ 在两帧相机系下的坐标为 $\boldsymbol{P}_{c1}, \boldsymbol{P}_{c2}$，相机内参为 $\boldsymbol{K}$，像素齐次坐标为 $\boldsymbol{p}_1, \boldsymbol{p}_2$：

1. **两帧相机系刚体变换**：
   $$\boldsymbol{P}_{c2} = \boldsymbol{R}\boldsymbol{P}_{c1} + \boldsymbol{t}$$
2. **引入归一化平面坐标**（令 $\boldsymbol{x}_1 = \boldsymbol{K}^{-1}\boldsymbol{p}_1, \; \boldsymbol{x}_2 = \boldsymbol{K}^{-1}\boldsymbol{p}_2$，深度为 $s_1, s_2 > 0$）：
   $$s_2 \boldsymbol{x}_2 = s_1 \boldsymbol{R}\boldsymbol{x}_1 + \boldsymbol{t}$$
3. **两边同时左乘 $\boldsymbol{t}^\wedge$**（利用向量与自身叉乘为零 $\boldsymbol{t}^\wedge\boldsymbol{t} = \boldsymbol{0}$ 消去平移项）：
   $$s_2 \boldsymbol{t}^\wedge \boldsymbol{x}_2 = s_1 \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{x}_1 + \underbrace{\boldsymbol{t}^\wedge\boldsymbol{t}}_{=\,\boldsymbol{0}}$$
4. **两边同时左乘 $\boldsymbol{x}_2^T$**（因 $\boldsymbol{t}^\wedge\boldsymbol{x}_2 = \boldsymbol{t}\times\boldsymbol{x}_2$ 垂直于 $\boldsymbol{x}_2$，点乘为零）：
   $$s_2 \underbrace{\boldsymbol{x}_2^T \boldsymbol{t}^\wedge \boldsymbol{x}_2}_{=\,0} = s_1 \boldsymbol{x}_2^T \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{x}_1 \implies \boldsymbol{x}_2^T \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{x}_1 = 0$$
5. **代回像素坐标得对极约束**：
   $$\boldsymbol{p}_2^T \boldsymbol{K}^{-T} \underbrace{\boldsymbol{t}^\wedge \boldsymbol{R}}_{\boldsymbol{E}} \boldsymbol{K}^{-1} \boldsymbol{p}_1 = 0 \qquad \Longleftrightarrow \qquad \boldsymbol{p}_2^T \underbrace{\boldsymbol{K}^{-T}\boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{K}^{-1}}_{\boldsymbol{F}} \boldsymbol{p}_1 = 0$$

### 本质矩阵 $\boldsymbol{E}$ vs 基础矩阵 $\boldsymbol{F}$ 对比

| 矩阵 | 定义式 | 作用平面 | 自由度（DOF） | 自由度来源说明 |
| :--- | :--- | :--- | :---: | :--- |
| **本质矩阵 $\boldsymbol{E}$** | $\boldsymbol{E} = \boldsymbol{t}^\wedge\boldsymbol{R}$ | 归一化图像平面（需已知内参 $\boldsymbol{K}$） | **5** | 旋转 3 + 平移 3 - 整体尺度 1（内在性质：奇异值为 $[\sigma, \sigma, 0]^T$） |
| **基础矩阵 $\boldsymbol{F}$** | $\boldsymbol{F} = \boldsymbol{K}^{-T}\boldsymbol{E}\boldsymbol{K}^{-1}$ | 像素平面（无需内参） | **7** | $3\times 3$ 矩阵 9 元素 - 尺度 1 - 行列式为 0 约束 1 |

---

## 4. 八点法、尺度不确定性与退化情况

工程上常用**八点法（8-Point Algorithm）**将 $\boldsymbol{E}$ 的 9 个元素拉成向量，利用 8 对匹配点构建线性方程组并通过 SVD 求解 $\boldsymbol{E}$，再对 $\boldsymbol{E}$ 做 SVD 分解恢复 $(\boldsymbol{R}, \boldsymbol{t})$（从 4 组候选解中选取使三角化 3D 点在两相机前深度均 $>0$ 的唯一物理正确解）。

> [!danger] 单目 2D-2D 三大工程陷阱
> 1. **尺度不确定性（Scale Ambiguity）**：对极约束 $\boldsymbol{x}_2^T\boldsymbol{t}^\wedge\boldsymbol{R}\boldsymbol{x}_1 = 0$ 对平移向量 $\boldsymbol{t}$ 的任意非零倍数缩放 $k\boldsymbol{t}$ 均成立，因此单目对极几何求出的 $\boldsymbol{t}$ 只能归一化为单位长度，无法恢复真实物理米制尺度。
> 2. **纯旋转退化**：若相机仅在原地旋转而无平移（$\boldsymbol{t} = \boldsymbol{0}$），则 $\boldsymbol{E} = \boldsymbol{t}^\wedge\boldsymbol{R} = \boldsymbol{0}$，对极约束恒为 $0$，无法求解位姿且无法三角化深度。单目初始化时必须保证有足够的侧向平移基线。
> 3. **共面退化**：当所有匹配特征点位于同一物理平面（如正对墙面或地面）时，本质矩阵自由度退化导致求解不稳定，此时需改用**单应矩阵 $\boldsymbol{H}$** 恢复运动（ORB-SLAM 初始化阶段会同时计算 $\boldsymbol{F}$ 与 $\boldsymbol{H}$ 并根据重投影评分自动择优）。

---

## 5. 本日验收自测与解析

> [!question]- Q1：ORB 特征分别用什么方法保证尺度不变性与旋转不变性？BRIEF 描述子在匹配计算上有什么性能优势？
> - **尺度不变性**：构建多层级**图像金字塔**，在不同缩放分辨率的图像上提取角点。
> - **旋转不变性**：通过**灰度质心法**计算关键点邻域的主方向 $\theta$，并将 BRIEF 的采样点对旋转对齐到该主方向后再做灰度比较（Steered BRIEF）。
> - **BRIEF 匹配优势**：描述子为紧凑的二进制比特串，内存占用极低；计算两特征点距离时直接对二进制串做按位异或（`XOR`）并统计 `1` 的个数（**汉明距离**），硬件指令级执行，速度远快于浮点向量的欧氏距离计算。

> [!question]- Q2：为什么单目相机仅靠两帧对极几何算出的平移向量 $\boldsymbol{t}$ 存在尺度不确定性？
> 在对极约束 $\boldsymbol{x}_2^T \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{x}_1 = 0$ 中，等式右侧恒为 $0$。将真实平移向量 $\boldsymbol{t}$ 乘以任意非零标量因子 $k$ 得到 $k\boldsymbol{t}$ 后，约束方程 $k(\boldsymbol{x}_2^T \boldsymbol{t}^\wedge \boldsymbol{R}\boldsymbol{x}_1) = 0$ 依然严格成立。几何上，将相机基线与场景三维结构同时放大或缩小 $k$ 倍，在两张成像平面上的像素投影位置完全一致，因此单凭图像无法确定 $\boldsymbol{t}$ 的真实模长。

> [!question]- Q3：单目视觉里程计初始化时，若相机原地纯旋转（$\boldsymbol{t}=\boldsymbol{0}$），为什么用本质矩阵 $\boldsymbol{E}$ 会失败？
> 当相机纯旋转时，平移向量 $\boldsymbol{t} = \boldsymbol{0}$，导致反对称矩阵 $\boldsymbol{t}^\wedge = \boldsymbol{0}$，进而使本质矩阵 $\boldsymbol{E} = \boldsymbol{t}^\wedge\boldsymbol{R} \equiv \boldsymbol{0}$。此时对极约束退化为无意义的恒等式，八点法线性方程组系数矩阵全零退化，无法从 $\boldsymbol{E}$ 中分解出有效的运动与基线，也无法通过三角化计算特征点深度。
