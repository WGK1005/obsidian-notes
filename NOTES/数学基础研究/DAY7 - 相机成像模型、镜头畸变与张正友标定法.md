---
title: SLAM 理论基础 Day 07 - 相机成像模型、镜头畸变与张正友标定法
date: 2026-12-15
tags:
  - SLAM
  - 视觉SLAM
  - 相机模型
  - 镜头畸变
  - 相机标定
  - 单应矩阵
status: completed
prev: "[[DAY6 - 点云预处理、3D-3D 配准与激光 SLAM 框架]]"
next: "[[DAY8 - ORB 特征提取匹配与 2D-2D 对极几何]]"
---

> [!abstract] 本日核心目标
> 1. 掌握视觉 SLAM 三类主流相机（单目、双目、RGB-D）的测距原理与工程取舍。
> 2. 走通针孔相机模型中**世界 $\to$ 相机 $\to$ 成像平面 $\to$ 像素**四坐标系变换链路，理解单目尺度不确定性的数学根源。
> 3. 掌握 **Brown-Conrady 畸变模型**（径向 + 切向）及“先加畸变、再乘内参”的严格执行顺序。
> 4. 掌握**张正友标定法**的核心推导（$Z_w=0$ 降维出单应矩阵 $\boldsymbol{H}$ + 利用旋转矩阵正交性求解内参 $\boldsymbol{K}$）。

---

## 1. 视觉传感器分类与取舍

相机以二维投影形式记录三维世界，在成像过程中丢失了**距离（深度）**维度。常见相机按深度获取方式分为三类：

| 相机类型 | 测距原理 | 核心优势 | 核心局限 |
| :--- | :--- | :--- | :--- |
| **单目相机 (Monocular)** | 依靠相机运动产生视差，估计**相对深度** | 结构简单、成本低、易于标定 | 存在**尺度不确定性（Scale Ambiguity）**，单张图像无法区分“近处小物体”与“远处大物体” |
| **双目相机 (Stereo)** | 左右双摄通过固定基线（Baseline）三角测距 | 室内外通用，可直接恢复绝对尺度，基线越大量程越远 | 配置与标定复杂，视差计算极耗算力（通常需 GPU/FPGA 加速） |
| **深度相机 (RGB-D)** | 红外结构光或飞行时间法（ToF）物理测距 | 直接输出像素级深度图，节省匹配算力 | 量程窄、噪声大、易受太阳强光干扰，无法测量玻璃等透射材质，主要用于室内 |

---

## 2. 针孔相机模型与四坐标系变换

```text
世界坐标系 (Xw, Yw, Zw) ──[外参 T: R, t]──► 相机坐标系 (Xc, Yc, Zc)
                                                  │
                                          [透视投影 ÷ Zc]
                                                  ▼
像素坐标系 (u, v) ◄──[内参缩放+平移: α, β, cx, cy]── 成像平面坐标系 (x, y)
```

### 2.1 四步接力变换推导

1. **世界坐标系 $\to$ 相机坐标系（外参刚体变换，6 DOF）**：
   设点在世界系下的齐次坐标为 $\tilde{\boldsymbol{P}}_w = [X_w, Y_w, Z_w, 1]^T$，在以光心 $O$ 为原点、$Z$ 轴沿光轴朝前的相机系下坐标为 $\boldsymbol{P}_c = [X_c, Y_c, Z_c]^T$：
   $$\boldsymbol{P}_c = \boldsymbol{R}\boldsymbol{P}_w + \boldsymbol{t} = \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \end{bmatrix} \tilde{\boldsymbol{P}}_w$$

2. **相机坐标系 $\to$ 物理成像平面坐标系（透视投影）**：
   将小孔成像平面等效前移至光心前方以消除倒像。设镜头物理焦距为 $f$（单位：mm），由相似三角形得：
   $$x = f\frac{X_c}{Z_c}, \qquad y = f\frac{Y_c}{Z_c}$$
   - **归一化平面坐标**（令 $f=1$，即投影至 $Z_c=1$ 平面）：$x_{\text{norm}} = X_c / Z_c, \; y_{\text{norm}} = Y_c / Z_c$。

3. **成像平面坐标系 $\to$ 像素坐标系（离散化与原点平移）**：
   像素原点通常位于图像左上角，光轴主点位于 $(c_x, c_y)$。设图像 $x, y$ 方向每毫米分别包含 $\alpha, \beta$ 个像素，令 $f_x = \alpha f, \; f_y = \beta f$：
   $$\begin{cases} u = \alpha x + c_x = f_x \frac{X_c}{Z_c} + c_x \\ v = \beta y + c_y = f_y \frac{Y_c}{Z_c} + c_y \end{cases}$$

4. **统一矩阵投影方程**：
   将深度 $Z_c$ 乘至左侧写成齐次坐标形式：
   $$Z_c \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \underbrace{\begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}}_{\text{内参矩阵 } \boldsymbol{K}} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} = \boldsymbol{K} \begin{bmatrix} \boldsymbol{R} & \boldsymbol{t} \end{bmatrix} \begin{bmatrix} X_w \\ Y_w \\ Z_w \\ 1 \end{bmatrix}$$

> [!info] 自由度与尺度丢失的数学解释
> - **内参矩阵 $\boldsymbol{K}$**：通常像素为标准矩形（倾斜因子 $\text{skew}=0$），具有 **$f_x, f_y, c_x, c_y$ 共 4 个自由度**；若早期传感器像素呈平行四边形，需保留第 1 行第 2 列的 $\text{skew}$ 参数，此时为 5 个自由度。
> - **单目尺度不确定性**：将空间点 $\boldsymbol{P}_c$ 整体缩放为 $k\boldsymbol{P}_c$（$k>0$）时，分子分母中的 $k$ 在除以深度 $k Z_c$ 时完全约去，像素坐标 $(u, v)$ 保持不变。

---

## 3. 镜头畸变（Brown-Conrady 模型）与去畸变

真实相机使用透镜组聚光，会引入两种主要几何畸变：
1. **径向畸变（Radial Distortion）**：由透镜形状厚薄引起，离光心越远（半径 $r = \sqrt{x^2 + y^2}$ 越大）扭曲越严重，用 $k_1, k_2, k_3$ 建模。
   - **桶形畸变**：画面向外膨胀（常见于短焦/广角镜头）。
   - **枕形畸变**：画面向中心收缩（常见于长焦镜头）。
2. **切向畸变（Tangential Distortion）**：由机械组装时透镜与 CMOS 成像平面不严格平行引起，用 $p_1, p_2$ 建模。

### 3.1 完整畸变公式（定义在归一化平面）

设归一化无畸变坐标为 $(x, y) = (X_c/Z_c, Y_c/Z_c)$，$r^2 = x^2 + y^2$，则畸变后的归一化坐标 $(x_d, y_d)$ 为：

$$\begin{cases} x_d = x(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + 2p_1 xy + p_2(r^2 + 2x^2) \\ y_d = y(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + p_1(r^2 + 2y^2) + 2p_2 xy \end{cases}$$

最后通过内参投影至像素坐标系：

$$u = f_x x_d + c_x, \qquad v = f_y y_d + c_y$$

> [!warning] 工程避坑指南
> 1. **执行顺序不可颠倒**：畸变模型定义在**归一化图像坐标系 $(x, y)$** 下，必须**先加畸变、再乘内参 $\boldsymbol{K}$**。切勿直接将像素坐标 $(u, v)$ 代入 $r^2$ 计算。
> 2. **去畸变（Undistortion）机制**：去畸变是已知 $(x_d, y_d)$ 反解无畸变坐标 $(x, y)$ 的逆向过程。工程上（如 OpenCV `initUndistortRectifyMap` + `remap`）通常在初始化阶段通过非线性迭代预计算像素映射查找表，运行时直接查表重映射以保证实时性。
> 3. **高阶过拟合风险**：畸变多项式阶数并非越高越好，引入过多高阶项容易引发过拟合与龙格现象（广角/大畸变场景在 OpenCV 中也可采用除法畸变模型）。

---

## 4. 张正友标定法核心推导

张正友标定法使用已知物理方格尺寸的平面棋盘格作为标定物，主要分为四步：

### 4.1 构造平面单应矩阵 $\boldsymbol{H}$（8 DOF）

将世界坐标系的 $XOY$ 平面建立在棋盘格纸面上，则所有棋盘格角点满足 **$Z_w = 0$**，外参旋转矩阵的第 3 列 $\boldsymbol{r}_3$ 被消去：

$$
s \begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \boldsymbol{K} \begin{bmatrix} \boldsymbol{r}_1 & \boldsymbol{r}_2 & \boldsymbol{r}_3 & \boldsymbol{t} \end{bmatrix} \begin{bmatrix} X_w \\ Y_w \\ 0 \\ 1 \end{bmatrix} = \underbrace{\boldsymbol{K} \begin{bmatrix} \boldsymbol{r}_1 & \boldsymbol{r}_2 & \boldsymbol{t} \end{bmatrix}}_{\boldsymbol{H} \in \mathbb{R}^{3\times 3}} \begin{bmatrix} X_w \\ Y_w \\ 1 \end{bmatrix}
$$

- **单应矩阵 $\boldsymbol{H}$ 的自由度**：由于齐次坐标允许整体尺度缩放，通常令 $h_{33} = 1$，因此 $\boldsymbol{H}$ 具有 **8 个自由度**。
- 每组角点 $(X_w, Y_w) \leftrightarrow (u, v)$ 消去尺度 $s$ 后提供 **2 个线性方程**：
  $$\begin{bmatrix} X_w & Y_w & 1 & 0 & 0 & 0 & -u X_w & -u Y_w & -u \\ 0 & 0 & 0 & X_w & Y_w & 1 & -v X_w & -v Y_w & -v \end{bmatrix} \boldsymbol{h} = \boldsymbol{0}$$
- 每张照片检测到 $\ge 4$ 个不共线角点即可通过 SVD 最小二乘解出该帧对应的 $\boldsymbol{H}$。

### 4.2 利用旋转矩阵正交性求解内参 $\boldsymbol{K}$

由 $\lambda \begin{bmatrix} \boldsymbol{h}_1 & \boldsymbol{h}_2 & \boldsymbol{h}_3 \end{bmatrix} = \boldsymbol{K} \begin{bmatrix} \boldsymbol{r}_1 & \boldsymbol{r}_2 & \boldsymbol{t} \end{bmatrix}$，解出 $\boldsymbol{r}_1 = \lambda \boldsymbol{K}^{-1}\boldsymbol{h}_1$、$\boldsymbol{r}_2 = \lambda \boldsymbol{K}^{-1}\boldsymbol{h}_2$。利用旋转矩阵各列**两两正交且模长为 1** 的性质（$\boldsymbol{r}_1^T\boldsymbol{r}_2 = 0$ 且 $\boldsymbol{r}_1^T\boldsymbol{r}_1 = \boldsymbol{r}_2^T\boldsymbol{r}_2 = 1$），令对称矩阵 $\boldsymbol{B} = \boldsymbol{K}^{-T}\boldsymbol{K}^{-1}$：

$$
\begin{cases}
\boldsymbol{h}_1^T \boldsymbol{B} \boldsymbol{h}_2 = 0 \\[0.4em]
\boldsymbol{h}_1^T \boldsymbol{B} \boldsymbol{h}_1 = \boldsymbol{h}_2^T \boldsymbol{B} \boldsymbol{h}_2
\end{cases}
$$

- 对称矩阵 $\boldsymbol{B}$ 最多包含 **6 个独立未知元素**（无 $\text{skew}$ 时为 5 个）。
- **每张标定板图像提供 2 个线性方程**，因此理论上至少需要从不同角度拍摄 **3 张照片**（$3 \times 2 = 6$ 个方程）即可解出 $\boldsymbol{B}$，随后通过 Cholesky 分解提取内参矩阵 $\boldsymbol{K}$（工程中通常拍摄 **15–20 张**以抑制角点检测噪声）。

### 4.3 回代外参 + 全局重投影误差非线性优化

1. 求出 $\boldsymbol{K}$ 后，直接计算每张照片的外参：$\boldsymbol{r}_1 = \lambda\boldsymbol{K}^{-1}\boldsymbol{h}_1$，$\boldsymbol{r}_2 = \lambda\boldsymbol{K}^{-1}\boldsymbol{h}_2$，$\boldsymbol{r}_3 = \boldsymbol{r}_1 \times \boldsymbol{r}_2$，$\boldsymbol{t} = \lambda\boldsymbol{K}^{-1}\boldsymbol{h}_3$（并对 $\boldsymbol{R}$ 做 SVD 正交化修正）。
2. 以上述线性解为初值，联合所有照片的观测角点构建**全局重投影误差最小二乘问题**，利用 Levenberg-Marquardt 迭代同时精修内参 $\boldsymbol{K}$、畸变系数 $(k_1, k_2, k_3, p_1, p_2)$ 与每帧外参。

---

## 5. 本日验收自测与解析

> [!question]- Q1：常规相机内参矩阵 $\boldsymbol{K}$（无倾斜畸变）、相机外参矩阵 $\boldsymbol{T}_{cw} \in SE(3)$、单应矩阵 $\boldsymbol{H}$ 各自有多少个自由度？
> - **内参矩阵 $\boldsymbol{K}$**：**4 个自由度**（$f_x, f_y, c_x, c_y$；若包含像素倾斜因子 $\text{skew}$ 则为 5 个自由度）。
> - **外参矩阵 $\boldsymbol{T}_{cw} \in SE(3)$**：**6 个自由度**（旋转 3 DOF + 平移 3 DOF）。
> - **单应矩阵 $\boldsymbol{H}$**：**8 个自由度**（$3\times 3$ 矩阵共 9 个元素，减去 1 个整体齐次缩放尺度自由度）。

> [!question]- Q2：为什么张正友标定法要求标定板必须尽量遍历画面的四个角落和边缘？若所有照片都只把棋盘格放在画面正中央拍摄，去畸变后会出现什么现象？
> 相机标定本质上是对整个图像平面像素畸变与投影映射关系的参数拟合。径向畸变随离光心距离 $r$ 呈高次幂（$r^2, r^4, r^6$）急剧增大，画面正中央区域（$r \approx 0$）畸变极小。若所有标定图像都集中在画面中央，边缘区域的像素将完全处于无约束状态，多项式外推会产生严重过拟合，导致去畸变后的图像**四周边缘出现剧烈的扭曲、拉伸或波浪状变形**。

> [!question]- Q3：建立相机前向投影模型时，Brown-Conrady 畸变公式应该作用在乘以内参 $\boldsymbol{K}$ 之前，还是之后？为什么？
> 作用在**乘以内参 $\boldsymbol{K}$ 之前**（即作用在归一化平面坐标 $(x, y)$ 上）。物理上，光线先穿过存在曲率与装配偏差的光学透镜组发生折射畸变，随后才投射到 CMOS 传感器芯片上被离散化为像素坐标（乘以 $\boldsymbol{K}$ 的过程）。先畸变、后投影才符合真实的光学成像物理链路。
