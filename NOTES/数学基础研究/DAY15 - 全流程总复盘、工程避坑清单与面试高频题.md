---
title: SLAM 理论基础 Day 15 - 全流程总复盘、工程避坑清单与面试高频题
date: 2026-12-20
tags:
  - SLAM
  - 总复盘
  - 传感器标定
  - 时间同步
  - evo
  - 面试总结
status: completed
prev: "[[SLAM_Day14_经典SLAM系统全景串讲]]"
next: "[[SLAM_00_MOC_总目录]]"
---

> [!abstract] 本日核心目标
> 1. 将 Day 01–14 串联为完整知识骨架与核心公式速查表。
> 2. 整理真机上板最易翻车的四道工程关卡：**时间同步、传感器标定工具栈、坐标/算力部署规范、`evo` 轨迹定量评测**。
> 3. 沉淀 8 组面向保研与感知算法实习面试的连环拷打高频题与踩分锚点。

---

## 1. 全 14 天知识全景图与核心公式速查表

```text
[数学底座 Day 01–03] ──► SO(3)/SE(3)、Exp/Log、右扰动、伴随
        │
        ├──► [滤波路线 Day 04–05]   ESKF / IEKF（FAST-LIO2）
        ├──► [前端感知 Day 06–09]   激光点云配准（ICP/GICP/NDT） + 视觉多视图（针孔/ORB/对极/PnP）
        └──► [后端优化 Day 10–13] 因子图(MAP->NLS) -> GN/LM -> 舒尔补/边缘化 -> 预积分 -> 回环 PGO
                                          │
                                          ▼
                   [系统集成 Day 14] ORB-SLAM3 / VINS-Mono / FAST-LIO2 / LIO-SAM
```

| 阶段 / 天数 | 一句话核心本质 | 必须默写出来的核心式子 |
| :--- | :--- | :--- |
| **Day 01–03** 李群与扰动 | 旋转矩阵不是向量空间，改用李代数切空间无约束求导 | $\boldsymbol{R}\exp(\delta\boldsymbol{\phi}^\wedge)$，$\exp((\boldsymbol{R}\boldsymbol{\phi})^\wedge) = \boldsymbol{R}\exp(\boldsymbol{\phi}^\wedge)\boldsymbol{R}^T$ |
| **Day 04–05** IMU 与 ESKF | 用误差状态线性化做滤波，更新后注入名义状态并重置归零 | $\delta\boldsymbol{x}_{k+1} = \boldsymbol{F}\delta\boldsymbol{x}_k + \boldsymbol{w}_k$，$\boldsymbol{K} = \boldsymbol{P}\boldsymbol{H}^T(\boldsymbol{H}\boldsymbol{P}\boldsymbol{H}^T + \boldsymbol{R})^{-1}$ |
| **Day 06** 激光配准 | EM 交替“找最近邻 + 解刚体变换”；点面/面面靠法向或协方差加速 | SVD：$H = \sum \bar{q}_i\bar{p}_i^T = U\Sigma V^T$，$R = U\,\operatorname{diag}(1,1,\det(UV^T))\,V^T$ |
| **Day 07** 相机与标定 | 3D 点经外参 $\to$ 透视除深度 $\to$ 归一化畸变 $\to$ 内参离散化 | $Z_c\tilde{\boldsymbol{p}} = \boldsymbol{K}[\boldsymbol{R}\mid\boldsymbol{t}]\tilde{\boldsymbol{P}}_w$；$\boldsymbol{h}_1^T\boldsymbol{B}\boldsymbol{h}_2=0$，$\boldsymbol{h}_1^T\boldsymbol{B}\boldsymbol{h}_1=\boldsymbol{h}_2^T\boldsymbol{B}\boldsymbol{h}_2$ |
| **Day 08** ORB 与对极 | 2D-2D 无深度时利用共面约束解运动（丢尺度、怕纯旋转） | $\boldsymbol{x}_2^T \underbrace{\boldsymbol{t}^\wedge\boldsymbol{R}}_{\boldsymbol{E}}\boldsymbol{x}_1 = 0$；$\boldsymbol{F} = \boldsymbol{K}^{-T}\boldsymbol{E}\boldsymbol{K}^{-1}$ |
| **Day 09** PnP 位姿 | 已知内参解 3D-2D 的 6 DOF 位姿（RANSAC+P3P $\to$ EPnP $\to$ LM） | $\min_{\boldsymbol{\xi}} \sum \Vert{}\boldsymbol{p}_i - \pi(\exp(\boldsymbol{\xi}^\wedge)\boldsymbol{P}_i^w)\Vert{}_2^2$ |
| **Day 10** 因子图与 LM | 高斯 MAP 取负对数 = 信息矩阵加权最小二乘；LM 用 $\lambda$ 控正定与步长 | $(\boldsymbol{H} + \lambda\boldsymbol{I})\Delta\boldsymbol{x} = \boldsymbol{b}$，$\boldsymbol{H}=\sum\boldsymbol{J}_k^T\boldsymbol{\Omega}_k\boldsymbol{J}_k$ |
| **Day 11** 舒尔补与边缘化 | 利用 $\boldsymbol{C}$ 块对角先消去路标或老帧（代价：Fill-in 与 FEJ） | $(\boldsymbol{B}-\boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{E}^T)\Delta\boldsymbol{x}_c = \boldsymbol{v}-\boldsymbol{E}\boldsymbol{C}^{-1}\boldsymbol{w}$ |
| **Day 12** IMU 预积分 | 左乘 $\boldsymbol{R}_i^T$ 解耦起点位姿，零偏微调走一阶泰勒免重积分 | $\Delta\hat{\boldsymbol{R}}_{ij} \approx \Delta\tilde{\boldsymbol{R}}_{ij}\exp(\boldsymbol{J}_{\Delta\boldsymbol{R}}^{\boldsymbol{b}_g}\delta\boldsymbol{b}_{g,i})$ |
| **Day 13** 回环与 PGO | 粗筛（DBoW2 / Scan Context）$\to$ 几何验证 $\to$ 位姿图摊平漂移 | $\boldsymbol{e}_{ij} = \log(\boldsymbol{Z}_{ij}^{-1}\boldsymbol{T}_i^{-1}\boldsymbol{T}_j)^\vee$ |
| **Day 14** 系统选型 | 滤波（极速无原生闭环）vs 图优化（可闭环扩展强）；直接法 vs 特征法 | 落地黄金组合：**FAST-LIO2 前端 + Scan Context + PGO 后端** |

---

## 2. 实战上板避坑清单（真机部署四道关卡）

### 2.1 第一关：时间同步（优先级高于外参）
- **为何致命**：载体以 $2\text{ rad/s}$ 旋转时，传感器间哪怕存在 **50 ms** 时间偏移，旋转角就会错开约 **$5.7^\circ$**，导致去畸变、VIO 预积分与雷达-相机投影全部撕裂。
- **排查顺序**：
  1. **硬同步优先**：相机使用外部脉冲触发（Hardware Trigger），激光雷达接入 PPS / PTP（IEEE 1588）对齐到统一时钟源。
  2. **软同步排查**：检查录制数据包中的 `header.stamp` 是否为**传感器硬件采样/曝光时间**而非**主机接收时间**（USB/网络传输抖动会导致软时间戳跳变）。
  3. **时间偏移标定**：使用 Kalibr 或 LI-Init 同步估计多传感器间的 `time_offset`。

### 2.2 第二关：全套传感器标定工具栈与高频暗坑

| 标定对象 | 主流开源工具 | 实操关键要点与高危暗坑 |
| :--- | :--- | :--- |
| **IMU 噪声内参**（noise density、bias random walk） | `ori-drs/allan_variance_ros`（ROS 1）<br>`Autoliv-Research/allan_variance_ros2`（ROS 2） | 将 IMU 置于减震平面静置录制**至少 3 小时**数据；ROS 2 版可直接读取 MCAP 文件无需回放，生成适配 Kalibr 的 `imu.yaml` |
| **相机-IMU 时空外参** | `ethz-asl/kalibr` | 强烈推荐 **Aprilgrid**（避免棋盘格/圆点阵对称引发姿态翻转）；建议相机 ~20 Hz、IMU ~200 Hz、短曝光低动态模糊、均匀激励六轴旋转和平移；Wiki 当前版本默认开启时间偏移标定（`--no-time-calibration` 关闭） |
| **激光-IMU 时空外参** | `hku-mars/LiDAR_IMU_Init`（LI-Init，IROS 2022） | 无标定板实时标定外参、时间偏移、重力与零偏。**两大必查暗坑**：① 角速度单位必须是 **`rad/s`**（绝不能是 `deg/s`）；② **`mean_acc_norm`**：Livox 内置 IMU 填 **`1`**，普通外部 IMU（如 Pixhawk）填 **`9.805`**。启动后建议先**静置 5 秒以上**再做充分多轴激励 |
| **激光-相机外参** | `koide3/direct_visual_lidar_calibration`（ICRA 2023） | 无标定板像素级直接配准，支持 ROS 1 / ROS 2；可手动选点或配合可选 SuperGlue 生成初值（注意 SuperGlue 禁止商用），通过 `nid_bfgs` / `nid_nelder_mead` 优化输出 `calib.json` |

### 2.3 第三关：坐标规范与 ARM 嵌入式部署清单
- **外参方向物理自检**：始终统一定义为 $\boldsymbol{p}_A = \boldsymbol{T}_{AB}\boldsymbol{p}_B$（将 $B$ 系点变换到 $A$ 系）。标定后先做投影肉眼校验（点云投向图像边缘是否贴合），并原地左转验证 Yaw 角是否逆时针为正（右手定则）。
- **IMU 轴向与重力符号**：检查静止时加速度计读数朝向（支持力 $+g$ 或 $-g$）与陀螺仪各轴正负号是否符合右手系。
- **ROS TF 树铁律**：严格拆分高频平滑的 `odom -> base_link` 与低频纠偏的 `map -> odom`，**严禁两个节点同时发布同一条父子 TF 边**；避免 RViz 渲染或原始点云落盘抢占里程计 CPU 核心。
- **ARM 实时性与编译优化**：
  - 保证单帧回调耗时严格小于传感器周期（如 10 Hz 雷达控制在 $< 80\text{ ms}$）；
  - 参考 LI-Init 推荐体素量级：室内场景 `filter_size_surf = 0.05–0.15 m`、`filter_size_map = 0.15–0.25 m`，室外场景约 `0.5 m`；
  - 编译务必开启 `-DCMAKE_BUILD_TYPE=Release`。

### 2.4 第四关：轨迹精度定量评测（`MichaelGrupp/evo`）
支持 TUM、KITTI、EuRoC 及 ROS 1/2 bag（`bag2`）格式：
- **`evo_ape`（Absolute Pose Error / ATE）**：逐点比较对齐后的估计轨迹与真值（`--align` / `-a` 做 $SE(3)$ Umeyama 对齐；单目 SLAM 用 `--align --correct_scale` / `-as` 做 $Sim(3)$ 尺度对齐），衡量**全局一致性**（受累积漂移和回环质量主导）。
- **`evo_rpe`（Relative Pose Error）**：在固定时间或路程间隔 `--delta` 下比较相对运动增量误差，衡量**局部里程计漂移率**（如每米平移/旋转漂移）。
- **`evo_traj` / `evo_res`**：用于多轨迹对比绘图、格式转换，以及批量汇总对比多组 `evo_ape`/`evo_rpe` 结果文件。

```bash
# 全局一致性评估（SE(3) 对齐并绘图）
evo_ape tum reference.txt estimate.txt --align --plot

# 局部漂移率评估（每 1 米角度漂移）
evo_rpe tum reference.txt estimate.txt --pose_relation angle_deg --delta 1 --delta_unit m --plot
```

---

## 3. 保研 / 感知算法实习面试高频拷打题（8 组连环题）

> [!question]- Q1. [数学底座] 为什么状态估计和后端优化必须使用李群/李代数？左扰动和右扰动在代码实现里差在哪？
> - 旋转矩阵 $SO(3)$ 受正交和 $\det=1$ 约束，对加法不封闭，直接 `R + dR` 会脱离流形。利用李代数切空间无约束求导并用 $\exp(\cdot^\wedge)$ 映射更新可严格保持在流形上。
> - 扰动模型避开了 BCH 近似中复杂的右雅可比 $\mathbf{J}_r$ 求逆。**左扰动**对应在全局/父坐标系叠加微扰 $\exp(\delta\boldsymbol{\phi}^\wedge)\boldsymbol{R}$，**右扰动**对应在局部/机身坐标系叠加 $\boldsymbol{R}\exp(\delta\boldsymbol{\phi}^\wedge)$；二者的雅可比符号与 $\boldsymbol{R}$ 左/右乘位置不同，**代码求导侧必须与状态更新侧严格一致**。

> [!question]- Q2. [滤波与退化] ESKF 相比传统 EKF 好在哪？在长直光滑走廊中哪个方向会退化，工程上怎么检测？
> - ESKF 的误差状态始终靠近零点，远离奇点与万向锁，二阶小量可忽略使线性化更精确；更新后将误差注入名义状态并重置归零（协方差同步乘 $\boldsymbol{G}$ 阵微调）。
> - 长走廊两侧墙面法向全垂直于前进方向，**沿走廊纵轴的平移方向**缺乏几何约束。工程检测：对点到面雅可比构成的近似海森矩阵 $\boldsymbol{H} = \boldsymbol{J}^T\boldsymbol{J}$ 做**特征值分解**，若最小特征值低于阈值则判定该特征向量方向退化，可锁定退化方向并切换至轮速计、IMU 或视觉约束兜底。

> [!question]- Q3. [激光配准] 说清 Point-to-Point、Point-to-Plane、GICP 与 NDT 的区别。为什么 VLP-16 配 NDT 体素设 `0.1 m` 会出 `NaN`？
> - **Point-to-Point** 有 SVD 闭式解但收敛慢、初值敏感（必须校验 $\det(UV^T)$ 防镜像反射）；**Point-to-Plane** 沿目标法向投影收敛快约 10 倍；**GICP** 用局部协方差马氏距离统一面到面框架；**NDT** 用体素高斯概率场免除逐点最近邻搜索。
> - VLP-16 垂直线束较疏，体素设 `0.1 m` 过小会导致大量体素仅落入 1–2 个点（或共线），$3\times 3$ 协方差矩阵奇异不可逆，计算马氏距离求逆时触发除零产生 `NaN`。

> [!question]- Q4. [视觉几何] 为什么单目 SLAM 有尺度不确定性？纯旋转为什么初始化失败？P3P 为什么是 RANSAC 标配？
> - 投影方程 $Z_c\tilde{\boldsymbol{p}} = \boldsymbol{K}\boldsymbol{P}_c$ 整体缩放 $k\boldsymbol{P}_c$ 后像素不变；对极约束 $\boldsymbol{x}_2^T\boldsymbol{t}^\wedge\boldsymbol{R}\boldsymbol{x}_1=0$ 中 $\boldsymbol{t}$ 任意缩放 $k\boldsymbol{t}$ 依然成立。
> - 纯旋转时 $\boldsymbol{t}=\boldsymbol{0} \implies \boldsymbol{E}=\boldsymbol{0}$，对极约束恒为零且无法三角化深度。
> - RANSAC 迭代次数 $k = \frac{\log(1-p)}{\log(1-w^n)}$ 随采样点数 $n$ 指数增长（当 $w=0.5, p=0.99$ 时，3 点 P3P 需 **35 次**，6 点 DLT 需 **293 次**）；P3P 求解一元四次方程最多出 4 解，须引入第 4 点重投影消歧。

> [!question]- Q5. [后端核心] 从 MAP 推导到加权最小二乘，为什么权重是 $\Sigma^{-1}$？GN 哪两个致命弱点被 LM 修好了？
> - 多元高斯取 $-\ln$ 后指数项自带 $\Sigma^{-1}$：既实现高噪声低权重，又消掉像素/米/弧度等异构传感器的量纲差异（统一化为无量纲马氏距离平方）。
> - GN 缺陷：① $\boldsymbol{H}$ 仅半正定，退化时奇异崩溃；② 线性近似仅局部有效，步长过大发散。LM 增加 $\lambda\boldsymbol{I}$ 强制严格正定，并用实际/预测下降比 $\rho$ 动态调节 $\lambda$——代价下降则 accept 并减 $\lambda$（逼近 GN），上升则 reject 并增 $\lambda$（退化为小步负梯度下降）。

> [!question]- Q6. [舒尔补与边缘化] BA 舒尔补与滑窗边缘化的公式一样，目的差在哪？Fill-in 和 FEJ 分别是什么坑？
> - **BA 舒尔补**利用路标块 $\boldsymbol{C}$ 严格块对角加速求解，求得相机增量后**立刻回代**更新全部路标点；**滑窗边缘化**永久消去老帧转化为稠密先验 $(\boldsymbol{H}_{\text{prior}}, \boldsymbol{b}_{\text{prior}})$，在固定窗口大小下保留历史约束。
> - **Fill-in**：曾共同连接被边缘化变量的保留变量之间会乘出非零交叉项，破坏矩阵稀疏性。
> - **FEJ**：先验冻结在旧线性化点，而新因子在新位姿处重新线性化，不一致会导致不可观方向（全局平移与 Yaw）凭空出现虚假置信度；需将相关变量的雅可比锁定在首估点维持零空间一致。

> [!question]- Q7. [IMU 预积分与回环] 为什么预积分能免重积分？零偏大跳变怎么办？为什么 VINS-Mono 回环位姿图是 4-DoF？
> - 左乘 $\boldsymbol{R}_i^T$ 切换到第 $i$ 帧机身系，解耦起点位姿与重力；零偏小幅改动走一阶泰勒雅可比修正，跳变超阈值则须触发**重积分（Re-propagation）**。
> - 加速度计持续观测竖直向下的重力方向，**Roll 与 Pitch 全局可观且不无限漂移**；长期漂移的只有 $(x, y, z, \text{yaw})$ 这 4 个自由度。

> [!question]- Q8. [系统工程排错] 激光 SLAM 真机点云地图“重影严重”且“转弯明显发散拖尾”，按排查优先级给出诊断思路。
> 1. **时间同步**：检查激光/IMU 是否混用主机接收时间与硬件时间导致抖动，或存在正负时间偏移；
> 2. **外参、单位与坐标系**：核对外参 $\boldsymbol{T}_{\text{lidar\_imu}}$ 方向、IMU 角速度单位（`rad/s` vs `deg/s`）、加速度模长（`1` vs `9.805`）及右手定则；
> 3. **运动去畸变**：检查点云 `time` 字段单位（秒/纳秒）与时间方向是否正确对齐到帧尾；
> 4. **参数、算力与退化**：检查动态障碍物、几何退化、体素分辨率与回调是否超时丢帧；
> 5. **回环与重建**：长闭环出现双影时，检查回环 PGO 是否成功触发并用新位姿重新拼接子地图点云。
