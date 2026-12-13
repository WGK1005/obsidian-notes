---
title: SLAM与决策规划全栈学习路径与项目总览
tags:
  - SLAM
  - FAST-LIO2
  - Open3D
  - 路径规划
  - MinimumSnap
  - YAstar
  - 学习路径
  - 项目复盘
created: 2026-11-02
aliases:
  - 感知建图与规划总纲
  - SLAM全栈学习路径
---

> [!tip] 个人知识库与实战教程定位
> 本文档既是我自己打磨三维激光惯导建图（FAST-LIO2）、开机零先验全局重定位（GlobalMatcher V2）以及决策轨迹规划（SCU-TDT-V1）的**个人深度技术总结与调参复盘**，也是一套完全基于真实物理实机代码、可供后续机器人开发者循序渐进掌握移动机器人自主导航全栈的**保姆级进阶教程与工程学习路径指引**。
> 
> 本体系拒绝空洞泛谈，所有数学推导均与工作区源码（`~/fast_lio_ws` 与 `~/decision_planning/SCU-TDT-V1`）逐行映射，紧扣实机传感器物理特性、优化求解器数值稳定与实战排坑经验。
> 
> 🔗 **传感器硬件与雷达选型专栏**：[[00_Radar档案_选型矩阵与传感器通用排错指南]]（涵盖 2D 单线 WLR-716、3D 多线 VLP-16 选型矩阵、通信协议与通用排错心法）
> 🔗 **深度相机与近场补盲专栏**：[[00_深度相机档案_技术路线选型矩阵与通用排错指南]]（涵盖奥比中光 Astra Pro、博升光电 Berxel iHawk 100Q 与 D455 选型、外参与高程融合调优）

---

## 一、技术演进总路线图（Learning Roadmap）

构建工业级自主移动机器人，绝不是简单地 `git clone` 开源包并 `colcon build`，而是一场由**底层数学定理 $\to$ 传感器硬件物理特性与时空对齐 $\to$ 紧耦合建图核心 $\to$ 零先验全局重定位 $\to$ 势场路径搜索 $\to$ 走廊轨迹优化 $\to$ 控制闭环与边缘端排错**的完整工程闭环。

```mermaid
flowchart TD
    subgraph S1["阶段一：数学底座 (Math & C++ Foundation)"]
        M1["三维空间刚体变换 SE(3)<br/>旋转矩阵 / 四元数 / 欧拉角 / 坐标反解"]
        M2["李群李代数 SO(3)/SE(3)<br/>指数/对数映射、BCH近似与右乘扰动求导"]
        M3["最优化与状态估计理论<br/>SVD分解 / 高斯牛顿(GN) / 流形卡尔曼滤波(IEKF)"]
        M4["空间几何与现代工具链<br/>PCA主成分分析 / Eigen3 / Open3D / OpenMP 并行"]
    end

    subgraph S2["阶段二：传感器物理特性与时空标定 (Sensors & Calibration)"]
        HW1["VLP-16 16线激光雷达机理<br/>双回波剔除 / 600RPM / 首包时间戳契约"]
        HW2["超核 HI12 九轴 IMU 机理<br/>200Hz采样 / 230400波特率 / 重力归一化与零偏"]
        HW3["空间外参标定 (Extrinsics)<br/>手眼平移量测 + 低头/旋转四象限轴系判定表"]
        HW4["时间域软同步与单调锁死<br/>主机时钟重打戳(now-span) + 动态包时间偏移扫描"]
    end

    subgraph S3["阶段三：紧耦合激光惯导建图 (FAST-LIO2 Mapping)"]
        L1["IMU 前向传播与运动去畸变<br/>UndistortPcl 帧尾反向投影消除果冻效应"]
        L2["增量式空间索引 ikd-Tree<br/>Box-wise 惰性删除与后台双线程动态重平衡"]
        L3["流形误差状态卡尔曼滤波 (IKFoM)<br/>5近邻平面拟合 + 卡尔曼增益维数翻转 (降维飞跃)"]
        L4["室内小空间建图调优与出图<br/>体素滤波防退化 + 稠密 PCD 地图持久化保存"]
    end

    subgraph S4["阶段四：开机零先验全局重定位 (GlobalMatcher V2)"]
        R1["几何退化数学剖析与地面解耦<br/>25cm网格最低点直方图 + PCA 自动重力水平调平"]
        R2["纯立面特征提取<br/>高度切片 [0.22m, 1.85m] + 法向量水平筛选 |nz|<0.5"]
        R3["360° 2D 正负距离场粗匹配<br/>借鉴 Cartographer CSM + 虚空穿透负惩罚 + NMS Top-10"]
        R4["两级分层 3D 点到面 ICP 精修<br/>Level1 纯立面锁死(X,Y,Yaw) + Level2 全点云锁死 6-DoF"]
        R5["防伪硬校验与 ROS 2 TF 闭环<br/>Wall Fitness ≥ 75% 防对称误配 + map->odom 坐标广播"]
    end

    subgraph S5["阶段五：边缘端部署与实战排坑 (Edge Deploy & Runbook)"]
        E1["边缘计算终端小主机协同<br/>qrssys@192.168.31.111 / ros_env.sh 环境变量隔离"]
        E2["实机全链路自动化验收<br/>check_pipeline.py 纳秒级延迟与零漂监测"]
        E3["十大经典致命故障速查矩阵<br/>双层墙 / 香蕉形弯曲 / 时钟回退丢帧 / 室内退化"]
    end

    subgraph S6["阶段六：前端路径搜索 (Front-end Path Planning)"]
        P1["uint64_t 多层位掩码 (Layer Mask)<br/>高位障碍物动态叠加与位运算秒级比对"]
        P2["Felzenszwalb O(N) 欧氏距离变换<br/>抛物线下包络算法生成全局栅格精确 SDF"]
        P3["三梯次人工势场 (3-Tier APF)<br/>危险区指数惩罚 / 缓冲区分段线性 / 自由区平滑"]
        P4["关键拐点提取与防贴边剪枝<br/>Bresenham 视线连续碰撞硬校验 + DP 平滑压缩"]
    end

    subgraph S7["阶段七：后端轨迹优化 (Back-end Trajectory Optimization)"]
        T1["高阶多项式轨迹与微分平坦<br/>位置/速度/加速度/加加速度/加加加速度 (Snap) 闭环"]
        T2["方形飞行走廊构建 (SFC Square)<br/>四向射线自适应贪心膨胀凸多面体无碰空间"]
        T3["时间归一化 τ = t/T<br/>消除跨段耗时极差导致的高次幂矩阵病态数值截断"]
        T4["全主元 LU 零空间闭式解 vs OSQP<br/>无等式约束秒级满秩求解 + 交替迭代中点插值"]
    end

    subgraph S8["阶段八：闭环控制与调参排坑 (Closed-loop Tracking & Tuning)"]
        C1["SCURM 自适应梯度脱困机制<br/>陷阱检测 + SDF 负梯度最速上升法逃逸至安全区"]
        C2["前馈速度 + 纯跟踪控制器 (Pure Pursuit)<br/>曲率动态前瞻距离 Ld 抑制高速过冲与震荡"]
        C3["规划调参实战排坑宝典<br/>求解器迭代为0 / 走廊穿墙 / 贴角卡死等十大致命陷阱"]
    end

    S1 --> S2 --> S3 --> S4 --> S5
    S4 -.全局地图与定位发布.-> S6
    S6 --> S7 --> S8
```

---

## 二、各阶段核心使命与为什么这样学

| 学习阶段 | 为什么这是必经之路？（核心痛点） | 核心解决的问题 | 对应本知识库专章 |
| :--- | :--- | :--- | :--- |
| **阶段一：数学底座** | 很多人学 SLAM 遇到旋转矩阵与四元数就死记硬背，遇到流形状态更新和卡尔曼雅可比就放弃。实际上流形求导只是在局部切空间加了一个小扰动。 | 搞懂 $SE(3)$ 变换的坐标乘法本质、李代数 $\mathfrak{so}(3)$ 指数映射、Gauss-Newton 优化求解与 PCA 法向量拟合。 | [[10_数学底座_三维刚体变换_李代数与流形优化|10_数学底座_三维刚体变换_李代数与流形优化]] |
| **阶段二：硬件与标定** | 80% 的 SLAM 建图漂移或发散，根本不是算法写错了，而是传感器硬件时间戳跳变、外参装反、时钟不同步导致的。垃圾进，垃圾出。 | 建立驱动级时间戳契约、消除 VLP-16 内部时钟倒退、标定毫米级空间外参与毫秒级时间偏移。 | [[20_硬件底层_传感器机理与时空标定工程实践|20_硬件底层_传感器机理与时空标定工程实践]] |
| **阶段三：FAST-LIO2 建图** | 传统 LOAM 算法需要提取曲率特征点且计算量大；FAST-LIO2 凭借 ikd-Tree 与维数约简卡尔曼滤波成为当前 LIO 标杆。但在室内小空间极易因参数不适配退化。 | 掌握 IMU 积分去畸变、增量式 ikd-Tree 动态维护、流形 IEKF 求解，调透室内小场景防崩参数。 | [[30_SLAM建图_FAST-LIO2紧耦合激光惯导核心剖析|30_SLAM建图_FAST-LIO2紧耦合激光惯导核心剖析]] |
| **阶段四：无先验全局重定位** | 机器人关机重启或进入新场地时，没有任何初值先验输入。传统 ICP 会陷入局部极小值；AMCL 仅限 2D；3D NDT 穷举计算量爆炸。 | 自研地面解耦 + 360° 正负距离场粗筛 + 两级分层 3D 点到面 ICP + 纯立面咬合度防伪，实现开机 1 秒满圆盲开定位。 | [[40_全局重定位_Open3D无先验冷启动GlobalMatcher_V2详解|40_全局重定位_Open3D无先验冷启动GlobalMatcher_V2详解]] |
| **阶段五：实战手册与排坑** | 实验室小车从 PC 仿真推向小主机（如工控机/香橙派）实物部署时，常遇到串口权限、代理污染、网络闪断等现实困境。 | 沉淀一键启动、整机验收脚本、压测工具与实战血泪排坑速查表。 | [[50_实战排坑手册_边缘端部署_性能压测与故障速查录|50_实战排坑手册_边缘端部署_性能压测与故障速查录]] |
| **阶段六：前端路径搜索** | 经典 A* 只求最短，常常紧贴障碍物边缘切角行走，导致底盘剐蹭；膨胀栅格又会导致狭窄走廊被堵死；静态地图无法处理动态打卡点。 | 多层位掩码叠加、Felzenszwalb $\mathcal{O}(N)$ 欧氏距离变换、三梯次势场代价引导与防贴边 DP 剪枝。 | [[60_路径搜索前端_YAstar人工势场_SDF距离变换与64位动态掩码详解|60_路径搜索前端_YAstar人工势场_SDF距离变换与64位动态掩码详解]] |
| **阶段七：后端轨迹优化** | 离散路径折线具有无穷大加速度与冲动；无约束 Minimum Snap 极易在拐弯处发生巨大过冲穿墙；直接高次多项式求导由于 $T^5$ 导致矩阵病态。 | SFC 方形飞行走廊硬约束、时间归一化 $\tau = t/T$ 消除病态条件数、全主元 LU 零空间闭式解与交替碰撞迭代。 | [[70_轨迹优化后端_MinimumSnap微分平坦_方形安全走廊与时间归一化详解|70_轨迹优化后端_MinimumSnap微分平坦_方形安全走廊与时间归一化详解]] |
| **阶段八：控制闭环与调参** | 优化出来的轨迹如果控制器跟踪不住等于白算；动态突发障碍物导致机器人被卡在障碍物凹坑内动弹不得；参数未调对导致求解直接退出。 | SCURM 负梯度场智能脱困、速度前馈 Pure Pursuit 纯跟踪控制、求解器迭代参数与安全走廊收缩十大避坑法则。 | [[80_导航控制闭环_SCURM梯度脱困_纯跟踪控制与十大调参避坑指南|80_导航控制闭环_SCURM梯度脱困_纯跟踪控制与十大调参避坑指南]] |

---

## 三、项目代码工作区全景（Repository Blueprint）

本项目体系涵盖两大核心代码工作区：

### 1. 激光建图与全局定位工作区（`~/fast_lio_ws`）
```bash
~/fast_lio_ws/
├── PC_TEST_RUNBOOK.md          # 个人 PC 端实机调试全流程手册
├── ros_env.sh                  # 纯净 ROS2 Humble + 工作区环境加载脚本 (清 /mnt 污染)
├── src/
│   ├── FAST_LIO/               # 核心建图包 (FAST-LIO2 算法复现与室内调优)
│   │   ├── config/             # 雷达与 IMU 核心参数配置 (velodyne.yaml / velodyne_driver.yaml)
│   │   ├── include/ikd-Tree/   # 增量式空间树 ikd-Tree 源码实现
│   │   ├── include/IKFoM_toolkit/ # 流形卡尔曼滤波流形工具箱
│   │   └── src/                # laserMapping.cpp (建图核心) 与 IMU_Processing.hpp (去畸变)
│   ├── open3d_loc/             # 自研开机零先验全局自定位包 (GlobalMatcher V2)
│   │   ├── include/open3d_registration/ # global_matcher.h (多假设匹配器定义)
│   │   └── src/                # global_matcher.cpp 与 auto_global_reloc_node.cpp (ROS2 节点)
│   └── hipnuc_imu/             # 超核电子 HI12 驱动 (200Hz / 230400 波特率)
└── tools/                      # 核心标定与工程运维工具链
    ├── timestamp_normalizer.py # 核心黑科技：主机系统时钟重打戳与单调递增锁死节点
    ├── scan_time_offset.py     # 动态包时间偏移 (time_offset_lidar_to_imu) 自动网格扫描标定
    ├── set_extrinsic.py        # 空间刚体外参自动写入脚本
    ├── imu_live.py             # IMU 实时欧拉角/加速度打印与外参轴系判定
    ├── check_pipeline.py       # 全链路吞吐率、帧率与零漂验收检查器
    ├── test_global_reloc.cpp   # 全局重定位离线单步测试与评估程序
    └── stop_all.sh             # 一键清理所有后台节点的安全脚本
```

### 2. 决策规划与轨迹优化算法库（`~/decision_planning/SCU-TDT-V1`）
```bash
~/decision_planning/SCU-TDT-V1/
├── include/scu_tdt_v1/
│   └── scu_recovery_tracker.hpp # 闭环规划跟踪主引擎、脱困控制器与纯跟踪实现
├── src/
│   ├── YAstar/
│   │   ├── yastar.hpp           # 64位掩码、Felzenszwalb 距离变换、三阶势场启发式搜索
│   │   └── yastar.cpp           # 前端路径搜索、Douglas-Peucker 防贴边平滑剪枝
│   ├── MinimumSnapOsqp/
│   │   ├── minimumSnap.hpp      # 轨迹段数据结构、Q矩阵计算、时间归一化链式法则
│   │   ├── minimumSnap.cpp      # OSQP ADMM 二次规划求解器与 FullPivLU 零空间闭式解
│   │   ├── sfcSquare.hpp        # 方形飞行安全走廊 (Square Flight Corridor) 数据结构
│   │   └── sfcSquare.cpp        # 四向射线贪心膨胀走廊与交替碰撞迭代检测
│   └── main.cpp                 # 离线与仿真测试入口
```


### 3. 精细化高程图与足式感知工作区（`~/elevation_ws` · `elevation` 分支）
```bash
~/elevation_ws/
├── src/
│   ├── stair_elevation_msgs/    # HeightScan17x11.msg (187点高度+有效性+悬空净空)
│   └── stair_elevation_mapper/  # O(1) 2cm 环形高程图、SelfFilter、17x11 采样、绕桩纠偏
│       ├── config/              # planner_elevation_2cm_map.yaml / rc_student_mid360_100q.yaml
│       └── test/                # GTest 核心单测 (12 项全过)
└── tools/                       # 2cm GridMap导出/回放、187点数值检查、ETH RSL 3D网格与HTML演示
```
---

## 四、Obsidian 知识库模块导航（WikiLinks）

请点击以下双向链接深入各章节进行系统性学习与复盘：

### 🗺️ 第一部分：高精度三维建图与零先验定位
1. **数学基础**：[[10_数学底座_三维刚体变换_李代数与流形优化]]
   - 刚体空间变换 $SE(3)$、李代数 $\mathfrak{so}(3)$、指数对数映射、扰动模型、Gauss-Newton 与 PCA 法向量拟合。
2. **硬件标定**：[[20_硬件底层_传感器机理与时空标定工程实践]]
   - VLP-16 首包时间戳契约、HI12 200Hz采样、`timestamp_normalizer.py` 软同步防倒退、外参四象限判定表与时间偏移动态扫描。
3. **激光建图**：[[30_SLAM建图_FAST-LIO2紧耦合激光惯导核心剖析]]
   - 运动逐点后向去畸变、增量式 `ikd-Tree`、流形 IEKF 维数翻转增益推导、室内小场景防退化调优。
4. **全局重定位**：[[40_全局重定位_Open3D无先验冷启动GlobalMatcher_V2详解]]
   - 地面退化数学剖析、25cm 网格直方图地面解耦、360° 正负距离场粗匹配、两级分层 3D 点到面 ICP、纯立面真实咬合度（Wall Fitness）硬校验。
5. **实战排坑**：[[50_实战排坑手册_边缘端部署_性能压测与故障速查录]]
   - 小主机部署协同、全链路验收、十大经典致命故障速查对照表与调试工具箱。

### 🚀 第二部分：路径搜索、轨迹优化与控制闭环
6. **路径搜索前端**：[[60_路径搜索前端_YAstar人工势场_SDF距离变换与64位动态掩码详解]]
   - 64位动态图层位掩码（Layer Mask）、Felzenszwalb $\mathcal{O}(N)$ 抛物线下包络欧氏距离变换（SDF）、三梯次人工势场（APF）、Bresenham 碰撞硬校验与 DP 平滑。
7. **轨迹优化后端**：[[70_轨迹优化后端_MinimumSnap微分平坦_方形安全走廊与时间归一化详解]]
   - 高阶多项式轨迹与微分平坦定理、方形飞行走廊（SFC Square）凸空间膨胀、时间归一化 $\tau = t/T$ 消除矩阵条件数恶化、全主元 LU 零空间闭式解 vs OSQP。
8. **闭环控制与调参**：[[80_导航控制闭环_SCURM梯度脱困_纯跟踪控制与十大调参避坑指南]]
   - SCURM 负梯度脱困算法、速度前馈 Pure Pursuit 纯跟踪器、交替迭代中点插值收缩策略、规划调参十大致命陷阱全收录。


### 🏔️ 第三部分：精细化高程图与足式感知契约
9. **2cm 楼梯高程图与 RC2027 187点契约**：[[01_自研2cm楼梯高程图与RC2027_187点感知契约全复盘]]
   - `RollingElevationGrid` $O(1)$ 环形缓冲、机体 3D `Self-Filter`、规划侧 `elevation + variance + valid_mask` 严格 `NaN` 空洞与位姿同源时钟、运控 RL `50Hz` 187 点契约及 6 大实战血泪排坑。
10. **Mid-360 与 Agras 解锁实战**：[[04_大疆览沃_Livox_Mid-360_全向固态激光雷达从零上手与避坑实战]]
   - Agras `0x55` `360°` 全周解锁、`probe_agras.sh` / `run_agras.sh` 与内置 IMU 联动配置。

---

> [!note] 关联阅读与心路历程
> - 原前置思考笔记：[[感知建图]]
