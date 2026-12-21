---
title: 03_高程图走向规划控制_ElevationCostmap双尺度不误杀台阶与ESDF_MPPI闭环
tags:
  - 高程图
  - ElevationCostmap
  - ESDF
  - MPPI
  - my_nav
  - 可通行性分析
created: 2026-12-21
aliases:
  - 高程图血泪史第三部
  - ElevationCostmap排坑
  - 零Nav2地形规划闭环
---

> [!info] 📚 《高程图血泪史》三部曲导航
> - **第一部**：[[01_自研2cm楼梯高程图与RC2027_187点感知契约全复盘|01 · 弃坑现成包与自研 2cm 实时高程图基座]]
> - **第二部**：[[02_多源补盲与极端地形排坑_D455融合_双态抗飞点与低矮悬空净空|02 · D455 多源补盲、双态抗飞点与低矮悬空净空]]
> - **第三部（本篇）**：[[03_高程图走向规划控制_ElevationCostmap双尺度不误杀台阶与ESDF_MPPI闭环|03 · 从高程图到 ElevationCostmap、ESDF 与 MPPI 闭环]]

> [!abstract] 本文档定位
> 做好一张漂亮的 2 cm 高程图只是万里长征的一半。本篇聚焦高程图的**下游消费与闭环落地**（对应 `~/my_nav_ws/src/my_nav`，即 `WGK1005/SLAM` 的 `my_nav` 分支）：拆解为什么“肉眼能看懂的高程图”一接传统代价地图就报无解，以及如何用 **`ElevationCostmapAnalyzer`（双尺度 + 双聚类台阶判据）** 打通 `2.5D 高程图 -> 可通行代价图 -> O(W·H) 精确 ESDF -> A* + B-Spline + MPPI` 的零 Nav2 自主导航闭环。
>
> 🔗 理论对照：[[50_环境表征与代价地图_SignedESDF_2.5D高程地形与混合地图详解]] · 联调速查：[[110_实战排坑总录_边缘端部署_规划调参与全栈故障速查手册]]

---

## 一、下游接高程图最容易踩的 3 个致命误区

当上游 `stair_elevation_mapper` 稳定输出 `2 cm` 的 `GridMap`（`elevation` + `validity`）后，直接接传统 Nav2 或简单梯度阈值法，几乎一定会死在以下三处：

1. **一刀切“高差阈值”把能爬的台阶全判成墙**：
   - 普通楼梯单级台阶高度在 `12 ~ 18 cm`，若直接按“局部邻域高度极差 > 10 cm 即致命障碍”一刀切，机器人站在楼梯口就会认为前方是一堵墙，规划器直接报 `No Path Found`。
   - 反过来，如果把阈值放宽到 `25 cm`，`20 cm` 高的真障碍墙或矮柱子又会被当成可爬台阶一头撞上去。
2. **用 `0` 填补未知空洞，导致规划器贴着悬崖走**：
   - 只要上游或下游把 `NaN` 悄悄转成了 `0.0`，未知盲区就会瞬间变成“海拔 0 m 的完美平地”，规划器会优先抄近道穿盲区。
3. **单点离散噪点引发 `ESDF` 幽灵膨胀**：
   - 高程图里哪怕残留 `1` 个孤立高点噪点，如果不做致命格去噪，经过障碍物膨胀和 ESDF 距离场计算后，会在空地上凭空制造出一个直径几十厘米的“不可通行禁区”。

---

## 二、破局方案：`ElevationCostmapAnalyzer` 四级流水线

在 `~/my_nav_ws/src/my_nav/include/my_nav/elevation_costmap.hpp` 中，我们用纯 C++17 实现了不依赖重型框架的 `ElevationCostmapAnalyzer`，将 `ElevationGrid`（`2 cm` 分辨率、`validity ∈ {0未知, 1补洞, 2实测}`）稳定转化为 `occupancy`、`traversability` 与 `TerrainType`：

### 第 1 步：下游二次去毛刺与对侧支撑保边补洞
即使上游已经滤波，下游在进入几何分析前仍做一次轻量保护：
- **去正毛刺**：`spike_height_thresh: 0.10f`、`spike_support_tol: 0.04f`、`spike_max_support_neighbors: 1`，直接抹掉孤立尖刺。
- **保边补洞**：`hole_fill_iterations: 3`、`hole_fill_min_neighbors: 4`、`hole_fill_require_opposite_support: true`，同时用 `hole_fill_riser_span_thresh: 0.08f` 锁死台阶立面不跨阶插值，且对被补洞填出的格子额外施加 `filled_cell_penalty: 0.12f` 软代价惩罚（宁走实测地面，少踩推算区域）。

### 第 2 步：双尺度 + 双聚类“不误杀台阶”核心判据
这是区分**“可爬楼梯”**与**“不可撞墙体/陡坡”**的关键数学设计：
1. **小尺度落足窗（`step_window_radius: 0.08 m`）+ 大尺度宏观坡度窗（`macro_slope_radius: 0.28 m`）**：
   - 先用 `trim_ratio: 0.05f` 对窗口内高程做截尾处理，排除极值干扰。
   - 若落足窗高差 $\le h_{	ext{flat}} (0.05	ext{ m})$ 且坡度与粗糙度合格，直接判为平坦可通行区，仅叠加 `slope_cost_weight (0.45)` 与 `roughness_cost_weight (0.35)`（带 `roughness_deadband: 0.015f` 死区，屏蔽 Mid-360 地面点云固有厚度噪点）。
2. **双聚类台阶识别（Bimodal Stair Classifier）**：
   - 当局部高差落在 `(h_flat = 0.05 m, h_max = 0.24 m]` 时，不急着判死刑，而是统计窗口内高程分布是否呈**上下两层平坦踏面 + 极薄中间过渡带**：
     - 上下两层各自比例 $\ge$ `stair_min_layer_ratio (0.15)`；
     - 中间过渡带比例 $\le$ `stair_max_mid_ratio (0.35)`（`stair_mid_band_ratio: 0.15`）；
     - 踏面标准差 $\le$ `tread_std_max (0.030 m)`，且宏观坡度 $\le$ `max_stair_macro_slope_rad (0.70 rad)`。
   - 满足上述条件，则识别为**合法台阶**，赋予软代价 `stair_base_cost (0.35) + stair_height_weight (0.30) * h_step`——既能让 `A*` 规划器顺利把路规划上楼梯，又能在旁边有平路时优先选平路！

### 第 3 步：严格空洞语义与复杂非致命区开关
- **未知区域绝不伪装成平地**：`unknown_cost: 0.85f`（高代价软惩罚，必要时可切换 `unknown_is_lethal: true` 严格禁入），迫使规划器优先走已知实测通道。
- **特殊赛场关卡弹性开关**：针对轮胎阵、砖木坑、梅花桩等极端地形，预留 `allow_rough_traversable: true`（`rough_max_height: 0.20f`, `rough_traversable_cost: 0.80f`），在保证不死锁的前提下引导机器人谨慎通过。

### 第 4 步：孤立致命格去噪（`enable_despike_lethal: true`）
在输出最终占据栅格前，剔除孤立无邻域支撑的单个致命障碍格，彻底杜绝后续 ESDF 距离场被单像素噪点“炸”出假障碍圈。

---

## 三、全栈闭环打通：`ElevationCostmap -> ESDF -> A* / B-Spline / MPPI`

在 `my_nav` 框架中，高程代价地图不再需要笨重的 Nav2 Costmap2D 插件链，而是直接接入纯 C++ 规划控制引擎：

```mermaid
flowchart LR
    Elev["2cm ElevationGrid<br/>(elevation + validity)"] --> Analyzer["ElevationCostmapAnalyzer<br/>双尺度 + 双聚类台阶判据"]
    Analyzer --> GridMap["my_nav::GridMap<br/>O(W·H) 精确 ESDF 距离场 + 软代价"]
    GridMap --> AStar["势场引导 8 邻域 A*<br/>+ Bresenham LOS 抽稀"]
    AStar --> BSpline["B-Spline 轨迹平滑优化<br/>(避障梯度 + 动力学连续)"]
    BSpline --> MPPI["MPPI 局部采样控制器<br/>+ RecoveryManager 脱困恢复"]
    MPPI --> Cmd["/cmd_vel 实车闭环"]
```

- **从 `SCU-TDT-V1` 仿真验证到 `my_nav` 实车**：先在 `~/decision_planning/SCU-TDT-V1`（`generate_rc_obstacle_world.py` + `plan_rc_obstacles.cpp`）中验证 RC 障碍赛场景规划策略，再在 `~/my_nav_ws` 完成零 Nav2 全套 C++17 引擎（`NavEngine` + `StageManager` + `RecoveryManager`）与 `ctest` 离线闭环单测。

### 常用编译与单测验证指令
```bash
# 1) 纯 C++17 离线编译与单测（不依赖 ROS 2，秒级验证 ElevationCostmap 与规划器）
cmake -S /home/wgk/my_nav_ws/src/my_nav -B /home/wgk/my_nav_ws/build_standalone -DCMAKE_BUILD_TYPE=Release
cmake --build /home/wgk/my_nav_ws/build_standalone -j
ctest --test-dir /home/wgk/my_nav_ws/build_standalone --output-on-failure -V

# 2) ROS 2 Humble 全量编译与节点启动
source /opt/ros/humble/setup.bash
cd /home/wgk/my_nav_ws
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 run my_nav my_nav_node --ros-args --params-file src/my_nav/config/my_nav.yaml
```

---

> ⏮️ **上一部**：[[02_多源补盲与极端地形排坑_D455融合_双态抗飞点与低矮悬空净空|← 第二部：D455 多源补盲、双态抗飞点与低矮悬空净空]]
> 🏠 **返回总纲**：[[00_SLAM全栈学习路径与建图项目总览]]
