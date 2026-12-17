---
title: 70_前端搜索工程_势场地形A星_防切台阶LOS与DP路径化简详解
tags:
  - 路径规划
  - YAstar
  - 势场A星
  - Bresenham
  - LOS抽稀
  - DP化简
  - my_nav
  - SCU-TDT
created: 2026-12-17
aliases:
  - 前端搜索工程实现
  - 势场与地形A星
  - 防切台阶LOS抽稀
---

> [!abstract] 本章定位与核心命题
> 在第 60 章建立图搜索数学基础后，把经典 A\* 直接放进真实机器人会立即暴露三大工程缺陷：**贴着墙角擦边走**、**产生数百个冗余锯齿折点**、以及**在 2.5D 地形下把绕行平地“拉直切回台阶”**。
>
> 本章系统梳理项目两条工程演进主线中的前端搜索实现——2D `SCU-TDT-V1` 的 **`YAstar`** 与 2.5D 足式 `my_nav` 的 **`AStarPlanner`**——并深入解析**防穿墙角扩展**、**势场与地形联合边权**、**Bresenham 视线求交**、**防穿墙 DP 抽稀**以及**防切台阶 LOS 保护机制**。
>
> 关联总纲：[[00_SLAM全栈学习路径与建图项目总览]] · 上一章：[[60_前端搜索基础_Dijkstra与A星图搜索理论详解]] · 下一章：[[80_后端轨迹优化_MinimumSnap走廊QP与三次B样条LBFGS详解]]

---

## 一、为什么不能在前端直接上 Kinodynamic A\*？

`SCU-TDT-V1` 源码中保留了带速度与加速度状态的动力学 A\*（[`kinodynamicAstar.hpp`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/YAstar/kinodynamicAstar.hpp)），但主线架构最终坚定选择**“前端离散几何/代价 A\* + 后端连续优化”**解耦路线：

| 对比维度 | 纯 Kinodynamic A\* | 工程解耦方案（`YAstar` / `my_nav::AStarPlanner` + 后端优化） |
| :--- | :--- | :--- |
| **状态空间** | 四维连续状态 $[x, y, v_x, v_y]^T$ | 二维离散栅格 $(g_x, g_y)$ |
| **搜索耗时** | 全局搜索动辄 **$1.5 \sim 2.5\text{ s}$**（维度灾难） | 前端搜索 **$3 \sim 8\text{ ms}$** + 后端优化 **$5 \sim 15\text{ ms}$** |
| **工程哲学** | 试图用图搜索兼顾动力学连续性 | **前端只解决“拓扑通道连通性 + 势场/地形偏好”，后端专攻平滑与动力学** |

---

## 二、前端势场与 2.5D 地形联合搜索（`YAstar` & `AStarPlanner`）

结合第 50 章构建的 Signed ESDF、动态掩码与 2.5D 可通行代价场，前端搜索围绕三大关键工程规则展开：

### 2.1 对角线防穿墙角约束（Corner-Cut Guard）

在 8 邻域搜索中，当机器人从 $(c_x, c_y)$ 沿对角方向步进至 $(c_x \pm 1, c_y \pm 1)$ 时，可能出现两个对角格均为空闲、但正交两侧 $(c_x \pm 1, c_y)$ 与 $(c_x, c_y \pm 1)$ 均为障碍物的情况，导致路径斜穿薄墙角。

[`AStarPlanner::plan`](file:///home/wgk/my_nav_ws/src/my_nav/src/astar_planner.cpp#L116-L126) 严格规定：**进入任意邻格须满足 $\text{ESDF} \ge r_{\text{robot}}$；若为对角转移（`dir >= 4`），必须同时校验两个正交相邻格均满足 `isFreeForRobot(..., robot_radius)`**，从拓扑层面封死穿墙斜线。

### 2.2 势场与地形融合边代价

1. **2D 平面方案（`YAstar`）**：直接叠加第 50 章定义的三梯次人工势场代价 $\text{Cost}(\text{SDF})$ 与 64 位位掩码查询 `masked(x, y)`，强制路径在宽阔通道自动居于走廊中心线。
2. **2.5D 足式方案（[`my_nav::AStarPlanner`](file:///home/wgk/my_nav_ws/src/my_nav/src/astar_planner.cpp#L128-L141)）**：单步扩展总代价统一定义为：
   $$g(n') = g(n) + \Delta s \cdot \Big( 1 + c_{\text{pf}}(n') + w_{\text{trav}} \cdot T(n') \Big)$$
   其中 $\Delta s \in \{r, \sqrt{2}r\}$，$T(n')$ 为第 50 章产出的 $[0, 1]$ 连续可通行代价，势场排斥项在 $\text{esdf}(n') < d_{\text{cutoff}}$ 时定义为：
   $$c_{\text{pf}}(n') = \frac{w_{\text{pf}}}{c_{\text{off}} + \max\big(0.01,\; \text{esdf}(n') - r_{\text{robot}}\big)}$$
   - **平地 vs 台阶权衡**：由于 $T_{\text{FLAT}} = 0$ 而 $T_{\text{STAIR}} \approx 0.35\sim 0.65$、$T_{\text{ROUGH}} \approx 0.80$，当平地绕行总长度增加不超过加权代价比时，A\* 自动避开台阶或轮胎阵走平地；当唯有一条台阶/轮胎阵通路时，仍可顺利贯通，绝不会死锁失败。

---

## 三、离散路径几何化简与两大安全保护

A\* 回溯得到的原始栅格路径包含数百个相邻 8 邻域点，带着明显的锯齿阶梯效应，必须经几何抽稀提取关键拐点。

### 3.1 Bresenham 整数直线碰撞检测

检验栅格两点 $A(x_0, y_0)$ 与 $B(x_1, y_1)$ 之间直连线段是否碰撞（`lineInObsticle` / `hasLineOfSight`），全程仅使用整数加减法与误差项 $err = \Delta x - \Delta y$ 步进光栅像素，无需浮点插值与除法，单条射线检测耗时在微秒级。

### 3.2 2D 保护：障碍物感知的改进型 Douglas-Peucker (DP) 抽稀

经典 DP 算法仅衡量中间点到首尾连线的最大垂直距离 `maxDistance`。若一堵凸出墙角刚好小于阈值（如凸出 $0.07\text{ m} < 0.10\text{ m}$），经典 DP 会粗暴删除中间拐点，直接拉直穿墙！

`YAstar` 在 [`yastar.cpp:209-222`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/YAstar/yastar.cpp#L209-L222) 引入碰撞感知递归准则：
```cpp
if (maxDistance > threshold || lineInObsticle(path[index0], path[index1])) {
    // 只要偏离超限，或直连直线穿过障碍物，强制在最大偏差点拆分递归！
}
```
将数百个栅格压缩为 **10 ~ 15 个安全拐点**，保证每条抽稀折线段 100% 无碰撞。

### 3.3 2.5D 保护：防切台阶的视线（LOS）代价守卫

在包含“平地绕行 vs 台阶直穿”的 2.5D 地图中，仅仅检测 `ESDF >= robot_radius` 是**远远不够的**！

```
LOS 抽稀“切台阶”退化对比：
  起点 P0 ═══════════════> 终点 P1   (常规LOS：直连线段无LETHAL墙，直接拉直横穿高代价台阶！)
     │                       ▲
     ▼   ┌───────────────┐   │
     └───┤  STAIR / ROUGH ├───┘      (A* 辛苦搜索出的低代价平地绕行路径)
         └───────────────┘
```

为此，[`AStarPlanner::hasLineOfSight`](file:///home/wgk/my_nav_ws/src/my_nav/src/astar_planner.cpp#L194-L228) 与 [`simplifyPathLOS`](file:///home/wgk/my_nav_ws/src/my_nav/src/astar_planner.cpp#L230-L266) 在贪心向后拉直时施加**双重硬约束**：
1. **净空下界**：路径上每个光栅格满足 $\text{ESDF}(x, y) \ge r_{\text{robot}} + \text{los\_margin}$；
2. **可通行代价上界（核心保护）**：沿线任何栅格的地形代价不得超过当前原路径段最大可通行代价加上容差 `los_max_trav_increase`（默认 `0.15f`）：
   $$T(x, y) \le \max_{p \in \text{raw}[a..b]} T(p) + \Delta T_{\text{los}}$$
只要拉直连线企图抄近道切入高代价台阶、斜坡或复杂地形区，LOS 立即返回 `false`，强行保留平地绕行拐点并交由后端优化。

---

## 四、前端输出与后端衔接契约

经过本章处理后，前端向第 80 章后端交付两类精准输入：
- **2D `SCU-TDT-V1` 路线**：输出经改进 DP 抽稀后的稀疏路标点（含长直道固定步长防甩尾重采样点） $\to$ 供 `SfcSquare` 构建方形安全走廊与 `Minimum Snap` 求解；
- **2.5D `my_nav` 路线**：输出等距重采样点与防切台阶拐点 $\to$ 供 `BSplineOptimizer` 反解初始均匀三次 B 样条控制多边形并执行 L-BFGS 光顺。
