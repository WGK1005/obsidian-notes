---
title: 50_环境表征与代价地图_SignedESDF_2.5D高程地形与混合地图详解
tags:
  - 环境表征
  - 代价地图
  - ESDF
  - 2.5D高程图
  - 可通行性分析
  - 动态掩码
  - my_nav
created: 2026-12-17
aliases:
  - 环境表征与代价地图
  - SignedESDF与高程代价图
  - 2.5D可通行性分析
---

> [!abstract] 本章定位与逻辑承接
> 经过前四章（[[10_数学底座_三维刚体变换_李代数与流形优化]] $\to$ [[20_硬件底层_传感器机理与时空标定工程实践]] $\to$ [[30_SLAM建图_FAST-LIO2紧耦合激光惯导核心剖析]] $\to$ [[40_全局重定位_Open3D无先验冷启动GlobalMatcher_V2详解]]），系统已经获得全局一致性点云地图与实时 6-DoF 位姿；结合上游 [[01_自研2cm楼梯高程图与RC2027_187点感知契约全复盘]]，机器人还拥有 $5\sim 10\text{ Hz}$ 的局部 $4\text{m}\times 4\text{m}$ 高程栅格。
>
> 但**原始占据栅格、离散点云或高程值并不能直接交给规划器求解**。本章解决的核心命题是：**如何把底层感知输出，统一建模为“硬碰撞距离场（Signed ESDF）+ 动态图层掩码 + 2.5D 连续可通行代价场 + 先验/局部混合地图”？**
>
> 关联总纲：[[00_SLAM全栈学习路径与建图项目总览]] · 下一章：[[60_前端搜索基础_Dijkstra与A星图搜索理论详解]]

---

## 一、精确欧氏有符号距离场（Signed ESDF）

无论前端路径搜索还是后端梯度优化，都需要高频回答两个问题：**“任意连续位置离最近障碍物有多远？”** 以及 **“往哪个方向推能最快脱离障碍物？”** 若用暴力枚举所有障碍物点，复杂度高达 $\mathcal{O}(N \times M)$，无法实时运行。

`SCU-TDT-V1`（[`yastar.cpp:577-744`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/YAstar/yastar.cpp#L577-L744)）与 `my_nav`（[`grid_map.cpp:17-58`](file:///home/wgk/my_nav_ws/src/my_nav/src/grid_map.cpp#L17-L58), [`412-447`](file:///home/wgk/my_nav_ws/src/my_nav/src/grid_map.cpp#L412-L447)）均实现了 **Felzenszwalb & Huttenlocher (2012) 线性时间欧氏距离变换**，以严格 $\mathcal{O}(W \times H)$ 复杂度计算全图精确欧氏距离。

### 1.1 一维抛物线下包络数学建模

设一维网格上离散位置 $q \in \{0, 1, \dots, n-1\}$ 的初始种子代价为 $f(q)$（障碍格 $f(q)=0$，自由格 $f(q)=+\infty$）。一维平方欧氏距离变换定义为：
$$\mathcal{D}(p) = \min_{q} \Big((p - q)^2 + f(q)\Big)$$

几何上，每个障碍物点 $q$ 在空间中定义了一条顶点为 $(q, f(q))$、开口向上的抛物线 $g_q(p) = (p-q)^2 + f(q)$，全局变换 $\mathcal{D}(p)$ 恰好是这一簇抛物线的**下包络线（Lower Envelope）**。任意两条顶点位于 $s < q$ 的抛物线交点横坐标为：
$$(x - s)^2 + f(s) = (x - q)^2 + f(q) \implies x = \frac{\big(f(q) + q^2\big) - \big(f(s) + s^2\big)}{2(q - s)}$$
按此交点单调递增维护有效抛物线栈，一次线性扫描即可完成一维精确变换。

### 1.2 二维可分离扫描与双通 Signed ESDF

利用二维平方距离的天然可分离性：
$$\mathcal{D}(x, y) = \min_{x'}\!\left((x - x')^2 + \min_{y'}\!\Big((y - y')^2 + f(x', y')\Big)\right)$$
先逐列、再逐行各执行一次一维变换，最后开方并乘以栅格分辨率 $r$ 即可获得精确欧氏距离。

在此基础上，[`GridMap::computeESDF()`](file:///home/wgk/my_nav_ws/src/my_nav/src/grid_map.cpp#L412-L447) 执行**两趟距离变换**构造**有符号距离场（Signed ESDF）**：
1. **Pass A（外部正距离）**：以占据格（`occupancy >= 50`）为 0 种子，算出自由区到最近障碍边界的正距离 $d_+(x,y) \ge 0$；
2. **Pass B（内部负深度）**：以自由格为 0 种子，算出障碍内部到最近自由边缘的穿透深度 $d_-(x,y) > 0$；
3. **合并**：
   $$d_{\text{signed}}(g_x, g_y) = \begin{cases} d_+(g_x, g_y), & \text{自由栅格} \\ -d_-(g_x, g_y), & \text{占据栅格} \end{cases}$$

> [!important] 为什么必须使用 Signed ESDF？
> 若障碍内部距离全为 $0$，一旦 B-Spline 采样点或 MPPI 足迹点偶发落入障碍内部，势场梯度将瞬间归零，优化器无法得知该往哪边推回自由空间；引入负深度后，障碍物内部同样存在清晰的单调外推梯度。

### 1.3 双线性插值与解析偏导算子（`sampleFieldBilinearWithGrad`）

离散栅格的梯度存在阶跃跳跃，无法直接用于 L-BFGS 等拟牛顿优化。[`sampleFieldBilinearWithGrad`](file:///home/wgk/my_nav_ws/src/my_nav/src/grid_map.cpp#L516-L565) 对连续世界坐标 $(w_x, w_y)$ 做半格对齐归一化偏移：
$$g_x = \frac{w_x - x_0}{r} - 0.5, \qquad g_y = \frac{w_y - y_0}{r} - 0.5$$
记左下整数索引 $(x_0, y_0) = (\lfloor g_x \rfloor, \lfloor g_y \rfloor)$、小数偏移 $t_x = g_x - x_0,\; t_y = g_y - y_0 \in [0, 1)$ 及四角标量值 $d_{00}, d_{10}, d_{01}, d_{11}$，则连续值与解析梯度分别为：
$$f(w_x, w_y) = (1-t_x)(1-t_y)d_{00} + t_x(1-t_y)d_{10} + (1-t_x)t_y d_{01} + t_x t_y d_{11}$$
$$\frac{\partial f}{\partial w_x} = \frac{(d_{10}-d_{00})(1-t_y) + (d_{11}-d_{01})t_y}{r}, \qquad \frac{\partial f}{\partial w_y} = \frac{(d_{01}-d_{00})(1-t_x) + (d_{11}-d_{10})t_x}{r}$$
该函数在 `GridMap` 中同时服务于 `getESDFWithGrad()` 与 `getTraversabilityWithGrad()`。

---

## 二、2D 平面势场设计与 64 位位运算动态掩码

在二维平面导航（`SCU-TDT-V1`）下，基于 ESDF 即可构建轻量高效的代价与动态更新体系：

### 2.1 三段式人工势场代价函数

[`scu_recovery_tracker.hpp:80-85`](file:///home/wgk/decision_planning/SCU-TDT-V1/include/scu_tdt_v1/scu_recovery_tracker.hpp#L80-L85) 将欧氏距离 $d = \text{SDF}(x, y)$ 映射为三段式连续引导势场：
$$\text{Cost}(d) = \begin{cases}
500.0, & 0 \le d \le 0.22\text{ m} \quad (\text{禁止区：底盘物理碰撞}) \\
28.0 \times \left(\dfrac{0.50 - d}{0.50 - 0.22}\right)^2 + \dfrac{0.20}{d + 0.10}, & 0.22\text{ m} < d \le 0.50\text{ m} \quad (\text{挤压区：窄道平滑排斥}) \\
\dfrac{0.20}{d + 0.10}, & d > 0.50\text{ m} \quad (\text{通行区：自动向走廊中轴居中})
\end{cases}$$

### 2.2 64 位位掩码多层动态障碍管理（`Mask`）

为避免 20Hz 雷达点云更新时反复拷贝整张浮点代价图，[`yastar.hpp:23-67`](file:///home/wgk/decision_planning/SCU-TDT-V1/src/YAstar/yastar.hpp#L23-L67) 用单个 64 位无符号整数（`unsigned long long`）的 64 个 bit 表示最多 64 个独立感知图层：
- 写入某图层 `curlayer`：`tgt |= (1ULL << (curlayer % 64))`；清除则按位与非 `tgt &= ~(1ULL << ...)`；
- 碰撞查询 `masked(x, y)` 仅需单次非零判断即可并发核验全部 64 层；
- 配合时间戳数组 `layerTimes[i]`，超过 `1.0 s` 未刷新的动态图层自动过期复用，实现零内存碎片动态滑动感知。

---

## 三、2.5D 高程图到可通行代价地图的几何建模（`my_nav`）

当场景从 2D 平地升级到包含台阶、斜坡、轮胎阵、砖木坑的足式赛场时，非 0 即 100 的二值占据假设会**把规整台阶误杀为垂直墙壁**。[`ElevationCostmapAnalyzer`](file:///home/wgk/my_nav_ws/src/my_nav/include/my_nav/elevation_costmap.hpp#L111-L129) 通过 **4-Pass 几何分析流水线**，将 $2\text{ cm}$ 精细高程图 `ElevationGrid`（空洞严格以 `NaN` 与 `validity == 0` 标识）转化为包含软代价与精确地形语义 `TerrainType` 的代价表征。

```mermaid
flowchart LR
    In["ElevationGrid (2cm @ z + validity)"] --> P1["Pass 1: runSpikeFilter<br/>孤立正毛刺剔除"]
    P1 --> P2["Pass 2: runHoleFill<br/>对侧支撑约束 + 坎边保边分位数补洞"]
    P2 --> P3["Pass 3: 双尺度 + 双聚类地形判别<br/>FLAT / SLOPE / STAIR / ROUGH / LETHAL"]
    P3 --> P4["Pass 4: enable_despike_lethal<br/>孤立致命格清理 (绕桩关闭)"]
    P4 --> Proj["applyToGridMap<br/>忽略UNKNOWN · 2cm->5cm风险最保守投影"]
```

### 3.1 Pass 1：非对称正向毛刺剔除（`runSpikeFilter`）

深度图飞点常在台阶沿产生单点尖刺。在有效 8 邻域（$|\mathcal{N}_8| \ge 4$）上统计高程支撑数 $c_{\text{sup}} = \sum_{q\in\mathcal{N}_8} \mathbb{I}(|z_q - z_p| \le 0.04\text{ m})$ 与邻域中位数 $z_{\text{med}}$。仅当**支撑孤立（$c_{\text{sup}} \le 1$）且正向突出 $z_p - z_{\text{med}} > 0.10\text{ m}$** 时将其置回 `NaN`。真实墙体与台阶踏面因具备连续邻接支撑（$c_{\text{sup}} \ge 2$）而完好保留。

### 3.2 Pass 2：对侧支撑保边补洞（`runHoleFill`）

针对传感器斜视遮挡产生的内部空洞，执行最多 3 轮修补，须同时满足：
1. 8 邻域有效点数 $\ge 4$；
2. **对侧夹持约束（Opposite Support）**：以下 4 个共线对偶方向至少成立一组：
   $$(-1,0)\&(1,0),\quad (0,-1)\&(0,1),\quad (-1,-1)\&(1,1),\quad (-1,1)\&(1,-1)$$
   此条件在拓扑上严禁向未知视野外侧或悬崖外沿外推填充，彻底防止悬崖被“填平”；
3. **保边分位数赋值**：当邻域高程极差 $\Delta z > 0.08\text{ m}$（处于台阶踢面阴影处）时，取下四分位数 $z_{(\lfloor n/4\rfloor)}$ 而非均值/中位数，防止把直角坎边糊成斜坡；同时给补洞格（`validity = 1`）追加 `filled_cell_penalty = 0.12`。

### 3.3 Pass 3：“双尺度 + 双聚类”不误杀台阶判据

为避免单窗口平面拟合在台阶边缘算出虚假大倾角，构建两层同心圆邻域：
- 微观步长窗 $\mathcal{W}_{\text{step}}$：$R_{\text{step}} = 0.08\text{ m}$；
- 宏观倾角窗 $\mathcal{W}_{\text{macro}}$：$R_{\text{macro}} = 0.28\text{ m}$（采样步距 `2`）。

当 $\mathcal{W}_{\text{step}}$ 有效比例 $\ge 0.60$ 时，对窗口内高程升序排序并按 `trim_ratio = 0.05` 两端截尾，得截尾高差 $h_{\text{step}} = z_{(n-1-k)} - z_{(k)}$，分三路判别：

1. **平地与连续缓坡（$h_{\text{step}} \le h_{\text{flat}} = 0.05\text{ m}$）**：
   用局部坐标偏移 $(\Delta x_i, \Delta y_i, z_i)$ 建立 $3\times 3$ 正规方程，通过 `Eigen::LDLT` 求解最小二乘平面 $\hat{z} = a\Delta x + b\Delta y + c$，得到局部倾角 $\theta = \arctan(\sqrt{a^2+b^2})$ 与残差 RMS 粗糙度 $r$。若 $\theta \le 0.56\text{ rad}$ 且 $r \le 0.05\text{ m}$，按 $\theta < 0.09\text{ rad}, r < 0.02\text{ m}$ 细分为 `FLAT` 或 `SLOPE`，软代价采用带噪底死区（`roughness_deadband = 0.015 m`）的加权归一化表达：
   $$c_{\text{soft}} = \text{clamp}\!\left(w_{\text{slope}}\frac{\theta}{\theta_{\max}} + w_{\text{rough}}\frac{\max(0, r - r_{\text{deadband}})}{r_{\max}} + c_{\text{fill}},\; 0,\; 0.99\right)$$

2. **疑似台阶分支（$h_{\text{flat}} < h_{\text{step}} \le h_{\max} = 0.24\text{ m}$）**：
   以 $z_{\text{mid}} = \frac{1}{2}(z_{\text{low}} + z_{\text{high}})$ 及过渡带宽 $\Delta b = 0.15\,h_{\text{step}}$，将点集划分为下踏面 $\mathcal{L}$（$z \le z_{\text{mid}}-\Delta b$）、上踏面 $\mathcal{U}$（$z \ge z_{\text{mid}}+\Delta b$）与立面过渡带 $\mathcal{M}$，执行**四重联合校验**：
   - **双峰比例与擦边兼容**：满足对称双层（`dual_tread`：$n_L, n_U \ge 0.15n, n_M \le 0.35n$）或踏面靠边擦边条件（`grazing_tread`：$n_L, n_U \ge 1, \max(n_L, n_U) \ge 0.70n, n_M \le 0.15n$）；
   - **二维质心空间分离度**：上下层在 $XY$ 平面质心间距 $\|\mathbf{c}_U - \mathbf{c}_L\|_2 \ge 0.35\, R_{\text{step}}$，精确区分“一侧低、一侧高”的规整台阶与“高低混杂重合”的乱石碎砖；
   - **双层各自平整度**：$\mu_U - \mu_L \le h_{\max}$ 且 $\max(\sigma_L, \sigma_U) \le 0.030\text{ m}$；
   - **宏观坡度校验**：在 $\mathcal{W}_{\text{macro}}$ 拟合倾角 $\theta_{\text{macro}} \le 0.70\text{ rad}$，剔除同样具有平整顶面的高墙/断崖。
   四项全过即标为 `TerrainType::STAIR`（`occupancy = 0`），赋软代价 `stair_base_cost + stair_height_weight * (h_step / h_max) + fill_pen`。

3. **高差越界与复杂可踏区开关（`allow_rough_traversable`）**：
   对超过单步平缓阈值或未能通过台阶四重校验的区域，默认判为 `LETHAL`（`occupancy = 100`）；但在轮胎阵、砖木坑、梅花桩模式下开启 `allow_rough_traversable = true`，只要局部高差 $\le \text{rough\_max\_height}$ 且宏观倾角 $\le 0.70\text{ rad}$，放行为 `TerrainType::ROUGH`（`occupancy = 0`）并施以 `0.75~0.80` 高软代价，交由规划“平地优先绕行、必经时低速放行”。

### 3.4 Pass 4 与细格到粗格保守投影

Pass 4 `enable_despike_lethal` 将周围无任何其他 `LETHAL` 且有 $\ge 4$ 个可通行邻域的孤立致命格还原为邻域代价中位数（在绕桩模式 `SLALOM` 下必须关闭以保护 $\phi 100\text{ mm}$ 细杆）。

随后 [`applyToGridMap`](file:///home/wgk/my_nav_ws/src/my_nav/src/elevation_costmap.cpp#L586-L666) 将 $2\text{ cm}$ 分析结果写入 $5\text{ cm}$ 规划 `GridMap`：**严格跳过 `UNKNOWN` 像元**（保护未观测区域的先验底图），落入同一粗格的细格按**风险最保守聚合**：占据取 `OR`、可通行代价取 `max`、地形类别按 `LETHAL > ROUGH > STAIR > SLOPE > FLAT > UNKNOWN` 取最高级、高程取均值。

---

## 四、双层混合地图更新与重规划触发（`GridMap` + `NavEngine`）

针对比赛场地“全局结构赛前已知 + 局部突发位置偏差/障碍”的特点，[`NavEngine`](file:///home/wgk/my_nav_ws/src/my_nav/src/nav_engine.cpp#L111-L186) 构建了**全局先验快照 + 局部滚动覆写**架构：
1. **全局静态先验（`loadGlobalElevationMap`）**：赛前地图分析写入 `GridMap` 后，调用 `saveStaticPrior()` 备份 `occupancy`、`traversability`、`terrain`、`elevation` 四层完整快照；
2. **局部实时覆写（`ingestLocalElevationMap`）**：每帧 $4\text{m}\times 4\text{m}$ 实时局部高程图到达时：
   - 先调用 `restoreStaticPrior()` 还原全局静态底图（自动消除历史动态障碍留下的“残影鬼墙”）；
   - 将局部高程分析结果保守投影覆写到当前视野区域，并重新执行 $\mathcal{O}(W\cdot H)$ 双通 `computeESDF()`；
   - 调用 `isActivePathBlocked()` 沿当前活跃路径前方 `replan_check_horizon`（`3.0 m`）检测碰撞；若已有路径被新障碍或悬崖阻断，立即触发上游重规划。
