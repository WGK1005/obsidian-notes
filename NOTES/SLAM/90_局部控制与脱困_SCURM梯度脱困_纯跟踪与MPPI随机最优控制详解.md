---
title: 90_局部控制与脱困_SCURM梯度脱困_纯跟踪与MPPI随机最优控制详解
tags:
  - 局部规划
  - MPPI
  - 纯跟踪
  - 故障脱困
  - 随机最优控制
  - 调参实战
  - my_nav
  - SCU-TDT
created: 2026-12-17
aliases:
  - 局部控制与MPPI
  - MPPI原理与调参
  - SCURM与PurePursuit
---

> [!abstract] 本章定位与核心命题
> 后端优化产出的平滑轨迹只是**几何/参考层**的理想路线。真机在执行时仍面临四大局部挑战：**初始位置卡入障碍膨胀区死锁**、**实时突发微小障碍绕行**、**真实多边形足迹的防撞与加减速动力学约束**，以及**靠近台阶/崎岖地带的提前减速**。
>
> 本章聚焦规划流水线的**第三层——高频局部跟踪与动力学控制**：首先剖析 `SCURM 自由空间梯度脱困` 与 `前馈 + Pure Pursuit` 的原理及局限；随后深入推导 **`my_nav` 自研纯 C++ `MPPI`（模型预测路径积分）控制器的完整数学理论、五大工程增强机制与六大实战症状调参指南**。
>
> 关联总纲：[[00_SLAM全栈学习路径与建图项目总览]] · 上一章：[[80_后端轨迹优化_MinimumSnap走廊QP与三次B样条LBFGS详解]] · 下一章：[[100_赛场工程架构_RC2027分关卡调度与足式运控接口契约详解]]

---

## 一、故障自愈：SCURM 自由空间梯度脱困（`SmartFreeSpaceRecovery`）

在实机急刹超调、外力推搡或开机重定位存在偏差时，机器人中心可能落入障碍膨胀层（`ESDF < robot_radius`），导致全局 A\* 直接报错拒绝规划而永久死锁。

`SCU-TDT-V1`（[`scu_recovery_tracker.hpp:170-208`](file:///home/wgk/decision_planning/SCU-TDT-V1/include/scu_tdt_v1/scu_recovery_tracker.hpp#L170-L208)）设计了自适应锚点逃逸机制：
1. 在半径 $r \in [0.10\text{ m}, 1.20\text{ m}]$、36 个离散航向扇形向外搜索合法自由点；
2. 以 $\text{Score} = \text{SDF}(\text{cand}) - 0.35\, r$ 综合评估开阔度与移动成本，择优作为逃逸锚点与规划重启动起点；
3. 计算机体坐标系下逃逸矢量 $(v_{x,\text{body}}, v_{y,\text{body}})$：全向底盘直接沿合力矢量低速平移，差速底盘支持安全区在后方时主动倒车脱困。

---

## 二、几何跟踪基线：前馈 + Pure Pursuit 与其适用边界

在 2D 开阔平地上，[`scu_recovery_tracker.hpp:376-455`](file:///home/wgk/decision_planning/SCU-TDT-V1/include/scu_tdt_v1/scu_recovery_tracker.hpp#L376-L455) 采用**多项式轨迹前馈速度 $\mathbf{v}_{\text{ff}}$ + 前视点纯跟踪几何纠偏**：设前视距离 $L$、前视点在车体坐标系的横向偏差为 $e_y$，由圆弧几何 $2 R e_y = L^2$ 导出期望转向角速度：
$$\omega = \frac{2 v_x}{L^2} e_y$$

然而在 **ROBOCON 2027 足式赛场** 复杂障碍下，`PurePursuit` 存在三项本质短板，使其**只能用于平地高速转场**：
1. 无法处理加减速物理限幅与预测时域前瞻避障；
2. 仅沿一条参考几何线追点，无法把**八边形真实足迹**旋转投射到每个预测位姿上做实时 ESDF 防撞；
3. 不会主动检查前方路面是否为 `STAIR` / `ROUGH` 并触发提前限速（如 `stair_max_vx`）。

这正是足式导航必须全面引入 **MPPI** 的根本动因。

---

## 三、MPPI 随机最优控制：完整数学理论推导

**MPPI（Model Predictive Path Integral Control）** 是一种不依赖代价函数可微性的**采样型随机最优控制器**。对于非凸障碍、离散地形跳变、碰撞惩罚阶跃等不可导场景，传统梯度 MPC 极易卡死或发散，而 MPPI 通过**“控制序列随机采样 + 动力学前向推演 + 信息论指数加权平均”**给出全局平滑的时变控制序列。

### 3.1 信息论自由能对偶与路径积分更新律

考虑离散非线性运动学系统 $\mathbf{x}_{t+1} = \mathbf{F}(\mathbf{x}_t, \mathbf{u}_t)$，设注入控制序列为 $\mathbf{u}_t = \mathbf{v}_t + \boldsymbol{\epsilon}_t$（$\mathbf{v}_t$ 为名义控制，$\boldsymbol{\epsilon}_t \sim \mathcal{N}(\mathbf{0}, \Sigma)$）。在时域 $T$ 内求解随机最优控制问题：
$$\min_{\mathbf{v}_{0:T-1}} \; \mathbb{E}\!\left[ \phi(\mathbf{x}_T) + \sum_{t=0}^{T-1} q(\mathbf{x}_t) + \frac{\lambda}{2}\sum_{t=0}^{T-1} \mathbf{v}_t^T \Sigma^{-1} \mathbf{v}_t \right]$$

根据 Feynman-Kac 引理与 KL 散度自由能变分对偶原理（Williams et al., 2017）：当用受控分布 $Q$ 与零均值先验分布 $P$ 之间的 KL 散度 $\lambda\, D_{\text{KL}}(Q\|P)$ 度量控制信息代价时，最优路径分布 $Q^*$ 满足 **Gibbs/Boltzmann 指数形式**：
$$dQ^*(\mathbf{U}) \propto \exp\!\left( -\frac{1}{\lambda} S(\mathbf{X}, \mathbf{U}) \right) dP(\mathbf{U})$$
其中 $S(\mathbf{X}, \mathbf{U})$ 为状态代价。在实际工程中，我们围绕当前名义序列 $\mathbf{U}^{\text{nom}}$ 做**重要性采样（Importance Sampling）**，利用 Radon-Nikodym 导数做分布变换 $\frac{dP}{dQ_{\text{nom}}}$，由此自然在指数代价中导出一项控制偏移交叉惩罚（对应代码中 `updateControlSequence()` 的 `ctrl_cost` 项）：
$$S_{\text{total}}^{(b)} = S_{\text{state}}^{(b)} + \gamma \sum_{t=0}^{T-1} \big(\mathbf{u}_t^{\text{nom}}\big)^T \Sigma^{-1} \big(\mathbf{u}_t^{(b)} - \mathbf{u}_t^{\text{nom}}\big)$$

对采样得到的 $B$ 条（默认 `batch_size = 200`）候选轨迹做平移防溢出的指数加权更新：
$$w^{(b)} = \frac{\exp\!\left(-\frac{S^{(b)} - S_{\min}}{\lambda}\right)}{\sum_{k=1}^{B} \exp\!\left(-\frac{S^{(k)} - S_{\min}}{\lambda}\right)}, \qquad \mathbf{u}_t^{\text{nom}} \leftarrow \sum_{b=1}^{B} w^{(b)} \mathbf{u}_t^{(b)}$$

### 3.2 温度 $\lambda$ 与基于有效样本数（ESS）的自适应二分调节

温度 $\lambda$ 控制投票的“集中度”：$\lambda \to 0$ 退化成“赢家通吃单条赌博”，控制高频抖动；$\lambda \to \infty$ 退化成“好坏平均和稀泥”，可能直接撞障。

[`MPPIController::selectTemperature`](file:///home/wgk/my_nav_ws/src/my_nav/src/mppi_controller.cpp#L565-L601) 采用蒙特卡洛有效样本数（Effective Sample Size）：
$$\text{ESS}(\lambda) = \frac{\left(\sum_{b=1}^{B} w^{(b)}(\lambda)\right)^2}{\sum_{b=1}^{B} \big(w^{(b)}(\lambda)\big)^2} \in [1, B_{\text{valid}}]$$
由于 $\text{ESS}(\lambda)$ 关于 $\lambda$ 严格单调递增，系统在 $[\lambda_{\min}, \lambda_{\max}]$（`[0.15, 2.50]`）上执行 24 步二分搜索，使每个周期恒定自动维持 $\text{ESS} / B_{\text{valid}} \approx \text{target\_ess\_ratio}$（默认 `0.30`，即始终由最优质的约 30% 轨迹平滑投票）。

---

## 四、`my_nav::MPPIController` 的五大工程级实现机制

对照 [`mppi_controller.hpp`](file:///home/wgk/my_nav_ws/src/my_nav/include/my_nav/mppi_controller.hpp) 与 [`mppi_controller.cpp`](file:///home/wgk/my_nav_ws/src/my_nav/src/mppi_controller.cpp)，20Hz（`model_dt = 0.05 s`，预测 `time_steps = 30` 步 $= 1.5\text{ s}$）闭环围绕五大核心保障展开：

1. **AR(1) 时序相关噪声 + Antithetic 反对称采样 + 先验候选注入**：
   - 使用一阶自回归滤波替代白噪声：`vx_alpha = 0.80, wz_alpha = 0.88`，按 $\epsilon_t = \alpha \epsilon_{t-1} + \sqrt{1 - \alpha^2}\,\sigma z_t$ 生成平滑可执行的候选速度曲线；
   - 前 $B/2$ 条与后 $B/2$ 条取反对称成对（$+\epsilon / -\epsilon$），蒙特卡洛方差减半；
   - 前 6 条强制注入确定性先验（保持名义、原地左/右转、中速直行、全向左右横移），确保极端路口永不集体崩溃。
2. **加减速一步钳位的前向 Rollout**：
   支持差速 `(vx, wz)` 与全向 `(vx, vy, wz)` 双底盘（`omni_mode`），推演每一步均受 `max_ax, max_ay, max_az` 与速度上下限物理钳位。
3. **多 Critic 联合打分（`evaluateCritics`）**：
   - **足迹多点 ESDF 碰撞 + 2.5D 地形代价**：旋转足迹多边形（默认八边形+中心）至世界系查 `getSignedESDFBilinear`，任一点进入碰撞距离（`0.02 m`）直接施加硬罚 `1.0e5`；安全裕度 `esdf_safe_distance`（`0.38 m`）内施加二次排斥；并叠加沿线 `traversability_weight` 软代价；
   - **`PathFollowCritic`**：将轨迹末端拉向路径前方 `horizon_dist` 前瞻点，防止停滞；
   - **`PathTrackingCritic`**：滑动窗口折线投影算出带符号横向误差 $e_{\text{lat}}$ 与局部曲率 $\kappa$，自动计算过弯限速目标 $v_{\text{curve}} = \frac{v_{\max}}{1 + g_\kappa |\kappa|}$；差速模式下用平滑收敛角引导切回中心线，全向模式下直接分配横向修正速度，并在时域上以 `time_discount = 0.96` 折扣加权。
4. **多峰平均陷阱（Bimodal Averaging Trap）校验与回退**：
   若障碍物左右两侧各有一簇好轨迹，期望加权后的平均控制量可能正好直穿柱子中心！[`validatePredictedTrajectory`](file:///home/wgk/my_nav_ws/src/my_nav/src/mppi_controller.cpp#L698-L718) 对最终平均轨迹执行足迹 ESDF 二次硬验碰，一旦碰撞立即回退挑选单个代价最低的安全候选序列。
5. **2.5D 地形前瞻限速与滚动热启动**：
   检查自身、前方 `0.20 m` 及 `terrain_lookahead_dist`（`0.45 m`）内是否进入 `STAIR` / `ROUGH` 或高代价区，命中则将线速度钳位至 `stair_max_vx`（`0.35 m/s`）与 `stair_max_vy`（`0.15 m/s`）；输出控制量后通过 `shiftControlSequence()` 左移序列一格实现下一帧热启动。

---

## 五、MPPI 实战调参方法论与症状-参数映射表

调参必须遵循**“① 物理包络/加减速边界 $\to$ ② 空地直线与急弯手感 $\to$ ③ ESDF 安全排斥距 $\to$ ④ 地形限速”**四步顺序：

| 实战症状 | 底层根因分析 | 核心调整策略 | 过度调整副作用 |
| :--- | :--- | :--- | :--- |
| **直线/低速画龙抖动** | 角度采样方差过大、参与投票样本偏少、角速度阻尼弱 | 提高 `wz_alpha`（`0.88->0.92`）、减小 `wz_std`（`0.45->0.30`）、提高 `target_ess_ratio`（`0.30->0.45`）、增大 `yaw_rate_error_weight` | 急弯转向变肉、响应变慢 |
| **窄门/单木桥门口犹豫** | `esdf_safe_distance` 大于通道半宽，两边排斥力把车挤在门口 | 压小 `esdf_safe_distance` 贴近足迹半径（如 `0.22~0.26`）、降低 `esdf_repulsion_weight`、按真实包络缩紧 `robot_radius` | 开阔地绕障贴边余量变小 |
| **过弯切内角或外甩** | 末端前瞻拉力过强 / 横向纠偏与过弯降速不足 | 切内角：升 `lateral_error_weight`、降 `path_follow_weight`；外甩：升 `curvature_gain`（`1.2->2.2`） | `lateral_error_weight` 过高会限制局部绕障幅度 |
| **临场避障反应迟钝** | 加速度限幅保守或单周期迭代探索深度不够 | 核准 `max_az`/`max_wz`、增大 `wz_std`、将 `iteration_count` 设为 `2`、略降 `time_discount` | `iteration_count` 翻倍消耗双倍算力 |
| **不敢上台阶或冲坡过猛** | 台阶软代价高于推进收益，或提前减速视距偏短 | 不敢上：降 `traversability_weight`（`4.0->1.0`）；冲太猛：降 `stair_max_vx`、拉长 `terrain_lookahead_dist`（`0.45->0.60`） | 过早限速会拖慢平地转场节奏 |
| **全向模式斜飘乱扭头** | 侧向速度采样过于自由，控制器用横移偷懒不转头 | 减小 `vy_std`（`0.18->0.10`）、提高 `heading_error_weight`（`8.0->14.0`） | 窄缝平行侧移灵活性略降 |
