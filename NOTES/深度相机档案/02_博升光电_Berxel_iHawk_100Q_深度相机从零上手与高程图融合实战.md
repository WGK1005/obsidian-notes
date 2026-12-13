---
title: 02_博升光电_Berxel_iHawk_100Q_深度相机从零上手与高程图融合实战
tags:
  - 深度相机档案
  - 博升光电
  - Berxel
  - iHawk_100Q
  - iToF
  - 高程图
  - Mid-360融合
  - ROS2
created: 2026-12-13
aliases:
  - Berxel 100Q实战档案
  - 博升光电100Q
  - iHawk 100Q指南
---

> [!abstract] 档案摘要
> **博升光电 Berxel iHawk 100Q** 是一款高精度 **iToF（间接飞行时间）深度相机**，近距盲区仅 **$0.30\text{ m}$**、典型精度可达 **$\pm 1\text{ mm} @ 60\text{ cm}$**。
> 在团队自研系统中，100Q 主要与 **Livox Mid-360** 刚性组合，用于 **楼梯踏面精细化补盲** 与 **RC 2027 复合障碍 $2\text{ cm}$ 高程建图**（对应脚本见 `~/agras_mid360/` 与 `~/elevation_ws/src/stair_elevation_mapper/`）。
>
> 上级总览：[[00_深度相机档案_技术路线选型矩阵与通用排错指南]] · 激光雷达搭档：[[04_大疆览沃_Livox_Mid-360_全向固态激光雷达从零上手与避坑实战]] · 下游融合：[[01_自研2cm楼梯高程图与RC2027_187点感知契约全复盘]]

---

## 一、物理测量机理与硬件规格

与依赖双目/散斑视差三角测距的结构光相机不同，iHawk 100Q 通过调制连续波红外光束并测量发射与回波信号之间的相位差直接反算每个像素点的距离，因此在无纹理台阶踏面、狭窄立面上也能给出极密、无视差遮挡阴影的深度矩阵。

```mermaid
flowchart LR
    subgraph iHawk100Q["Berxel iHawk 100Q → stair_elevation_node 高程融合链路"]
        ToF["640×400 @ 30Hz iToF 纯深度流<br/>/depth/depth_raw (16UC1/mono16, mm)"] --> Proj["depth_projector.cpp<br/>stride=1/2 降采样 + 0.30~2.20m 门限"]
        Info["/depth/camera_info (CameraInfo)"] --> Proj
        Proj --> Jump["4邻域自适应飞点剔除<br/>jump > max(0.04, 0.025*d) + 零边腐蚀"]
        Jump --> Var["距离平方方差 + 单格降级兜底<br/>valid_ratio < 5% 触发 degraded 仅用LiDAR"]
        Var --> Grid["RollingElevationGrid (2 cm)<br/>depth_init_confirm_hits=2 双帧确认入图"]
    end
```

### 1.1 核心硬件与默认配置参数表

| 参数项 | 实测 / 配置规格 | 源码与工程依据 |
| :--- | :--- | :--- |
| **视场角 FOV** | **$72^\circ(\text{H}) \times 50.5^\circ(\text{V})$** | `quadruped_stairs_lidar_100q.yaml` |
| **深度分辨率 / 编码** | **$640 \times 400$ @ $30\text{ Hz}$**，`16UC1 / mono16`（`mm`，`depth_scale: 0.001`） | `rc_student_mid360_100q.yaml` |
| **工作范围与高精区** | 硬件量程 $0.30 \sim 8.0\text{ m}$；近距典型 **$\pm 1\text{ mm} @ 60\text{ cm}$** | 高程融合截取 `min_range: 0.30`、`max_range: 2.20` |
| **核心优势场景** | 机头前脚下 $0.15\sim 1.8\text{ m}$ 楼梯踏面、绕桩边缘密集补盲 | 与 Mid-360（$360^\circ$ 非重复扫描）近远互补 |

---

## 二、ROS 2 驱动隔离加载与实测外参标定

### 2.1 SDK 隔离加载（严禁交叉 `source` 工作区）
100Q 的 ROS 2 驱动 `berxel_camera_ros2` 依赖 `BerxelSDK` 动态库。在 `run_rc_student_perception.sh` / `run_stairs_depth_mapping.sh` 中的加载方式如下：

```bash
# 只按 package.bash 精准注入 Berxel，严禁整包交叉 source 其他 workspace 的 ros_env.sh
BERXEL_PKG_BASH="$PERCEPTION_ROOT/livo2_mapping_ws/install/berxel_camera_ros2/share/berxel_camera_ros2/package.bash"
export BERXEL_SDK_LIBRARY="$HOME/thirdparty/BerxelSDK"
export LD_LIBRARY_PATH="$HOME/thirdparty/BerxelSDK/libs:$LD_LIBRARY_PATH"
source "$BERXEL_PKG_BASH"
```

- **默认输出模式**：实机推荐只开启纯深度流配置文件 `berxel_ihawk_100Q_depth.yaml` 或 `berxel_ihawk_100Q_realtime.yaml`（关闭 RGB，降低边缘端 CPU 与 USB 带宽压力）；
- **限频转发模式**：离线高保真建图脚本 `run_stairs_depth_mapping.sh` 通过 `tools/depth_relay_throttle.py` 将 `/berxel_cloudpoint` 限频为 `6.0 Hz`（`--out-topic /berxel/depth_points_throttled`）供大地图融图。

### 2.2 已标定刚性外参档案（Mid-360 `body` $\to$ Berxel 100Q）
团队针对实机**倒挂刚性支架方案**（100Q 反挂在 Mid-360 正下方偏前）和**机械狗前视倾装方案**，分别记录了可复现外参（源码：`~/agras_mid360/tools/verify_rigid_extrinsic.py`、`run_stairs_depth_mapping.sh`、`quadruped_stairs_lidar_100q.yaml`）：

1. **Mid-360 + 100Q 刚性倒装组合（`body -> berxel_base_link`）**：
   - 结构量测初值（相机中心 `[+72, +28, -83] mm`，倒装 `roll = pi`）：
     `CAM = [0.05285, 0.028, -0.083, 3.14159265, 0.0, 0.0]`
   - 近场（$\le 1.6\text{ m}$）联合 ICP 微调结果（`dRPY = [+0.92°, +0.40°, -0.06°]`）：
     ```bash
     CAM_X="0.05287"  CAM_Y="0.02802"  CAM_Z="-0.08255"
     CAM_ROLL="3.157649"  CAM_PITCH="0.006981"  CAM_YAW="-0.001047"
     ```
   - 对应的光学系外参（`body -> berxel_camera_depth_optical_frame`）参考值：
     `depth.T_body_cam: [0.072, 0.008, -0.083, +1.5707963, 0.0, +1.5707963]`
2. **宇树 Go2 机头前视倾装方案（`body -> depth_optical_frame`）**：
   - 前移 $28\text{ cm}$、下移 $5\text{ cm}$、下倾 **$35^\circ$**：
     `depth.T_body_cam: [0.28, 0.0, -0.05, -2.1817, 0.0, -1.5708]`
   - 效果：下沿有效地面最近点落在机头前方约 `0.11~0.15 m`，光轴中心斜距约 `0.49 m`，刚好处于 100Q 精度最高区（`±1 mm @ 60 cm`）。

---

## 三、`stair_elevation_mapper` 深度融合调优要点

为了防止深度图在台阶边缘和室外日光下污染高程图，我们在 `~/elevation_ws/src/stair_elevation_mapper/src/depth_projector.cpp` 与 `rc_student_mid360_100q.yaml` 中落地了 5 层保护：

1. **优先 `image` 直读而非 `pointcloud`**：直接订阅 `/depth/depth_raw` + `/depth/camera_info`（`stride=1` 或 `2`），单帧投影 $< 0.5\text{ ms}$。
2. **距离自适应 4 邻域飞点剔除（防楼梯锐边悬浮噪点）**：
   - `flying_pixel_jump_thresh: 0.04`（$4\text{ cm}$） + `flying_pixel_dist_ratio: 0.025`，实际阈值 $\Delta z_{\text{max}} = \max(0.04,\ 0.025 \cdot d)$；
   - `erode_invalid_border: true`：只要像素 4 邻域存在 `0`/无效深度，直接判飞点剔除，彻底消除台阶前缘“拉丝”。
3. **双帧确认制（只让激光单帧秒建，深度必须两次确认）**：
   - `grid.single_frame_lidar_only: true`、`grid.depth_init_confirm_hits: 2`，防止偶发 iToF 多径飞点直接污染已建好的 2 cm 高程格。
4. **时间戳队列防超前（`defer_future_frames: true`）**：当深度帧到达快于 `/Odometry` 插值时钟时入队暂存（`max_defer_queue: 4`），避免快速甩头或上楼梯时用旧位姿错投深度点云。
5. **室外强光自动熔断降级**：当有效像素比低于 `min_valid_pixel_ratio: 0.05`（5%）时，`stats.degraded = true`，整帧丢弃并退回纯 LiDAR 维持建图不中断。

---

## 四、深度优缺点客观剖析与实战踩坑

### 4.1 优缺点对比
- **核心优势**：$0.30\text{ m}$ 超近盲区、近距 $\pm 1\text{ mm}$ 分辨率、iToF 无双目遮挡盲带，非常适合在 **Mid-360 前方补齐足底落点**。
- **客观局限**：iToF 在室外强日光/多径高反材质（镜面、黑亮塑料、红外干扰）下易出噪点或大面积 `0` 值；且必须依赖精准时间同步与精确刚性外参。

### 4.2 实战血泪坑速查
- **坑 1：快速爬楼时地面“重影”** → 原因：`depth` 与 `/Odometry` 存在几帧时间差或 `defer_future_frames` 未开。解决：开启 `defer_future_frames: true`，必要时微调 `depth.time_offset_sec`。
- **坑 2：台阶前缘出现一排漂浮虚影小尖刺** → 原因：ToF 在台阶上沿与下级踏面交界像素混叠平均。解决：必须保持 `flying_pixel_jump_thresh: 0.04` + `erode_invalid_border: true` + `depth_init_confirm_hits: 2`。
- **坑 3：直接交叉 `source` 两个 ROS 2 工作区导致 `rclcpp`/插件段错误** → 解决：严格只 `source berxel_camera_ros2/package.bash` 并显式前置 `$HOME/thirdparty/BerxelSDK/libs`。

---

## 五、常用验证与联合启动指令速查

```bash
# 1. 启动 Mid-360 + Berxel 100Q 50Hz 实时感知栈（自动查找 berxel_camera_ros2，找不到自动降级纯激光）
bash /home/wgk/agras_mid360/run_rc_student_perception.sh --with-depth --viz

# 2. 启动 3cm/2cm 建图录包流程（含 100Q 6Hz 限流节点与实测外参）
bash /home/wgk/agras_mid360/run_stairs_depth_mapping.sh --with-depth

# 3. 刚性支架 Mid-360 <-> 100Q 外参近场 ICP 标定与校验
python3 /home/wgk/agras_mid360/tools/verify_rigid_extrinsic.py --live
```
