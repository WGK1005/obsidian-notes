---
title: 60_前端搜索基础_Dijkstra与A星图搜索理论详解
tags:
  - 路径规划
  - Dijkstra
  - A星算法
  - 图搜索
  - 启发函数
created: 2026-11-02
aliases:
  - 图搜索基础
  - Dijkstra与A星原理
---

> [!abstract] 本章定位与学习导读
> 完成第 50 章的环境表征（占据栅格、Signed ESDF 与 2.5D 可通行代价场）后，系统正式进入**全局路径规划前端**。本章从最底层的加权图最短路问题出发，系统梳理 **Dijkstra** 与 **A\*** 算法的数学机理、启发函数可采纳性/一致性定理，并阐明从“平地最短路”演进到“2.5D 代价地形搜索”的思维跃迁。
>
> 关联总纲：[[00_SLAM全栈学习路径与建图项目总览]] · 上一章：[[50_环境表征与代价地图_SignedESDF_2.5D高程地形与混合地图详解]] · 下一章：[[70_前端搜索工程_势场地形A星_防切台阶LOS与DP路径化简详解]]
>
> 🔗 **交互式可视化补充**：[Red Blob Games: Introduction to A*](https://www.redblobgames.com/pathfinding/a-star/introduction.html) 提供了极其直观的 Dijkstra 与 A\* 搜索波前动画演示。

---

## 一、图搜索问题的形式化抽象

路径规划在离散空间中可形式化为一个非负加权有向图 $\mathcal{G} = (\mathcal{V}, \mathcal{E}, w)$ 上的最小代价路径搜索问题：
- **节点（Node, $u \in \mathcal{V}$）**：机器人允许停留的离散状态（例如二维栅格索引 $(g_x, g_y)$）；
- **边（Edge, $(u, v) \in \mathcal{E}$）**：相邻节点间的单步合法状态转移（通常采用 4 邻域或 8 邻域连通）；
- **边权（Cost, $w(u, v) \ge 0$）**：状态转移付出的物理代价（几何步长、势场惩罚、地形能耗或风险加权）；
- **最优路径**：寻找一条从起点 $s$ 到目标 $g$ 的节点序列，使累计边权和 $\sum w(u_i, u_{i+1})$ 最小。

---

## 二、Dijkstra 算法：无先验方向的等代价扩张

### 2.1 算法思想与松弛方程

当算法完全不知终点方位时，只能以起点为中心“由近及远”稳步扩张——本质上是**加权图上的广度优先搜索（BFS）**。

每个节点维护一个从起点 $s$ 出发的已知最小累计实际代价 $g(v)$：
- 初始化：$g(s) = 0$，其余所有节点 $g(v) = +\infty$；
- **边松弛（Edge Relaxation）**：每次从优先队列 `OpenSet`（最小堆）弹出当前 $g(u)$ 最小的节点 $u$ 并定型入 `ClosedSet`，对其每一个尚未定型的邻接节点 $v$ 执行：
  $$g(v) \leftarrow \min\!\Big(g(v),\; g(u) + w(u, v)\Big)$$

### 2.2 局限性分析与竞赛演进视角

> [!tip] 早期感悟（2D 平地轮式视角）
> Dijkstra 在边权非负的前提下严格保证找到全局最小代价路径，但它没有终点方向引导，搜索波前呈圆形（或等代价圈）向四周盲目扩散，节点扩展量与内存开销显著偏大。在全平地赛场上，人们往往更关注“直接往终点冲的物理最短路”。

> [!note] 演进视角（2027 足式 2.5D 复杂地形）
> 在 2027 足式机器人赛场中，地面不再均一：平地、$20^\circ$ 缓坡、$12\text{ cm}$ 台阶、轮胎阵与砖木坑并存。工程上真正高效的做法，是将 **“Dijkstra 式累计地形/势场代价 $g(n)$”** 与 **“A\* 终点启发引导 $h(n)$”** 深度融合——既保留往终点定向搜索的高速性，又确保路径在平地与高危区之间做出代价最优权衡（详见下一章 [[70_前端搜索工程_势场地形A星_防切台阶LOS与DP路径化简详解]]）。

---

## 三、A\* 算法：启发式引导的最优搜索

A\* 将 Dijkstra 的“已走实际代价”与贪婪最佳优先搜索（Greedy Best-First Search）的“预估剩余代价”结合起来，定义节点综合优先级函数：
$$f(n) = g(n) + h(n)$$
- **$g(n)$（实际累计代价）**：从起点到当前节点 $n$ 的精确移动代价和；
- **$h(n)$（启发函数，Heuristic）**：从节点 $n$ 到目标 $goal$ 的剩余代价乐观估计；
- **$f(n)$（估计总代价）**：`OpenSet` 始终优先弹出 $f(n)$ 最小的节点进行扩展。

### 3.1 最优性的两大数学基石

1. **可采纳性（Admissibility）**：对任意节点 $n$，恒有
   $$0 \le h(n) \le h^*(n)$$
   其中 $h^*(n)$ 为节点 $n$ 到目标的真实最小代价（即**绝不高估**）。若 $h(n)$ 可采纳，当目标从 `OpenSet` 首次弹出时，所得路径保证为**全局最优**。
   - 特例：当 $h(n) \equiv 0$ 时，A\* 退化为 Dijkstra；当 $h(n) \gg g(n)$ 时，A\* 退化为贪婪搜索（极快但不保证最优）。
2. **一致性（Consistency / 单调性）**：对任意边 $(u, v)$，满足三角不等式
   $$h(u) \le w(u, v) + h(v)$$
   若 $h(n)$ 一致，则节点首次出堆即达到最优 $g(n)$，无需对已入 `ClosedSet` 的节点重复重开（Re-open），大幅降低搜索开销。

### 3.2 栅格地图中的三大标准启发函数对比

设当前节点与终点在离散栅格上的坐标差绝对值为 $\Delta x = |g_x - n_x|,\; \Delta y = |g_y - n_y|$，地图分辨率为 $r$：

| 启发函数类型 | 适用连通拓扑 | 解析公式（物理尺度） | 特性评价 |
| :--- | :---: | :--- | :--- |
| **曼哈顿距离（Manhattan）** | 4 邻域 | $h = (\Delta x + \Delta y)\cdot r$ | 禁止对角走；若用于 8 邻域会**严重高估**而破坏最优性 |
| **欧几里得距离（Euclidean）** | 任意角度 | $h = \sqrt{\Delta x^2 + \Delta y^2}\cdot r$ | 严格可采纳，但低估了栅格对角折线约束，扩展节点偏多 |
| **Octile / 对角距离** | **8 邻域（本项目采用）** | $h = \big(\max(\Delta x, \Delta y) + (\sqrt{2}-1)\min(\Delta x, \Delta y)\big)\cdot r$ | **贴合 8 邻域步长精确下界**，可采纳且一致，搜索效率最高 |

> [!important] 为什么代价地图上 Octile 启发依然保持可采纳性？
> 在工程实现中，步长边权为 $\Delta s \cdot (1 + c_{\text{pf}} + w_{\text{trav}} T) \ge \Delta s$（因为势场代价 $c_{\text{pf}} \ge 0$ 且可通行代价 $T \ge 0$）。因此真实最小总代价 $h^*(n)$ 恒不小于纯几何 Octile 最短路程，**Octile 启发函数依然严格满足 $h(n) \le h^*(n)$**。

---

## 四、最小对比参考实现（Python 原型）

```python
import heapq
import math

def dijkstra(grid, start, goal):
    rows, cols = len(grid), len(grid[0])
    MOTIONS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
               (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
               (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    pq = [(0.0, start)]
    g_score = {start: 0.0}
    came_from = {}
    visited = set()

    while pq:
        cur_g, cur = heapq.heappop(pq)
        if cur in visited:
            continue
        visited.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            return path[::-1]
        for dr, dc, cost in MOTIONS:
            nr, nc = cur[0] + dr, cur[1] + dc
            nxt = (nr, nc)
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0 and nxt not in visited:
                new_g = cur_g + cost
                if new_g < g_score.get(nxt, float("inf")):
                    g_score[nxt] = new_g
                    came_from[nxt] = cur
                    heapq.heappush(pq, (new_g, nxt))
    return None


def octile_heuristic(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dy) + (math.sqrt(2) - 1.0) * min(dx, dy)


def a_star(grid, start, goal):
    rows, cols = len(grid), len(grid[0])
    MOTIONS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
               (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
               (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
    pq = [(octile_heuristic(start, goal), start)]
    g_score = {start: 0.0}
    came_from = {}
    visited = set()

    while pq:
        _, cur = heapq.heappop(pq)
        if cur in visited:
            continue
        visited.add(cur)
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            return path[::-1]
        cur_g = g_score[cur]
        for dr, dc, cost in MOTIONS:
            nr, nc = cur[0] + dr, cur[1] + dc
            nxt = (nr, nc)
            if 0 <= nr < rows and 0 <= nc < cols and grid[nr][nc] == 0 and nxt not in visited:
                new_g = cur_g + cost
                if new_g < g_score.get(nxt, float("inf")):
                    g_score[nxt] = new_g
                    came_from[nxt] = cur
                    heapq.heappush(pq, (new_g + octile_heuristic(nxt, goal), nxt))
    return None
```

下一章 [[70_前端搜索工程_势场地形A星_防切台阶LOS与DP路径化简详解]] 将把这一原型升级为面向真实机器人（2D `YAstar` 与 2.5D `my_nav::AStarPlanner`）的毫秒级工业前端。
