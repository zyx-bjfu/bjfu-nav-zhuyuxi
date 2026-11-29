# 任务四：Hello SLAM & Planning（第 5–6 周）

RMUL 仿真赛场上的建图、重定位、手写 A* 与 Nav2 避障。逐帧数据、对照实验与完整排障过程见 [docs/debug_notes.md](docs/debug_notes.md)。

## 验收对照

| 任务书条目 | 结果 | 证据 |
|---|---|---|
| 5-①　部署 RM 赛场仿真，RViz2 查看点云与 IMU | 通过 | [建图结果](#建图结果)、`docs/mapping_rviz.png` |
| 5-②　Point-LIO 建图，存 .pcd 并转 .pgm + .yaml | 通过 | `map/rmul_map.pgm`、`map/rmul_map.yaml`、`tools/pcd2pgm.py` |
| 5-③　AMCL 重定位，带偏差初始位姿能否收敛 | 通过（0.5 m / 15° 量级） | [重定位验证](#重定位验证第-5-周) |
| 6-①　C++ 实现 `AStarPlanner`，输出最短路径并可视化 | 通过 | `src/astar_planner/`、`docs/astar_case_a.png` |
| 6-②　对比曼哈顿 / 欧氏 / Dijkstra 扩展节点与路径差异 | 通过（2756 对批量扫描） | [A* 与启发式对比](#a-与启发式对比第-6-周) |
| 6-③　Nav2 指点导航，调膨胀半径与最大速度，录 30 s 避障 GIF | 通过 | `docs/nav2_avoid.gif`、[Nav2 避障](#nav2-指点导航与避障第-6-周) |

## 环境

- Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11，仿真工作空间 `~/ws_pb_rm`
- 传感器 Livox Mid-360（`/livox/lidar`）+ IMU（`/imu/data`），建图 Point-LIO，定位 AMCL
- 本包只用 `rclcpp` / `nav_msgs` / `geometry_msgs` / `visualization_msgs`，无第三方依赖

## 编译与运行

以下命令均在仓库的 `task4/` 目录下执行。

**1. 启动仿真与建图**

```bash
source ~/ws_pb_rm/install/setup.bash
mkdir -p ~/ws_pb_rm/src/rm_localization/point_lio/PCD   # 目录不存在时写盘静默失败
ros2 launch rm_nav_bringup bringup_sim.launch.py world:=RMUL mode:=mapping lio:=pointlio
```

`lio` 默认是 `fast_lio`，要用 Point-LIO 必须显式传。启动后等约 90 s 让 Gazebo 与 LIO 就绪。

**2. 保存点云并转栅格**

```bash
# 建图结束后只按一次 Ctrl+C，等 20 s 让它写盘
python3 tools/pcd2pgm.py \
    ~/ws_pb_rm/src/rm_localization/point_lio/PCD/scans.pcd \
    map/rmul_map.pgm map/rmul_map.yaml
```

**3. 装载地图启动导航**

```bash
ros2 launch rm_nav_bringup bringup_sim.launch.py world:=RMUL mode:=nav \
    localization:=amcl use_sim_time:=true lio:=pointlio
```

**4. 编译并运行 A\***

```bash
mkdir -p ~/ws_astar/src && cp -r src/astar_planner ~/ws_astar/src/
cd ~/ws_astar && colcon build          # CMakeLists 已默认 Release
source install/setup.bash
ros2 run astar_planner astar_node --map <绝对路径>/rmul_map.yaml \
    --start -3.417 -4.191 --goal 9.383 5.459
```

不传 `--start/--goal` 时自动取相距最远的一对可通行格；`--no-publish` 走纯离线基准，`--out-pgm` 把四条路径烧进栅格导出。RViz 里订阅 `/astar/path`（Path）与 `/astar/markers`（MarkerArray）看路径与扩展过程。

批量对比的 `tools/sweep.cpp` 不在 CMake 目标里，单独编译即可（不依赖 ROS）：

```bash
cd src/astar_planner
g++ -O3 -DNDEBUG -std=c++17 -Iinclude tools/sweep.cpp src/astar_planner.cpp -o sweep
./sweep <绝对路径>/rmul_map.yaml
```

**5. Nav2 往返避障**

```bash
# 注入初始位姿 A（协方差不能全 0，否则粒子云退化）
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
"{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.633, y: 0.0}, orientation: {w: 1.0}},
  covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0,
               0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}"
python3 tools/nav_roundtrip.py       # 8 秒倒计时后跑 A → B 两趟
```

调参必须在跑脚本**之前**单独执行完（原因见下方"关键坑"）。

## 建图结果

- 点云 **1,215,842** 点（38 MB，`scans.pcd` 因体积未入库，可用上面命令重建）
- 栅格 **297 × 243 @ 0.05 m**，覆盖 **14.9 m × 12.2 m**
- 占用 **13193** 格 / 空闲 **46767** 格 / 未知 **12211** 格
- `origin: [-4.492172, -5.166496, 0.0]`，`negate: 0`，`occupied_thresh: 0.65`，`free_thresh: 0.196`

![建图时的 RViz](docs/mapping_rviz.png)

![转换后的栅格地图](docs/map_pgm.png)

## 重定位验证（第 5 周）

AMCL 关键参数：`laser_model_type=likelihood_field`、`max_beams=300`、`sigma_hit=0.12`、`update_min_d=0.10`、粒子数 500–2000、`recovery_alpha_slow/fast=0`（关闭全局重定位）。

在 Point-LIO 真值上叠加约 0.5 m / 15° 偏差注入 `/initialpose`，协方差 x/y = 0.25 m²、yaw = 0.068 rad²，再走测试路线观察收敛。

| 组 | 偏差 (m, °) | 路线 | 初态误差 | 末态误差 | 末态 yaw | σ 变化 |
|---|---|---|---|---|---|---|
| 1 | (+0.35, +0.35, 15°) | 短（4 段） | 0.499 | **0.142** | 1.6° | 0.511 → 0.362 |
| 2 | (−0.35, +0.35, 15°) | 短（4 段） | 0.438 | 0.304 | 10.2° | 0.486 → 0.450 |
| 3 | (−0.35, +0.35, 15°) | 长（7 段） | 0.482 | **0.200** | 1.4° | 0.495 → 0.234 |

**结论：能收敛，但有两个必要条件。** 判据为位置误差 ≤ 0.2 m、yaw ≤ 5°，第 1、3 组通过。

1. `max_beams` 必须够大。`/scan` 的 1462 条光束里只有 450 条有效（30.8%），而 AMCL 是按角度**等间隔抽样**，90 束实际只剩约 27 条约束，权重拉不开、粒子云不动；提到 300（约 90 条）才收敛。
2. 路线必须多方向。第 2、3 组偏差完全相同，只差路线长度：单向直行末态 0.304 m / 10.2°，加入左右横移后 0.200 m / 1.4°。这是可观测性的几何条件，调参替代不了。

边界：`recovery_alpha=0` 时无全局重定位能力，2 m 以上偏差仍会失败。逐帧采样表、对照实验与已排除项见 [debug_notes 第二节](docs/debug_notes.md#二重定位验证细节)。

## A\* 与启发式对比（第 6 周）

`AStarPlanner` 为 8 邻域栅格搜索：直走代价 1、斜走 √2，用二叉堆优先队列，斜向移动要求两个正交邻格都空闲（禁止贴角穿越）。四种启发式同一份代码切换：`h=0`（退化为 Dijkstra）、曼哈顿、欧氏、octile `max(dx,dy) + (√2−1)·min(dx,dy)`。

**地图行序**：`map_server` 的 PGM 第 0 行是最大 y，而栅格索引 `cy` 自下而上编号，`loadPgm` 必须翻转行。本次修掉了这一处错误，详见 [debug_notes 第三节](docs/debug_notes.md#三a-地图行序错误本次最重要的一个-bug)。

**Case A（长对角）**：`(-3.417, -4.191) → (9.383, 5.459)`，直线 16.030 m

| 启发式 | 扩展节点 | 相对 Dijkstra | 路径点 | 路径长 (m) | 耗时 (ms) |
|---|---|---|---|---|---|
| Dijkstra (h=0) | 15607 | — | 425 | 21.718 | 1.08 |
| 曼哈顿 | 703 | −95.5% | 429 | **21.835** | 0.07 |
| 欧氏 | 10557 | −32.4% | 425 | 21.718 | 1.24 |
| octile | 9748 | −37.5% | 425 | 21.718 | 1.25 |

![Case A](docs/astar_case_a.png)

**Case B（扫描出的最坏样本）**：`(-0.567, 3.559) → (7.833, -1.241)`，直线 9.675 m

| 启发式 | 扩展节点 | 相对 Dijkstra | 路径点 | 路径长 (m) | 耗时 (ms) |
|---|---|---|---|---|---|
| Dijkstra (h=0) | 29676 | — | 169 | 10.388 | 2.64 |
| 曼哈顿 | 1325 | −95.5% | 219 | **12.101** | 0.13 |
| 欧氏 | 5458 | −81.6% | 169 | 10.388 | 0.93 |
| octile | **769** | −97.4% | 169 | 10.388 | 0.07 |

![Case B](docs/astar_case_b.png)

图中蓝线 Dijkstra、紫线 octile、红线曼哈顿；欧氏与 Dijkstra 等长，不重复绘制。Case B 里红线被曼哈顿启发式引到左侧竖柱外绕行，多走 1.713 m。

**批量扫描**：按步长 24 取自由格两两配对，共 **2756** 对

| 启发式 | 扩展节点总数 | 平均 | 相对 Dijkstra | 次优对数 | 最坏多走 |
|---|---|---|---|---|---|
| Dijkstra | 55,506,567 | 20140.3 | — | 0 | — |
| 曼哈顿 | 11,683,715 | 4239.4 | −79.0% | **273（9.9%）** | **+1.713 m** |
| 欧氏 | 17,853,297 | 6478.0 | −67.8% | 0 | — |
| octile | 14,671,390 | 5323.4 | −73.6% | 0 | — |

**结论**

1. **曼哈顿在 8 邻域下不可采纳**。它按四邻域度量估价，高估了斜向可达的真实代价，2756 对里有 273 对（9.9%）给出次优解，最坏多走 1.713 m（+16.5%）。它扩展节点最少不是"更聪明"，而是估错了所以搜得少。
2. **欧氏可采纳**，2756 对全部最优；代价是扩展量比曼哈顿多 52.8%，为 Dijkstra 的 32.2%。
3. **octile 是 8 邻域的正确紧下界**，同样全部最优，且比欧氏再少 17.8% 扩展。Case B 中只扩展 769 个节点（Dijkstra 的 2.6%）就拿到最优解——这是本次最值得记的一组数。
4. **耗时只能作参考，不能作判据**。Case A 里欧氏扩展比 Dijkstra 少 32.4%，耗时反而略高（1.24 vs 1.08 ms）；在这个规模上单次开销与堆操作、缓存等因素混在一起，比较启发式应以扩展节点数为准。实测最坏单次 2.64 ms，10 Hz 重规划约占单核 2.6%。

## Nav2 指点导航与避障（第 6 周）

运行时调参（`ros2 param set`，重启失效）：

| 参数 | 原值 | 调后 |
|---|---|---|
| `global_costmap.inflation_layer.inflation_radius` | 0.60 | **0.30** |
| `local_costmap.inflation_layer.inflation_radius` | 0.70 | **0.30** |
| `velocity_smoother.max_velocity` | [2.0, 2.0, 3.0] | **[0.8, 0.8, 1.5]** |
| `velocity_smoother.min_velocity` | [−2.0, −2.0, −3.0] | [−0.8, −0.8, −1.5] |

膨胀半径减半后窄通道不再被膨胀层封死；限速由 smoother 统一钳位（`controller.max_vel_x=3.0` 会被它盖掉，改控制器无效）。参数名是**两级嵌套**（`/global_costmap/global_costmap`），写单级会静默打空。

起终点取自真实 costmap 的 BFS 可达集，要求 7×7 邻域全 0：

| 点 | 世界坐标 | 栅格 | 距最近障碍 |
|---|---|---|---|
| A | (0.633, 0.000) | (102, 103) | 0.552 m |
| B | (6.433, 0.659) | (218, 116) | 0.602 m |

两趟导航实测（逐帧读 RViz Navigation2 面板）：

| 时刻 | Feedback | 剩余距离 | 本趟已用 | Recoveries |
|---|---|---|---|---|
| t = 2 s | active | 7.48 m | 1 s | 0 |
| t = 5 s | active | 3.33 m | 3 s | 0 |
| t = 8 s | active | 0.33 m | 6 s | 0 |
| t = 9 s | active | 7.19 m | 1 s（第二趟） | 0 |
| t = 12 s | active | 3.74 m | 3 s | 0 |
| t = 16 s | active | 0.69 m | 7 s | 0 |
| t = 17 / 20 / 29 s | **reached** | 0.00 m | — | 0 |

两趟各约 7 s 走完，**全程 Recoveries = 0**，无 Spin / BackUp / Wait，均正常到达。t ≈ 17 s 之后为到达后的静止画面。

![Nav2 往返避障 30 秒](docs/nav2_avoid.gif)

GIF 为 640×417 / 8 fps / 30.0 s，宿主侧录屏后裁掉窗口边框合成，未加速未补帧。导航此前长时间"节点全活着车不动"，根因是 xacro 里的 `dummy_joint` 造成 TF 双父节点、初始位姿落在碰撞区、终点落在障碍格上三条，完整定位过程见 [debug_notes 第四节](docs/debug_notes.md#四nav2-导航的三个根因)。

## 关键坑（完整清单见 debug_notes）

- **PGM 行序必须翻转**：写盘按 ROS 约定（第 0 行 = 最大 y），读盘若不翻转就会在一张上下镜像的地图上规划，且不会报任何错
- **`dummy_joint` 与孤立的 `<link name="dummy"/>` 必须一起删**：只删 joint 会让 URDF 出现两个根，`robot_state_publisher` 直接退出
- **时间基必须统一**：`/scan` 用仿真时间而 TF 用系统时间时，AMCL 会静默丢弃每一帧扫描
- **AMCL 能收敛 ≠ 位姿可用于导航**：粒子滤波不管 footprint 是否碰撞
- **Nav2 发布的 costmap 是 0–100 刻度**，不是内部的 0–254，按 254 写阈值会把致命格当成可通行
- **`ros2 param set` 对未就绪节点无限等待**（实测 75 s），调参与跑导航要分开执行

## 代码结构

```text
task4/
├── docs/          debug_notes.md（调试记录）、mapping_rviz.png、map_pgm.png、
│                  astar_case_a.png、astar_case_b.png、nav2_avoid.gif
├── map/           rmul_map.pgm + rmul_map.yaml
├── tools/         pcd2pgm.py（PCD→栅格）、nav_roundtrip.py（Nav2 两趟导航）
└── src/astar_planner/
    ├── include/astar_planner/astar_planner.hpp   核心类声明
    ├── src/astar_planner.cpp                     核心算法，不依赖 ROS
    ├── src/astar_node.cpp                        ROS 2 节点与可视化
    └── tools/sweep.cpp                           批量启发式对比
```