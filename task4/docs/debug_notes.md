# 任务四 调试记录与复现细节

主 README 只放验收对照、运行方法与结论。这里放逐帧数据、对照实验、排障过程与完整踩坑清单，供需要复现或深挖时查阅。

## 一、点云转栅格脚本

`tools/pcd2pgm.py` 把 PCD 投影成 map_server 可直接读取的 `.pgm` + `.yaml`。

| 参数 | 含义 | 默认 |
|---|---|---|
| `--resolution` | 栅格分辨率（米/格） | 0.05 |
| `--z-offset` | 障碍物相对地面的最低高度（米） | 0.15 |
| `--z-max` | 障碍物相对地面的最高高度（米） | 2.0 |
| `--min-cluster` | 连通块最小格数，小于此值当噪点删除 | 4 |
| `--inflate` | 障碍物膨胀格数 | 1 |

处理流程：

1. 解析 PCD 头部，支持 `ascii` 与 `binary` 两种存储，按 `FIELDS / SIZE / TYPE / COUNT` 还原坐标
2. 用 z 方向直方图峰值估计地面高度，避免手写 `z_min`
3. 取 `[地面+0.15, 地面+2.0]` 高度区间的点作为障碍物，投影到栅格
4. 连通域过滤：孤立的 1~3 格噪点删除，墙体和障碍物保留
5. 膨胀 1 格，封住墙体上的小缺口
6. 障碍物外接矩形内部、未被占据的格子填为可通行——Nav2 在 `track_unknown_space: true` 时不会规划进未知区，不填会走不出几步

**行序约定**：写盘时 `row = height - 1 - floor((y - y_min) / resolution)`，即 PGM 第 0 行对应最大 y，符合 map_server 的标准约定。任何自己读这张图的程序都必须做同样的翻转，详见第三节。

## 二、重定位验证细节

### 测试方法

真值取 Point-LIO 输出的 `odom → base_link_fake` 变换。用 `/initialpose` 注入初始位姿：

- **偏差**：在真值上叠加 x/y 偏移与 yaw 偏移，合成约 0.48~0.50 m / 14~15.5°
- **协方差**：x/y = 0.25 m²、yaw = 0.068 rad²

两条关键约束：

1. **协方差不能全 0**。全 0 时 2000 个粒子叠在同一个位姿上，权重完全平坦，滤波器退化成纯里程计外推，什么都收敛不了。
2. **偏差必须相对真值注入**。直接给一个固定绝对坐标，车一动偏差就会自己漂大，测出来的是假数据。

两种测试路线：

- **短路线（4 段）**：前进 0.6 m ×2、横移 0.55 m ×1
- **长路线（7 段）**：左横 0.55 → 右横 0.55 → 前进 0.6 → 左横 → 右横 → 前进 0.6 ×2

每段结束读一次 `/amcl_pose`，与真值比较位置误差、yaw 误差与粒子云标准差。

### 逐帧采样

**第 1 组（短路线，x 正向偏差）**

| 采样 | 误差 (m) | yaw (°) | σ (m) | σ_yaw (°) |
|---|---|---|---|---|
| T0 | 0.499 | 15.5 | 0.511 | 14.4 |
| T1 | 0.527 | 13.3 | 0.486 | 14.1 |
| T2 | 0.287 | 5.2 | 0.454 | 10.8 |
| T3 | 0.142 | 1.6 | 0.362 | 8.0 |

**第 2 组（短路线，x 负向偏差）**

| 采样 | 误差 (m) | yaw (°) | σ (m) | σ_yaw (°) |
|---|---|---|---|---|
| T0 | 0.438 | 14.7 | 0.486 | 14.1 |
| T1 | 0.438 | 12.2 | 0.472 | 12.7 |
| T2 | 0.441 | 12.0 | 0.472 | 12.7 |
| T3 | 0.304 | 10.2 | 0.450 | 11.3 |

**第 3 组（长路线，x 负向偏差，与第 2 组同一偏差）**

| 采样 | 误差 (m) | yaw (°) | σ (m) | σ_yaw (°) |
|---|---|---|---|---|
| T0 | 0.482 | 13.9 | 0.495 | 13.8 |
| T1 | 0.389 | 8.5 | 0.393 | 11.8 |
| T2 | 0.352 | 5.8 | 0.318 | 10.5 |
| T3 | 0.358 | 5.3 | 0.318 | 10.5 |
| T4 | 0.212 | 3.9 | 0.247 | 7.9 |
| T5 | 0.196 | 2.2 | 0.234 | 6.5 |
| T6 | 0.203 | 1.3 | 0.234 | 6.5 |
| T7 | 0.200 | 1.4 | 0.234 | 6.5 |

第 3 组的误差与 yaw 单调收缩，不是摆动后偶然命中：

```text
误差 0.482 → 0.389 → 0.352 → 0.358 → 0.212 → 0.196 → 0.203 → 0.200
yaw  13.9  → 8.5   → 5.8   → 5.3   → 3.9   → 2.2   → 1.3   → 1.4
σ    0.495 → 0.393 → 0.318 → 0.318 → 0.247 → 0.234 → 0.234 → 0.234
```

### 关键发现一：`max_beams` 决定滤波器"看不看得见"

`/scan` 有 1462 条光束，但只有 450 条是有效回波（30.8%）——`pointcloud_to_laserscan` 只保留 0.2 m 高的一个高度窗口，Mid-360 又是非重复扫描，单帧落到薄片里的点本来就不多。

AMCL 的 `max_beams` 不是"取前 90 条有效回波"，而是在 1462 个角度索引上**等间隔抽 90 个**。于是每帧真正参与打分的只有：

```text
90 × (450 / 1462) ≈ 27 条
```

27 条约束不足以拉开不同粒子的权重差。实测对照：

| `max_beams` | 每帧有效约束 | σ 变化 |
|---|---|---|
| 90 | ≈ 27 条 | 0.483 → 0.477，全程不动，误差只从 0.441 收到 0.365 |
| 300 | ≈ 90 条 | 0.495 → 0.234，单调下降，误差收到 0.200 |

提到 300（约 90 条有效约束）后权重才有足够区分度，粒子云开始收缩。继续加收益递减且拖实时率，300 是够用且不亏的值。

### 关键发现二：测试路线必须覆盖多个运动方向

第 2、3 组用**完全相同的偏差**（`-0.35, 0.35, 15°`），唯一变量是路线长度：

| 路线 | 末态误差 | 末态 yaw | σ |
|---|---|---|---|
| 短（前进 ×2 + 横移 ×1） | 0.304 m | 10.2° | 0.450 m |
| 长（左右横移来回 ×4 + 前进 ×3） | 0.200 m | 1.4° | 0.234 m |

单向直线运动只能约束沿运动方向的分量，横向偏移和朝向偏差在扫描里几乎没有反映；只有左右来回横移，才能把 y 与 yaw 也变成可观测的。**这是几何条件，任何参数都替代不了。**

> 现场操作上还有一条硬约束：底盘插件 `fake_vel_transform` 会把任何非零角速度替换成固定 5.0 rad/s，`teleop_twist_keyboard` 按 `j`/`l` 只会原地疯转，无法精确转 15°。验证路线靠直发 `/cmd_vel_chassis` 的 `linear.y` 做横移、`linear.x` 做前进。

### 判据与边界

- 位置误差 ≤ 0.2 m，yaw 误差 ≤ 5°
- 粒子云标准差同步下降，RViz 中粒子云收拢、扫描贴合墙体

第 3 组末态 0.200 m 属压线通过；σ 0.234 m 仍不算窄，若需要更紧的云可继续增加路线长度或减小 `update_min_d`。

> 诚实的边界：本次验证只覆盖约 0.5 m / 15° 量级的偏差。`recovery_alpha_slow/fast = 0` 时 AMCL 没有全局重定位能力，偏差再大（2 m 以上）仍会失败；要覆盖更大范围需改用 ICP 做 scan-to-map 配准。

### 已排除项

以下因素在设计实验时逐一排除，列出以免重复排查：

| 假设 | 排除依据 |
|---|---|
| 扫描信息量不足 | 36/36 个 10° 扇区均有回波，每帧约 450 条，距离覆盖 1.04~8.80 m |
| 更新次数太少 | 实测 `/amcl_pose` 2.8 Hz，9.8 s 内约 27 次更新 |
| `update_min_d` 阈值太高 | 降到 0.10 后单独改仍不收敛，说明瓶颈不在此 |
| TF 发布频率拖累 | 更新频率 2.8 Hz 正常，与 TF 约 1 Hz 无关 |
| 时间基不一致 | `/scan` 与 TF 时间戳已统一为仿真时间 |
| 初始协方差过大或全 0 | 已修正为 x/y = 0.25 m²、yaw = 0.068 rad² |
| 机器人被环形结构围住、朝向对称 | 仅 11/36 扇区中位距离 < 2 m，不构成封闭环 |
| 扫描把地板混入 | 高度窗口改为 -0.05~0.15 m，最小回波距离 1.04 m，不含车体 |

## 三、A* 地图行序错误（本次最重要的一个 bug）

### 现象

同一张 `rmul_map.pgm`，A* 认为终点 `(9.283, 6.009)` 可走并规划出 423 点的路径，Nav2 却报：

```text
GridBased: failed to create plan with tolerance 0.50
Planning algorithm GridBased failed to generate a valid path to (9.28, 6.00)
```

读 costmap 得到该格 `cost = 100`（致命），3×3 邻域全 99/100。

### 定位

三处证据串起来：

1. `tools/pcd2pgm.py:197` 写盘用 `row = height - 1 - floor((y - y_min)/res)`，PGM 第 0 行是最大 y，符合 map_server 约定。AMCL 与 Nav2 用的就是这张，没问题。
2. `src/astar_planner.cpp` 的 `loadPgm` 原本把像素**原样**拷进 `occupancy[i]`，没有翻转行。
3. 但 `isFree(cx, cy)` 按 `cy * width + cx` 索引，`worldToCell` 按 `cy = floor((wy - origin_y)/res)` 计算——**cy 是自下而上的行号**，头文件注释也写着 `cy = 0 is the bottom row`。

于是规划器实际工作在一张**上下镜像**的地图上。

### 验证

把核心库脱离 ROS 单独用 `g++` 编译，导出规划器眼中的栅格与正确朝向的栅格逐像素比对：

- 修正前：规划器视角与原始 PGM 像素**完全相同**（证明没翻转），与正确朝向互为上下镜像
- 修正后：把规划器的 `cy` 当自下而上行号还原，与真实地图**完全一致**
- 关键格 `cell(275, 223)`：修正前 `isFree = 1`，修正后 `isFree = 0`，与 Nav2 的 `cost = 100` 对上

### 修法

`loadPgm` 拷贝时按源行 `height - 1 - cy` 取像素：

```cpp
for (int cy = 0; cy < height; ++cy) {
  const size_t src_row = static_cast<size_t>(height - 1 - cy) * static_cast<size_t>(width);
  const size_t dst_row = static_cast<size_t>(cy) * static_cast<size_t>(width);
  for (int cx = 0; cx < width; ++cx) {
    const unsigned char value = pixels[src_row + static_cast<size_t>(cx)];
    map.occupancy[dst_row + static_cast<size_t>(cx)] = (value >= 250) ? 0 : 1;
  }
}
```

### 影响范围

镜像是等距变换，不改变栅格几何、扩展节点数与路径长度，**四启发式的可采纳性结论不受影响**。但所有具体坐标与数值都绑定在镜像地图上，必须重跑：

| 项目 | 修正前（镜像地图） | 修正后（真实地图） |
|---|---|---|
| Case A 起终点 | (-3.417, -3.692) → (9.283, 6.009) | (-3.417, -4.191) → (9.383, 5.459) |
| Case A 四者路径 | 全部 21.638 m | 曼哈顿 21.835 m，其余 21.718 m |
| 批量扫描对数 | 4290 | 2756 |
| 曼哈顿次优 | 227 对（5.3%） | 273 对（9.9%） |
| 最坏多走 | +1.618 m | +1.713 m |

采样对数变化是因为 `sweep.cpp` 按固定栅格步长取自由格，镜像后落到的格子不同。

### 复现说明

- 全部表格数字来自离线路径，不依赖 Gazebo、不依赖 RViz，只需要 `rmul_map.pgm` + `rmul_map.yaml`
- 耗时为**预热 3 次后测 21 次取中位数**，避免首次调用的内存分配开销污染结果
- `colcon build` 默认不设 `CMAKE_BUILD_TYPE`，gcc 停在 `-O0`，同一份代码会慢约 5 倍。本包在 `CMakeLists.txt` 里默认切 Release，表中数字均为 `-O3 -DNDEBUG`
- `docs/astar_case_a.png` / `astar_case_b.png` 由同一份路径点数据叠加到正确朝向的栅格上绘制：蓝线 Dijkstra、紫线 octile、红线曼哈顿；欧氏与 Dijkstra 等长时不单独画，避免互相遮挡

## 四、Nav2 导航的三个根因

导航长时间"节点全活着、车就是不动"，最后定位到三个互相独立的根因。

### 根因一：`dummy_joint` 让 `base_link` 有两个父节点

`rm_nav_bringup/urdf/sentry_robot_sim.xacro` 里有一个 `dummy` link，通过 `dummy_joint` 挂到 `base_link`。这条边是**恒等变换、只发一次**（`/tf_static` 锁存），而 LIO 输出的 `lidar_odom → base_link` 是动态的。tf2 建树时选了静态那条，于是整棵树认为**车永远不动**：

- AMCL 的 `update_min_d` 永不满足 → 不发 `/amcl_pose`、不发 `map → odom`
- costmap 报 `Timed out waiting for transform from base_link_fake to map`
- 控制器每轮失败，连跑 16–21 次 recovery（Spin 把车转到 yaw ≈ −160°、BackUp 退 0.26 m）后 ABORTED

修复过程中踩了两个坑：一是先改错了文件（`rm_simulation/pb_rm_simulation/urdf/simulation_waking_robot.xacro`，launch 实际引用的是 `rm_nav_bringup` 那份）；二是只删 `dummy_joint` 会留下孤立的 `<link name="dummy"/>`，URDF 出现两个根，`kdl_parser` 失败、`robot_state_publisher` 直接退出。**joint 和 link 必须一起删。**

删干净后 TF 变成单根：`livox_frame <- base_link <- lidar_odom <- odom <- map`，注入位姿后根节点为 `['map']`，`map → odom` 持续增长，AMCL 收敛到 x = 0.646（与注入值差 1.3 cm）。

### 根因二：初始位姿落在碰撞区

注入点 `(1.12, 0)` → `cell(110, 103)`，到最近障碍格 `(113, 102)` 的距离实测 **0.158 m**，小于车体半宽，出生即在碰撞区。改用 `(0.633, 0)`（距障碍 0.552 m）。

**AMCL 能收敛 ≠ 这个位姿适合导航**——粒子滤波只要求激光与地图匹配得上，不要求车体 footprint 无碰撞。

### 根因三：终点落在障碍格上

见第三节。这一条与 A* 的行序 bug 同源：镜像地图让该点在 A* 里显示可走，抄到 Nav2 就撞墙。改用真实 costmap 上的 BFS 选点后一次成功。

### 选点方法

读 `/global_costmap/costmap` 实际数据，以 A 为源做 8 邻域 BFS（可通行判据 `0 <= v <= 98`），在可达集里筛出 7×7 邻域全 0 的点，共 1665 个候选，再按"路径长 / 直线距离"挑绕行最明显的。

> **刻度坑**：Nav2 发布的 `OccupancyGrid` 是 **0–100 占用率刻度**（内部 254→100、253→99、255→−1），不是 costmap_2d 内部的 0–254。最初按 0–254 写 BFS 阈值（`thr=253`），把致命格 100 当成可通行，算出"终点可达"的错误结论。

### 录屏方式

本机是 VMware + GNOME **Wayland** 会话，虚拟机内部三条抓屏路径全部失效：

| 路径 | 结果 |
|---|---|
| `ffmpeg -f x11grab` | 抓到 XWayland 根窗口，输出全黑（RGB 均值 `[0,0,0]`） |
| `org.gnome.Shell.Screencast` | 返回 `true`，但产物时长只有 0.015 s |
| `org.gnome.Shell.Screenshot` | `AccessDenied: Screenshot is not allowed` |

最终在 Windows 宿主侧录制 VMware 窗口，再裁掉窗口边框与桌面 Dock、按 8 fps 重采样合成 GIF。GIF 内容是真实运行画面，未做加速或补帧。

## 五、完整踩坑清单

### 建图阶段

- `pointlio_mid360_sim.yaml` 里 `pcd_save_en` 默认是 `false`，不改就永远不落盘（`fastlio_mid360_sim.yaml` 那份默认是 `true`，容易混淆）
- Point-LIO 把点云写到源码目录下的 `PCD/scans.pcd`，**目录不存在时写入静默失败、不报错**，必须先 `mkdir -p`
- 收到建图结束信号后连按两次 Ctrl+C 会跳过写盘流程，只按一次再等 20 秒
- `mid360.xacro` 里 `samples` 过大会把实时率拖到 0.2，改成 8000；传感器层的 `<visualize>` 不能直接关掉，关掉会失去触发条件，需要补 `<always_on>true</always_on>`
- 残留 `gzserver` 会占住 11345 端口，表现为节点、话题都在但全无数据；用 `ss -tulpn | grep 11345` 判断，先清场再启动

### 定位阶段

- **时间基不一致会让 AMCL 静默失效**：`/scan` 的时间戳用仿真时间（`stamp.sec` 约 1000 量级），TF 用现实时间（1.79e9 量级），AMCL 的 `tf2_ros::MessageFilter` 按扫描时间戳查不到变换，每条扫描被直接丢弃，表现为 `/amcl_pose` 一条都不发。修法：`ros2 param set /laserMapping use_sim_time true`，并确认 `/amcl`、`/fake_vel_transform` 也是 `true`
- **地板混进激光扫描**：`pointcloud_to_laserscan` 的 `min_height: -1.0 / max_height: 0.1` 会把地面点整包进来，`base_link_fake → livox_frame` 测得雷达离地只有 0.175 m，扫描于是退化成车周半径约 0.35 m 的一圈"假墙"。改成 `min_height: -0.05 / max_height: 0.15`
- **IMU 话题错配**：`mid360.xacro` 不含 IMU 传感器，`/livox/imu` 恒无数据，Point-LIO 在等它 → 永不初始化、`odom` 永不出现。`pointlio_mid360_sim.yaml` 的 `imu_topic` 改为 `/imu/data`
- **重复 `complementary_filter` 节点会毁掉 IMU**：曾查出 `/imu/data` 有 9 个同名发布者，300 条里 265 条时间戳倒退（88%）。Point-LIO 每秒 `imu loop back, clear deque` 几十次，速度估计每帧重初始化，静止也漂、一动就飞到两万米。清场时必须把 `complementary_filter` / `imu_complementary` 一起 `pkill`
- **TF 断成两棵树**：URDF 根是 `dummy`，LIO 又从另一侧给 `base_link` 挂父节点。曾用补静态变换 `odom → lidar_odom`、`odom → dummy` 的办法绕过，但那是治标——`dummy → base_link` 是恒等静态边，会盖掉 LIO 的动态输出。最终修法是把 `dummy_joint` 和孤立的 `<link name="dummy"/>` 一起删掉。另注意不要挂 `base_link_fake → livox_frame`（会再造一个双父节点）
- **运行时改 `update_min_d` 会引爆粒子云**：动态参数回调会调用 `reinit_laser`（重建激光订阅器与索引，但不重置 `pf_odom_pose_`），下一帧算出异常位移，粒子被运动模型推飞（实测爆到 x = -71 m，再爆到 x = 954 m、方差 9.8e5）。要改必须写 YAML 后重启
- **`max_beams` 设得太小会让滤波器"失明"**：详见第二节关键发现一

### 工具假阴性（三条都误判过）

- `ros2 topic hz /clock|/scan` 在新开终端里统计不出频率、返回 `Terminated`，**不代表话题没数据**；用 `ros2 topic echo --once` 立刻能拿到
- `ros2 topic echo /map --once` 无论加不加 `--qos-durability transient_local` 都可能收不到（QoS 不匹配静默丢弃）；判断地图有没有发布应看 `ros2 topic info /map` 的 `Publisher count`
- `ros2 run tf2_ros tf2_echo map base_link` 默认用**系统时钟**查仿真时间戳，永远输出空或 `Invalid frame ID "map"`；必须加 `--ros-args -p use_sim_time:=true`。判断 TF 健康更稳的办法是自己订阅 `/tf` + `/tf_static` 统计边、根节点和多父节点

### 其它

- **`ros2 param set` 对未就绪的节点会无限等待，不超时也不报错**：`velocity_smoother` 的参数服务实测要 75 s 才响应，脚本里连发几条 param set 会看起来像卡死。调参和跑导航要分开执行
- `ComputePathToPose.Goal` 的字段是 `goal` 不是 `pose`
- 局部 costmap 是 250×250 @ 0.02 的 5 m 滚动窗口，`robot_base_frame` 为 `base_link_fake`，远处目标落在其外属正常
- `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` 满屏但无害
- launch 存在重名节点（`/nav2_container`、`/lifecycle_manager_localization` 等各两份），不阻塞导航，未处理
- 撞墙或点 Gazebo Reset 后数据作废，必须重启