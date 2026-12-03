# task5 — Hello Decision（哨兵决策行为树）

北林 RM 森林狼战队 第 7 周任务五。用 BehaviorTree.CPP 搭一棵哨兵决策树，六个自定义节点，Groot2 可视化，主程序加载 XML 后通过改黑板数值验证分支实时跳转。

## 1. 依赖

- **BehaviorTree.CPP 4.10.0**：源码编译后安装到 `/usr/local`，再执行 `sudo ldconfig`
- **Groot2**：图形化建树与查看，标题栏显示 `Groot 2 - BT.CPP 4.10`
- CMake >= 3.16，C++17

## 2. 目录结构

```
task5/
├── bt_xml/
│   ├── sentry_tree.xml      # 主程序加载的行为树
│   ├── sentry_nodes.xml     # 程序运行时导出的自定义节点模型
│   └── sentry_project.xml   # 树 + 节点模型合并版，供 Groot2 打开
├── docs/
│   ├── groot2_tree.png      # Groot2 截图
│   └── run_log.txt          # 运行日志
└── src/sentry_bt/
    ├── CMakeLists.txt       # 战队骨架，未改动
    ├── include/sentry_bt/{conditions,actions}.hpp
    └── src/{main,sentry_nodes}.cpp
```

节点实现全部写在两个头文件里，`src/sentry_nodes.cpp` 汇总包含，对应骨架 `add_executable(sentry_bt ...)` 的源文件清单。

## 3. 编译与运行

```bash
cd task5/src/sentry_bt
cmake -S . -B build && cmake --build build -j2
./build/sentry_bt /home/zyx/bjfu-nav-zhuyuxi/task5/bt_xml/sentry_tree.xml
```

tick 周期 200 ms，XML 建议用绝对路径。编译期 `BT::NodeConfiguration` 弃用告警来自上游 `tree_node.h`，非本项目代码问题。

## 4. 交互命令

| 命令 | 作用 |
| --- | --- |
| `start` / `stop` | 开赛 / 停赛 |
| `hp <n>` | 改血量 |
| `ammo <n>` | 改弹量 |
| `status` | 打印黑板 |
| `q` | 退出 |

黑板初值：`game_started=false`、`hp=400`、`ammo=50`。未开赛时根节点返回 FAILURE，处于待命状态，不刷屏。

## 5. 自定义节点

| 节点 | 类型 | 端口 | 语义 |
| --- | --- | --- | --- |
| IsGameStarted | Condition | `game_started` | 裁判系统开赛标志 |
| IsHpLow | Condition | `hp`, `hp_threshold`(默认 100) | `hp < 阈值` 才 SUCCESS |
| HasEnoughAmmo | Condition | `ammo`, `ammo_threshold`(默认 10) | `ammo >= 阈值` SUCCESS |
| GoToSupply | StatefulAction | `ticks`(默认 5) | 跑满 tick 数返回 SUCCESS |
| PatrolCenter | StatefulAction | — | 永远 RUNNING，等被打断 |
| DefendBase | StatefulAction | — | 永远 RUNNING，兜底 |

三个动作节点继承 `BT::StatefulActionNode`，各自实现 `onStart / onRunning / onHalted`，被打断时打印 `!!!` 前缀，便于在日志里定位切换时刻。

## 6. 树结构

```
ReactiveSequence
├── IsGameStarted
└── ReactiveFallback
    ├── ReactiveSequence [ IsHpLow, GoToSupply ]
    └── ReactiveFallback
        ├── ReactiveSequence [ HasEnoughAmmo, PatrolCenter ]
        └── DefendBase
```

优先级：未开赛待命 → 低血量补给 → 有弹巡逻 → 无弹守家。

## 7. Groot2 截图

![Groot2 行为树](docs/groot2_tree.png)

Groot2 打开的是 `bt_xml/sentry_project.xml`（树 + TreeNodesModel 合并版）。左侧 Models 面板中**蓝色**条目为导入的六个自定义节点，黑色为内置节点；右侧画布为 `SentryMain`，端口默认值与上表一致。

## 8. 运行日志（分支实时切换证据）

完整日志见 [docs/run_log.txt](docs/run_log.txt)，关键片段：

```text
<!--LOG-START-->
== 黑板: game_started = true
>>> [PatrolCenter] 开始：弹量充足，巡逻中心
== 黑板: hp = 60
>>> [GoToSupply] 开始：血量低，中断当前动作去补给
!!! [PatrolCenter] 被打断，停止巡逻（这一步就是“挨打能及时跑”）
>>> [GoToSupply] 开始：血量低，中断当前动作去补给
>>> [GoToSupply] 开始：血量低，中断当前动作去补给
== 黑板: hp = 400
!!! [GoToSupply] 被打断，放弃前往补给区
>>> [PatrolCenter] 开始：弹量充足，巡逻中心
== 黑板: ammo = 0
!!! [PatrolCenter] 被打断，停止巡逻（这一步就是“挨打能及时跑”）
>>> [DefendBase] 开始：无弹，退回基地防守
== 黑板: ammo = 50
>>> [PatrolCenter] 开始：弹量充足，巡逻中心
!!! [DefendBase] 被打断，离开基地
!!! [PatrolCenter] 被打断，停止巡逻（这一步就是“挨打能及时跑”）
<!--LOG-END-->
```

三组切换均在同一次 tick 内完成：血量降到 60 时巡逻被 halt 并转入补给；血量回满后放弃补给回到巡逻；弹量清零转入守家，补弹后再切回巡逻。

## 9. 为什么 Reactive 节点能解决“巡逻途中挨打不及时逃跑”

普通 `Sequence` 只在进入时检查一次条件，子节点返回 RUNNING 后就停在那里继续 tick，血量掉下去也不会被重新发现。`ReactiveSequence` / `ReactiveFallback` 每个 tick 都从头重新评估全部前置条件，一旦 `IsHpLow` 变为 SUCCESS，正在 RUNNING 的 `PatrolCenter` 会在**同一个 tick 内**收到 `halt()`，控制权立刻交给 `GoToSupply`。日志中 `!!! [PatrolCenter] 被打断` 与 `>>> [GoToSupply] 开始` 紧邻出现，即为该机制的直接证据。