---
name: ros2-nav-tuning
description: ROS2 小车建图与导航的调参和排障方法（Cartographer、AMCL、EKF、Nav2，在 Humble 的阿克曼小车上验证过）。只要用户在真车上遇到建图重影或不闭环、定位漂移、规划失败（no valid path、Starting point in lethal space、trajectory is not feasible）、过不去门口或窄通道、车贴墙走或越走越偏、停住来回倒车、代价地图乱飘、手柄延迟，第一次给新车或换了底盘、雷达的车调建图导航，或者要调 Smac、TEB、RPP、costmap、Cartographer 参数，都要先用这个 skill，即使用户没说“调参”。Tuning and debugging ROS 2 SLAM and Nav2 on real robots, especially Ackermann cars and narrow passages - use it for map ghosting, localization drift, planner or controller failures, robots getting stuck or hugging walls, costmap problems, and first-time setup of a new robot.
---

# ROS2 建图与导航调参

核心只有一句：**先用录制数据找出是哪一层错了，再只改那一处，再验证。**
很多看起来像参数的问题其实不是参数：地图把未知当空地、两个程序抢一个话题、行为树每秒重算路线、陀螺仪中途出错。直接调参数会把它们盖住，下次换个样子再出现。

## 动手前

- **先想雷达看不见什么。** 楼梯口、玻璃、镜子、矮物体、车身后方，在 2D 雷达地图上都像空地。有楼梯或落差时先封禁区并放实物挡板，再谈导航。看 `references/costmap-and-safety.md`。
- **车在跑的时候，不在车上做分析或重放。** 小电脑 CPU 紧张，分析会造成新的延迟，然后你会去查一个自己制造的问题。录数据，停车后再算，或拷到别的电脑算。
- **不要打开正在录制的 bag。** 先正常停止录制。
- **试算和仿真用独立的 `ROS_DOMAIN_ID`，并设 `ROS_LOCALHOST_ONLY=1`。** 每个并行任务一个域号，混用会互相污染结果；忘了隔离，测试指令可能真的让车动起来。
- **改配置前先备份**，文件名带上日期或原因。先确认改的是运行时真正加载的那份：`src` 和 `install` 常常各有一份。
- **只停自己启动的程序。** 别人的导航、录制可能正在用。

## 从哪里开始

- **有明确的现象**：先对下面的表。对上了就直接查那一项，不用从头来；查完没问题，再走“工作流程”从底层往上查。
- **表里没有，或者几种现象混在一起**：直接走“工作流程”。
- **新车、刚换底盘或雷达、从没调过**：按 `references/first-setup.md` 的顺序做一遍，比出了问题再倒查快得多。

表里的“常见原因”只是最该先验证的猜测，不是结论，仍要用数据确认。

| 现象 | 先查 | 常见原因 | 详见 |
|---|---|---|---|
| 建图重影，转弯后墙变两层 | `check_heading.py` | EKF 融合了不准的航向；陀螺仪零偏 | `references/odometry.md` |
| 绕一圈回来对不上 | 是否回到起点、朝向是否相同 | 没有闭环；里程计权重太高 | `references/mapping.md` |
| 路线穿过没建图的区域，规划很慢 | `check_map.py` | `free_thresh` 把未知当空地 | `references/map-and-localization.md` |
| `no valid path found`，但地图上明明有路 | 只用静态地图试算 | 全局代价地图叠加了实时雷达，墙被加厚 | `references/planning.md` |
| `Starting point in lethal space` | `analyze_run.py` 看离墙距离 | 外扩太大；车已经偏到墙边；目标或起点压着黑点 | `references/planning.md` |
| `trajectory is not feasible` | 局部代价地图分辨率 | 格子太粗；TEB 自己改了路线 | `references/planning.md` |
| 越走越贴一侧墙 | `analyze_run.py` 看“路线算了几次” | 行为树每秒从偏掉的位置重算 | `references/planning.md` |
| 路线不在通道正中 | 先算物理上限 | 两侧代价区重叠，中间和边上一样贵 | `references/planning.md` |
| 代价地图里墙糊成扇形、整块乱转 | `check_heading.py` | 里程计航向出错，局部代价地图又在 odom 坐标系 | `references/costmap-and-safety.md` |
| 推手柄没反应，一顿一顿 | `/joy` 的 QoS、有谁在发 `/cmd_vel` | 可靠传输加深度 1；手柄空闲时一直发 0 | `references/odometry.md` |
| 重启导航后定位不对 | 雷达点贴墙比例 | 初始位姿不准；停在玻璃旁或相似的通道里 | `references/map-and-localization.md` |

## 工作流程

### 1. 把现象变成数据

让用户复现一次并录下来。**先开录制再给目标点**：`/plan` 可能每个目标只发布一次，晚了就录不到。

```bash
ros2 bag record -o run1 /tf /tf_static /scan /odom /imu/data_raw /cmd_vel /plan /goal_pose /map /local_costmap/costmap
```

同时留下导航终端的日志。先看日志里**第一条**异常，后面的往往只是连锁反应。

### 2. 从底层往上查

速查表已经指到某一层时，先查那一层，再往下看一层确认根源不在下面。没有线索时从头来：下层的错会伪装成上层的问题，前一层没过就先别看后一层。

| 层 | 查什么 | 合格的样子 | 工具 |
|---|---|---|---|
| 驱动 | `/odom`、`/cmd_vel`、`/tf` 各有几个发布者；串口被谁占用 | 里程计只有一个发布者，空闲时没有程序在发速度 | `ros2 topic info -v`、`fuser -v` |
| 里程计 | 转动速度和激光定位是否一致 | 没有持续的偏差 | `scripts/check_heading.py` |
| 地图 | 未知会不会变空地、有没有缺口、窄处有没有被画窄 | 阈值正确，窄处宽度和实测差不到一格 | `scripts/check_map.py` |
| 定位 | 停车时雷达点是否贴在墙上 | 95% 以上的点离墙 7 cm 以内（5 cm 一格的地图） | RViz |
| 路线 | 不动车能不能算出路线，离墙多远 | 常用的起点和终点全部成功 | `scripts/plan_matrix.py` |
| 跟踪 | 实际走的和最初路线差多少 | 偏差不随时间变大 | `scripts/analyze_run.py` |
| 行为树 | 失败后做了什么 | 不会因为一次规划失败就卡死 | 导航日志 |

### 3. 窄处先算物理上限

过窄口、贴墙、走不到正中这类问题，调参前先算一笔账，决定值不值得调。建图重影、手柄延迟这些和余量无关的，跳过这一步。

- 每侧最多能留 = (最窄处实测宽度 − 车宽) ÷ 2。边走边转弯时还要更小。
- 会吃掉它的 = 定位误差 + 跟踪偏差 + 地图一格的取整误差。

后者接近前者时，调参只能碰运气。直接告诉用户：该加宽通道、换路线，或降低这些误差。宽度用停稳时的雷达帧或尺子量，**不要从地图上数格子**，地图常把窄处画得更窄。

### 4. 一次只验证一个猜测

写清楚“我猜是 X；如果对，改了 Y 以后 Z 会变成多少”，再拿同一份数据对照，表里一定留一行原参数。
猜错是正常的，要把没用的改动撤掉。看着合理但没改善指标的东西留在系统里，只会让下一次更难查。

### 5. 尽快上车

离线检查做一两分钟，够排除明显的错就行，别让用户在车旁边等很久。前提是车会自己停、旁边有人、附近没有落差。
仿真适合用来**筛掉**方案，不能证明方案可行：仿真全部通过、实车照样失败很常见。

### 6. 说清楚验证到什么程度

每次汇报都分开说：实车跑过几次、成功几次；哪些只是离线结果；哪些是推测。几项一起改的，不要说是其中某一项起了作用。发现自己前面说错了，直接更正。

### 7. 怎样算调好了

“刚才过去了”不算。开始前就和用户定好标准，免得跑通一次就收工：

- **跑够次数**：常用路线往返各 5 次以上，起点和朝向每次稍微变一变，中途不再改参数。改了就从头数。
- **记四个数**：成功次数、离墙最近、偏离路线最多、路线重算次数。成功和后退看导航日志（`Goal succeeded`、`Running backup`），后三个用 `scripts/analyze_run.py` 算。成功但离墙只有 1–2 cm，下次很可能失败。
- **失败一次也要看原因**，不要当成偶然。分清是参数、操作（比如车头背对出发），还是环境变了。
- **别高估小样本**：全部成功时，能有把握说的成功率下限（95% 置信）大约是：5 次 55%，10 次 74%，20 次 86%，30 次 90%。汇报时说“10 次成功 10 次”，不说“100%”。

调好的那一版存下来：参数、地图、行为树、一份录制和上面四个数，放进 git 或单独的目录。以后每次改动都和它比，**变差了就退回去**，不要在变差的基础上继续加补丁。

## 脚本

都在 `scripts/`，`-h` 有完整说明。标“否”的只读录制和地图，**没装 ROS2 的电脑也能用**：`pip install rosbags numpy scipy opencv-python pyyaml`。

| 脚本 | 用途 | 需要 ROS2 |
|---|---|---|
| `analyze_run.py` | 每次导航的用时、重算次数、偏离路线、离墙最近 | 否 |
| `check_heading.py` | 陀螺仪、里程计、定位三方对比 | 否 |
| `check_map.py` | 查地图阈值、缺口、孤立黑点，另存导航地图 | 否 |
| `add_keepout.py` | 封禁区，同时生成局部代价地图用的那张 | 否 |
| `score_slam.py` | 给几组建图参数打分：终点误差和墙厚 | 否 |
| `strip_map_tf.py` | 离线重放建图前，去掉录制里旧的 map→odom | 是 |
| `plan_matrix.py` | 不动车批量试算路线，比较参数 | 是，还要 Nav2 |

## 参考资料

按需要读，不用全读：

- `references/first-setup.md`：新车或换过硬件后，从量尺寸到第一次试跑的完整顺序
- `references/mapping.md`：录制、离线重放、怎么给建图参数打分、闭环误匹配
- `references/odometry.md`：航向融合、零偏、陀螺仪突变、转弯半径、手柄
- `references/map-and-localization.md`：导航地图怎么处理、AMCL 和 Cartographer 定位怎么选
- `references/planning.md`：车身和外扩、代价、控制器、重规划
- `references/costmap-and-safety.md`：代价地图坐标系、禁区、雷达盲区、测试隔离
- `references/case-study.md`：一个完整案例的前后数字，包括没用的尝试和还没验证的部分

文中数字来自一台约 34×20 cm 的阿克曼小车（2D 雷达只看前方 180°、Jetson Orin Nano、ROS2 Humble）。**当作起点和量级参考，不要照抄**：每个值旁边写了为什么这样取，按自己的车重新算。
