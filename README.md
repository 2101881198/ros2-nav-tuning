# ros2-nav-tuning

一个给 [Claude Code](https://claude.com/claude-code) 用的 skill：**在真车上给 ROS2 建图和导航调参、排障的方法**。

来自一台阿克曼小车几天的实际调试：从建图重影，到自动穿过约 44 cm 宽的窄口。留下的不是一组“最佳参数”，而是一套做法：先用录制数据找出哪一层出错，再只改那一处，再验证。没用的尝试和判断错的地方也都写了。

用法分两种：车**已经出问题**，从现象速查表进；**新车从零开始**，按 [first-setup.md](ros2-nav-tuning/references/first-setup.md) 一步步来。

*A Claude Code skill (in Chinese) for tuning and debugging ROS 2 SLAM and Nav2 on real robots, especially Ackermann cars in narrow passages. It includes analysis scripts that read rosbag2 files without a ROS installation.*

## 实际效果

[![小车自动穿过窄口、绕开楼梯口，左边是车上相机，右边是同一时刻的 RViz](docs/demo.gif)](https://github.com/2101881198/ros2-nav-tuning/raw/main/docs/demo.mp4)

*4 倍速预览，[下载 43 秒原速视频（3 MB）](https://github.com/2101881198/ros2-nav-tuning/raw/main/docs/demo.mp4)。左边是车上的相机，右边是同一时刻的 RViz。*

- 车宽约 20 cm，先穿过约 44 cm 的窄口，再走 40–48 cm 宽的通道，最后在楼梯口前转弯绕开。
- 绿线是规划的路线，全程只算了一次；红色箭头是目标点。
- 黑色大块是手工加的楼梯禁区。雷达看不见楼梯口，原来的地图上那里是空地。
- 车周围的彩色块是局部代价地图。

这是其中一次成功的去程，用时 36 秒。最后一版参数到录制时共跑了 4 次，都通过了，样本还小。

## 能帮上什么忙

- 建图重影、不闭环，怎么给建图参数客观打分
- `no valid path found`、`Starting point in lethal space`、`trajectory is not feasible`
- 过不去门口和窄通道，车贴墙走、越走越偏
- 代价地图乱飘，里程计航向出错
- 楼梯口、玻璃这类雷达看不见的危险怎么封
- 新车第一次该按什么顺序调，怎样才算调好了

## 安装

```bash
git clone https://github.com/2101881198/ros2-nav-tuning.git
cp -r ros2-nav-tuning/ros2-nav-tuning ~/.claude/skills/
```

之后在 Claude Code 里直接描述现象就行，例如：

> 小车过门口的时候总是停住，日志里一直报 Starting point in lethal space，帮我看看

## 只用脚本

不用 Claude 也可以单独用。标 ✅ 的不需要装 ROS2，把录制拷到自己电脑上就能分析：

```bash
pip install rosbags numpy scipy opencv-python pyyaml
cd ros2-nav-tuning/scripts
python3 analyze_run.py  录制目录 --map 地图.yaml --footprint 0.34x0.20
python3 check_heading.py 录制目录 --moving
python3 check_map.py    地图.yaml --car-width 0.20 --preview check.png
```

| 脚本 | 用途 | 免 ROS2 | 测试情况 |
|---|---|---|---|
| `analyze_run.py` | 用时、重算次数、偏离路线、离墙最近 | ✅ | 用两份实车导航录制测过 |
| `check_heading.py` | 陀螺仪、里程计、定位三方对比 | ✅ | 用有故障和无故障的录制各测过 |
| `check_map.py` | 地图阈值、缺口、孤立黑点 | ✅ | 用实车地图测过 |
| `add_keepout.py` | 生成禁区地图 | ✅ | 用实车地图测过 |
| `score_slam.py` | 建图参数打分 | ✅ | 用实车建图录制测过 |
| `strip_map_tf.py` | 离线重放建图前的数据准备 | | 通用版还没有在 ROS2 上重新测试 |
| `plan_matrix.py` | 不动车批量试算路线 | | 通用版还没有在 ROS2 上重新测试 |

## 适用范围

- 在 ROS2 Humble、Cartographer 2D、Nav2、阿克曼底盘、2D 雷达上验证过。方法对差速车也适用，参数要重新算。
- 数字来自一台车、一个环境，实车次数不多。每个结论是实车、离线还是推测，文中都有标注。
- **软件禁区不能代替实物防护。** 有楼梯或落差的地方，请先放挡板，跑车时人要在旁边。

## 许可证

MIT
