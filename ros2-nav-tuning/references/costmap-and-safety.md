# 代价地图和安全

## RViz 里那块彩色的是什么

局部代价地图：跟着车走的一小块，记录车身边哪里不能去。默认 costmap 配色里，紫色是障碍，青色是车中心不能进的范围，红蓝渐变是靠近障碍的代价。

## 墙糊成扇形、整块乱转

局部代价地图默认在 `odom` 坐标系。里程计航向一旦出错，以前标下的障碍会跟着转，抹到没有东西的地方，车会无故停下。激光定位在往回拉，所以车看起来还走得对，容易被忽略。

1. 用 `check_heading.py` 找里程计的问题，这是根源。
2. 定位连续可靠时，把局部代价地图和 `behavior_server` 的 `global_frame` 都改成 `map`，**两个必须一致**。代价是定位跳动时障碍会跟着跳几厘米；定位经常大跳的车不要这样改。

案例里改完只跑过一次，而且那次陀螺仪没有出错，所以“出错时也不怕”还没有实车证据。

## 雷达看不见的地方

2D 雷达只扫一个水平面：

- **楼梯口、落差**：光束从上方扫过去，地图上是空地，路线会直接穿过去。
- **玻璃**：穿过去或反射。地图上可能只剩一根孤立的立柱黑点。
- 矮的、悬空的物体；只装在前面的雷达看不见后方。

对照相机画面或到现场走一遍，不要只看地图。**最可靠的是实物挡板**，软件禁区依赖定位正确，手柄开车也不受它保护。

## 封禁区：两层都要

```bash
python3 scripts/add_keepout.py 地图_nav.yaml --out 地图_safe --polygon x1,y1 x2,y2 x3,y3 x4,y4
```

1. **全局**：用涂黑的 `地图_safe.yaml` 规划，路线不进去。
2. **局部**：车会偏离路线，恢复行为还会盲退，所以碰撞检查也要知道。`地图_safe_keepout.yaml` 用第二个 `map_server` 发到单独的话题，再加进局部代价地图：

```python
Node(package="nav2_map_server", executable="map_server", name="keepout_map_server",
     parameters=[{"yaml_filename": "地图_safe_keepout.yaml", "topic_name": "keepout_map", "frame_id": "map"}]),
Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_keepout",
     parameters=[{"autostart": True, "node_names": ["keepout_map_server"]}]),
```

```yaml
plugins: [keepout_layer, obstacle_layer, inflation_layer]
keepout_layer: {plugin: "nav2_costmap_2d::StaticLayer", map_topic: /keepout_map, map_subscribe_transient_local: true}
```

边界离危险边缘留出 定位误差 + 跟踪偏差 + 刹车距离，再多给一些，案例用 30 cm。

封完不动车先验证：往禁区里给目标点必须失败；局部代价地图里看得到的禁区应全部是障碍；正常的去程、回程、掉头仍能算出来。第一次实车跑，人站在车和危险处之间。

**重新建图后坐标会变，禁区必须重做。** 旧地图和旧的启动文件里没有禁区，要告诉用户别再用。

## 测试隔离

- 试算和仿真：独立的 `ROS_DOMAIN_ID`，加 `ROS_LOCALHOST_ONLY=1`，每个并行任务一个域号。
- 在车上重放录制时不要放出 `/cmd_vel`，用 `--topics` 只选要看的。
- 重放导航录制时注意旧的 `map→odom` 会和正在跑的定位冲突。

## 给别人看的录像

相机支持 MJPG 时用 `ffmpeg -f v4l2 -input_format mjpeg -i /dev/video0 -c copy` 原样存盘，几乎不占 CPU。RViz 不要现场录屏，停车后用 bag 重放再录，和相机按系统时间对齐。先检查画面里有没有隐私。
