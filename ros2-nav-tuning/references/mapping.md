# 建图（Cartographer 2D）

先确认 `check_heading.py` 没有持续的航向错误。航向错了，建图参数怎么调都会重影。

## 录一份能反复用的数据

不要每换一组参数就重新开车：两次路线不同，结果没法比。录一次，离线重放。

- 起点和终点停在**同一处、同一朝向**，首尾各静止 10 秒以上。这样才算得出终点误差，也最容易闭环。雷达只看得到前方时朝向尤其重要：同一个位置反着停，看到的是另一面墙。
- 开慢，转弯更慢；每个以后要去的地方都真的开到，只从远处扫到的不算。
- 建完图别再挪家具，否则定位会变差。要挪就先挪再建。
- 再录第二份不同路线的数据，留着做验证，调参时不要用它。

## 离线重放

```bash
python3 scripts/strip_map_tf.py 原录制 重放用      # 去掉旧的 map->odom
ros2 run cartographer_ros cartographer_offline_node \
  -configuration_directory 配置目录 -configuration_basenames a.lua \
  -bag_filenames 重放用 -save_state_filename a.pbstream -keep_running=false --ros-args -p use_sim_time:=true
```

比实时快很多：案例里 5 分半的数据 14 秒跑完。先用同一组参数重复跑两三次：结果应当相同，否则比较参数没有意义。

## 打分：两个指标一起看

```bash
python3 scripts/score_slam.py 录制 base.pbstream a.pbstream b.pbstream --laser-x 雷达的x
```

- **终点误差**：回到起点后差多少。
- **墙厚**：墙有多清晰。

只看终点误差会选错。案例里完全不用里程计时终点误差只有 0.3 cm，是所有组里最小的，墙却明显变粗。挑出两项都好的，再用第二份数据验证。

## 参数从哪里动手

| 参数 | 默认 | 什么时候动 | 道理 |
|---|---|---|---|
| `POSE_GRAPH.optimization_problem.odometry_translation_weight`、`odometry_rotation_weight` | 1e5 | 直线里程计没标定过 | 默认几乎完全相信里程计。没校准的数据不该有这么高的权重，案例里降到 1e3 |
| `TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight`、`rotation_weight` | 10、40 | 雷达质量好、里程计一般 | 数字越小，扫描匹配越敢离开里程计给的初值。案例里用 1 和 4 |
| `POSE_GRAPH.constraint_builder.min_score` | 0.55 | 有很多长得像的走廊或房间 | 太低会把不同的地方认成同一处，案例里用 0.7 |
| `TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching` | false | 里程计差、转弯容易丢 | 先粗搜再精修，多占 CPU |

改“几项一起动”的组合时也要留单项对照，否则不知道是谁起的作用。

## 闭环误匹配

相似的墙角会产生错误约束。看 `/constraint_list` 里跨子图约束的残差，正常是几厘米，几米的就是错的。
有少量错误不一定要重建：优化器对离群值有抑制。案例里 1404 条中有 30 条错（约 2%），和另一张独立建的图叠在一起，墙的位置差中位数 2.7 cm，说明没被拉歪。**看图有没有变形，不看错误约束的条数。**

## 保存

`.pgm/.yaml` 和 `.pbstream` 都存：前者给 Nav2，后者给 Cartographer 定位。存完先过一遍 `check_map.py`，再用来导航。
