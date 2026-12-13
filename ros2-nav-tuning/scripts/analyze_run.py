#!/usr/bin/env python3
"""分析录下来的导航：每次跑了多久、算了几次路线、偏离最初路线多少、车身离墙最近多少、定位往回拉了多少。

用法: analyze_run.py 录制目录 --map 地图.yaml --footprint 0.34x0.20            # 列出每一次
      analyze_run.py 录制目录 --map 地图.yaml --footprint 0.34x0.20 --run 2     # 逐秒看第 2 次
录制里要有 /tf /plan /goal_pose，最好有 /cmd_vel。按 /goal_pose 切分每一次导航。"""
import argparse
import math

import numpy as np

from nav_common import GridMap, Track, add_frame_args, outline, parse_footprint, read_bag, side_name, yaw_of

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("bag")
ap.add_argument("--map", required=True, help="导航用的地图 yaml")
ap.add_argument("--footprint", required=True, help="长x宽(米)，按最宽处(含轮子)；或 [[x,y],...]")
ap.add_argument("--run", type=int, help="逐步打印第几次(从 1 数)")
ap.add_argument("--step", type=float, default=1)
ap.add_argument("--goal-topic", default="/goal_pose")
ap.add_argument("--plan-topic", default="/plan")
ap.add_argument("--cmd-topic", default="/cmd_vel")
add_frame_args(ap)
a = ap.parse_args()

grid, body = GridMap(a.map), outline(parse_footprint(a.footprint))
track, goals, plans, cmds = Track(a.map_frame, a.odom_frame, a.base_frame), [], [], []
for name, t, m in read_bag(a.bag, ["/tf", a.goal_topic, a.plan_topic, a.cmd_topic]):
    if name == "/tf":
        track.add(t, m)
    elif name == a.goal_topic:
        goals.append((t, m.pose.position.x, m.pose.position.y))
    elif name == a.plan_topic and len(m.poses) > 1:
        plans.append((t, np.array([(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in m.poses])))
    elif name == a.cmd_topic:
        cmds.append((t, m.linear.x, m.angular.z))
track.finish()
last = track.odom[-1, 0]
if not goals:
    raise SystemExit("录制里没有 %s。要先开录制再给目标点" % a.goal_topic)


def lateral(path, p):
    """离路线的横向偏差(米)，左为正"""
    k = np.hypot(path[:, 0] - p[0], path[:, 1] - p[1]).argmin()
    return -(p[0] - path[k, 0]) * math.sin(path[k, 2]) + (p[1] - path[k, 1]) * math.cos(path[k, 2])


def end_of(t0, limit):
    """动起来之后连续 4 秒不动，就算结束"""
    started, still = False, 0
    for t in np.arange(t0, limit, 0.5):
        moved = np.hypot(*(track.at(min(t + 0.5, limit)) - track.at(t))[:2]) > 0.01
        started |= moved
        still = 0 if moved else still + 1
        if started and still >= 8:
            return t - 3.5
    return limit


for n, (t0, gx, gy) in enumerate(goals, 1):
    t1 = end_of(t0, goals[n][0] if n < len(goals) else last)
    mine = [p for t, p in plans if t0 - 0.3 <= t <= t1]
    times = np.arange(t0, t1, 0.1)
    if not len(times):
        continue
    poses = [track.at(t) for t in times]
    gaps = [grid.gap(p, body) for p in poses]
    k = int(np.argmin([g for g, _ in gaps]))
    dist = sum(np.hypot(*(q - p)[:2]) for p, q in zip(poses, poses[1:]))
    wheel = [track.odom_at(t) for t in times]  # 倒车看里程计，不受定位跳动影响
    back = sum(0.1 for p, q in zip(wheel, wheel[1:]) if (q[0] - p[0]) * math.cos(p[2]) + (q[1] - p[1]) * math.sin(p[2]) < -0.002)
    off = [lateral(mine[0], p) for p in poses] if mine else [float("nan")]
    pull = math.degrees(track.corr_at(t1)[2] - track.corr_at(t0)[2])
    miss = math.hypot(poses[-1][0] - gx, poses[-1][1] - gy)
    print("第 %d 次: %.0f 秒, 走了 %.1f m, 终点离目标 %.2f m" % (n, t1 - t0, dist, miss))
    print("   路线算了 %d 次; 偏离最初路线最多 %.1f cm; 倒车 %.1f 秒" % (len(mine), 100 * np.nanmax(np.abs(off)), back))
    print("   车身离墙最近 %.1f cm, 第 %.0f 秒, %s, 车在 (%.2f, %.2f)" % (100 * gaps[k][0], times[k] - t0, side_name(gaps[k][1]), poses[k][0], poses[k][1]))
    print("   定位把里程计航向拉回了 %+.0f 度%s" % (pull, "   <-- 偏大，用 check_heading.py 查" if abs(pull) > 20 else ""))
    if len(mine) > 3 and np.nanmax(np.abs(off)) > 0.04:
        print("   <-- 频繁重算路线而且越走越偏：看 references/planning.md 的“重规划”一节")
    if a.run == n:
        print("%6s %8s %8s %6s %10s %8s %12s %12s" % ("秒", "x", "y", "朝向", "离墙(cm)", "哪一侧", "偏离路线(cm)", "指令 v/w"))
        for t in np.arange(t0, t1 + 0.01, a.step):
            p = track.at(t)
            g, where = grid.gap(p, body)
            u = [c for c in cmds if c[0] <= t][-1:] or [(0, 0, 0)]
            print("%6.1f %8.2f %8.2f %6.0f %10.1f %8s %12s %+6.2f/%+.2f" % (t - t0, p[0], p[1], math.degrees(math.remainder(p[2], 2 * math.pi)), 100 * g, side_name(where), "%+.1f" % (100 * lateral(mine[0], p)) if mine else "-", u[0][1], u[0][2]))
