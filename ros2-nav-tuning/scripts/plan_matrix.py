#!/usr/bin/env python3
"""不动车，批量试算路线：比较几组规划参数能不能算出路线、离墙多远、要不要倒车(需要 ROS2 + Nav2)。

用法: plan_matrix.py --map 地图.yaml --params nav2.yaml --poses poses.yaml --footprint 0.34x0.20
      加 --sweep footprint_padding=0.02,0.03,0.05,0.07           一次比较一个参数的几个值
      加 --region 0.1,0.0,0.5                                   另外统计某处(x,y,半径)离墙多远，比如窄口
可以给几份 --params 直接对比。poses.yaml 的格式见 assets/poses_example.yaml。
在独立的 ROS 域里启动 map_server 和 planner_server，位姿是假的，不会影响也不会驱动真车。
别在车正在导航时跑：它会占 CPU。"""
import argparse
import copy
import math
import os
import signal
import subprocess
import tempfile
import time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--map", required=True)
ap.add_argument("--params", nargs="+", required=True)
ap.add_argument("--poses", required=True)
ap.add_argument("--footprint", required=True, help="真实车身 长x宽(米)，用来量空隙；规划用的车身以参数文件为准")
ap.add_argument("--sweep", help="参数名=值1,值2；在 global_costmap 和 planner_server 里按名字找")
ap.add_argument("--region", help="x,y,半径")
ap.add_argument("--planner", default="GridBased")
ap.add_argument("--domain", default="92", help="没人用的 ROS_DOMAIN_ID")
ap.add_argument("-v", action="store_true", help="逐条打印")
a = ap.parse_args()
os.environ.update(ROS_DOMAIN_ID=a.domain, ROS_LOCALHOST_ONLY="1")

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from tf2_ros import TransformBroadcaster

from nav_common import GridMap, outline, parse_footprint, yaw_of


def set_key(tree, key, value):
    """把所有同名的键改掉，返回改了几处"""
    n = 0
    for k, v in tree.items():
        if k == key:
            tree[k] = value
            n += 1
        elif isinstance(v, dict):
            n += set_key(v, key, value)
    return n


def variants():
    for f in a.params:
        base = yaml.safe_load(open(f))
        name = os.path.splitext(os.path.basename(f))[0]
        if not a.sweep:
            yield name, base
            continue
        key, values = a.sweep.split("=")
        for v in values.split(","):
            p = copy.deepcopy(base)
            parts = {k: p[k] for k in ("global_costmap", "planner_server") if k in p}
            if not set_key(parts, key, yaml.safe_load(v)):
                # 文件里没写这个参数(用的是默认值)，补到最可能的位置
                if key == "footprint_padding":
                    p["global_costmap"]["global_costmap"]["ros__parameters"][key] = yaml.safe_load(v)
                else:
                    p["planner_server"]["ros__parameters"][a.planner][key] = yaml.safe_load(v)
            yield "%s=%s" % (key, v), p


grid, body = GridMap(a.map), outline(parse_footprint(a.footprint))
pairs = [(p["name"], p["start"], p["goal"]) for p in yaml.safe_load(open(a.poses))["pairs"]]
region = [float(v) for v in a.region.split(",")] if a.region else None
rclpy.init()
node = rclpy.create_node("plan_matrix")
broadcaster = TransformBroadcaster(node)


def fake_tf():
    out = []
    for parent, child in (("map", "odom"), ("odom", "base_link"), ("odom", "base_footprint")):
        t = TransformStamped()
        t.header.stamp = node.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.rotation.w = 1.0
        out.append(t)
    broadcaster.sendTransform(out)


node.create_timer(0.05, fake_tf)


def wait(future, sec):
    rclpy.spin_until_future_complete(node, future, timeout_sec=sec)
    return future.result()


def fill(msg, p):
    msg.header.frame_id = "map"
    msg.pose.position.x, msg.pose.position.y = float(p[0]), float(p[1])
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(math.radians(p[2]) / 2), math.cos(math.radians(p[2]) / 2)


def run(name, params):
    tmp = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    yaml.safe_dump(params, tmp)
    tmp.close()
    log = open(tmp.name + ".log", "w")
    start = lambda *c: subprocess.Popen(c, stdout=log, stderr=log, start_new_session=True)
    procs = [start("ros2", "run", "nav2_map_server", "map_server", "--ros-args", "-p", "yaml_filename:=" + os.path.abspath(a.map)),
             start("ros2", "run", "nav2_planner", "planner_server", "--ros-args", "--params-file", tmp.name)]
    try:
        for srv in ("map_server", "planner_server"):
            client = node.create_client(ChangeState, "/%s/change_state" % srv)
            if not client.wait_for_service(timeout_sec=20):
                return print("%-26s %s 没起来，看 %s.log" % (name, srv, tmp.name))
            for step in (1, 3):  # configure, activate
                req = ChangeState.Request()
                req.transition.id = step
                r = wait(client.call_async(req), 90)
                if r is None or not r.success:
                    return print("%-26s %s 启动失败，看 %s.log" % (name, srv, tmp.name))
        end = time.time() + 3
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        action = ActionClient(node, ComputePathToPose, "compute_path_to_pose")
        action.wait_for_server(timeout_sec=10)
        ok, gaps, near, back, slow = 0, [], [], 0, 0.0
        for label, s, g in pairs:
            goal = ComputePathToPose.Goal()
            goal.use_start, goal.planner_id = True, a.planner
            fill(goal.start, s)
            fill(goal.goal, g)
            handle = wait(action.send_goal_async(goal), 5)
            t = time.time()
            r = wait(handle.get_result_async(), 15) if handle and handle.accepted else None
            slow = max(slow, time.time() - t)
            z = [(p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)) for p in r.result.path.poses] if r and r.status == 4 else []
            if not z:
                if a.v:
                    print("   %-24s 没有路线" % label)
                continue
            ok += 1
            d = [100 * grid.gap(p, body)[0] for p in z]
            gaps.append(min(d))
            here = [v for v, p in zip(d, z) if region and math.hypot(p[0] - region[0], p[1] - region[1]) < region[2]]
            near += [min(here)] if here else []
            rev = sum((v[0] - u[0]) * math.cos(u[2]) + (v[1] - u[1]) * math.sin(u[2]) < -0.005 for u, v in zip(z, z[1:]))
            back += rev > 1
            if a.v:
                print("   %-24s 离墙最近 %.1f cm%s%s" % (label, min(d), ", 指定区域 %.1f cm" % min(here) if here else "", ", 要倒车" if rev > 1 else ""))
        stat = lambda v: "最小 %.1f 中位 %.1f" % (min(v), np.median(v)) if v else "-"
        print("%-26s 算出 %d/%d | 离墙(cm) %s%s | 要倒车 %d 条 | 最慢 %.2f 秒" % (name, ok, len(pairs), stat(gaps), " | 指定区域 " + stat(near) if region else "", back, slow), flush=True)
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGKILL)  # 只结束本脚本自己启动的这两个进程组
            except ProcessLookupError:
                pass
        time.sleep(1)


for variant in variants():
    run(*variant)
