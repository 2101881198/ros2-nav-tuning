#!/usr/bin/env python3
"""给几组 Cartographer 建图参数打分，比较同一份录制离线重放的结果。

用法: score_slam.py 录制目录 a.pbstream b.pbstream ... --laser-x 0.04 [--no-ref]
终点误差: 起点和终点停在同一处、朝向相同时才有意义；用首尾静止时的雷达帧直接配准当参考。没回到起点就加 --no-ref
墙厚:     所有雷达点按轨迹拼起来，看每小块点云在垂直墙面方向有多散(中位数/90 分位)。越小墙越清晰
两个都要看：只看终点误差会选到“误差小但墙变粗”的参数。"""
import argparse
import gzip
import math
import os
import struct

import numpy as np
from scipy.spatial import cKDTree

from nav_common import read_bag

MAGIC = 0x7B1D1F7B5BF501DB


def varint(b, i):
    v = s = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 127) << s
        s += 7
        if c < 128:
            return v, i


def fields(b):
    """最小的 protobuf 解析，省得依赖 cartographer 的 Python 包"""
    i = 0
    while i < len(b):
        key, i = varint(b, i)
        kind = key & 7
        if kind == 0:
            v, i = varint(b, i)
        elif kind == 1:
            v, i = struct.unpack("<d", b[i:i + 8])[0], i + 8
        elif kind == 5:
            v, i = b[i:i + 4], i + 4
        else:
            n, i = varint(b, i)
            v, i = b[i:i + n], i + n
        yield key >> 3, v


def load_pbstream(path):
    """返回轨迹节点 (时间, x, y, yaw) 和闭环约束数量"""
    b = open(path, "rb").read()
    if struct.unpack("<Q", b[:8])[0] != MAGIC:
        raise SystemExit(path + " 不是 pbstream")
    i, nodes, loops = 8, [], 0
    while i < len(b):
        n = struct.unpack("<Q", b[i:i + 8])[0]
        msg = gzip.decompress(b[i + 8:i + 8 + n])
        i += 8 + n
        for f, v in fields(msg):
            if f != 1 or not isinstance(v, bytes):
                continue
            for g, u in fields(v):
                if g == 2 and any(k == 5 and x == 1 for k, x in fields(u)):
                    loops += 1
                if g == 4:
                    for h, x in fields(u):
                        d = dict(fields(x)) if h == 1 else {}
                        if 5 not in d or 1 not in d:
                            continue
                        pose = dict(fields(d[5]))
                        t, q = dict(fields(pose.get(1, b""))), dict(fields(pose.get(2, b"")))
                        nodes.append((d[1] / 1e7 - 62135596800, t.get(1, 0.0), t.get(2, 0.0), 2 * math.atan2(q.get(3, 0.0), q.get(4, 0.0))))
    return np.array(sorted(nodes)), loops


def load_scans(bag, topic, laser_x, far):
    out = []
    for _, _, s in read_bag(bag, [topic]):
        r = np.array(s.ranges)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > max(s.range_min, 0.1)) & (r < far)
        out.append((s.header.stamp.sec + s.header.stamp.nanosec * 1e-9 + (len(r) - 1) * s.time_increment, np.c_[r[ok] * np.cos(ang[ok]) + laser_x, r[ok] * np.sin(ang[ok])]))
    return out


def icp(a, b, t):
    tree = cKDTree(a)
    for _ in range(60):
        c, s = math.cos(t[2]), math.sin(t[2])
        q = np.c_[c * b[:, 0] - s * b[:, 1] + t[0], s * b[:, 0] + c * b[:, 1] + t[1]]
        d, i = tree.query(q)
        k = d <= np.percentile(d, 80)
        u, v = q[k], a[i[k]]
        mu, mv = u.mean(0), v.mean(0)
        uu, _, vv = np.linalg.svd((u - mu).T @ (v - mv))
        rot = vv.T @ uu.T
        if np.linalg.det(rot) < 0:
            vv[1] *= -1
            rot = vv.T @ uu.T
        t = np.array([*(rot @ t[:2] + mv - rot @ mu), t[2] + math.atan2(rot[1, 0], rot[0, 0])])
    return d[k].mean(), t


def end_reference(scans):
    """终点相对起点的真实位姿：首尾多对雷达帧配准取平均"""
    best = min((icp(scans[10][1], scans[-10][1], np.array([x, y, math.radians(g)])) for g in range(-30, 31, 10) for x in (-0.2, 0, 0.2) for y in (-0.2, 0, 0.2)), key=lambda r: r[0])
    many = np.array([icp(scans[i][1], scans[-j][1], best[1])[1] for i in (5, 20, 60, 120) for j in (5, 20, 60, 120)])
    return best[0], many.mean(0), many.std(0)


def wall_thickness(nodes, scans):
    pts, yaw = [], np.unwrap(nodes[:, 3])
    for t, p in scans[::3]:
        if nodes[0, 0] <= t <= nodes[-1, 0]:
            x, y, g = np.interp(t, nodes[:, 0], nodes[:, 1]), np.interp(t, nodes[:, 0], nodes[:, 2]), np.interp(t, nodes[:, 0], yaw)
            c, s, p = math.cos(g), math.sin(g), p[::3]
            pts.append(np.c_[c * p[:, 0] - s * p[:, 1] + x, s * p[:, 0] + c * p[:, 1] + y])
    if not pts:
        raise SystemExit("pbstream 和录制的时间对不上，确认是同一份数据")
    p = np.vstack(pts)
    p = p[np.unique((p / 0.01).astype(int), axis=0, return_index=True)[1]]  # 每 1 cm 留一点，免得停车时的重复点主导结果
    tree, rng = cKDTree(p), np.random.default_rng(0)
    q = p[rng.choice(len(p), min(4000, len(p)), False)]
    out = [math.sqrt(max(np.linalg.eigvalsh(np.cov(p[i].T))[0], 0)) for i in tree.query_ball_point(q, 0.12) if len(i) >= 12]
    return 100 * np.percentile(out, 50), 100 * np.percentile(out, 90)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("pbstream", nargs="+")
    ap.add_argument("--laser-x", type=float, required=True, help="雷达在车体坐标里的 x(米)")
    ap.add_argument("--scan", default="/scan")
    ap.add_argument("--max-range", type=float, default=8)
    ap.add_argument("--no-ref", action="store_true", help="没有回到起点，只比墙厚")
    a = ap.parse_args()
    scans = load_scans(a.bag, a.scan, a.laser_x, a.max_range)
    if not a.no_ref:
        fit, ref, spread = end_reference(scans)
        print("参考: 终点相对起点 x %.1f y %.1f cm, %.1f 度 (配准残差 %.1f cm, 16 对的离散 %.2f %.2f cm)" % (100 * ref[0], 100 * ref[1], math.degrees(ref[2]), 100 * fit, 100 * spread[0], 100 * spread[1]))
        if fit > 0.05 or max(spread[:2]) > 0.02:
            print("注意: 首尾雷达帧对不齐，可能没回到起点，终点误差不可信，请加 --no-ref")
    print("%-28s %10s %10s %10s %10s %6s %6s" % ("pbstream", "终点误差", "朝向误差", "墙厚中位", "墙厚90%", "节点", "闭环"))
    for f in a.pbstream:
        nodes, loops = load_pbstream(f)
        w50, w90 = wall_thickness(nodes, scans)
        end = ["-", "-"]
        if not a.no_ref:
            d, (c, s) = nodes[-1, 1:3] - nodes[0, 1:3], (math.cos(nodes[0, 3]), math.sin(nodes[0, 3]))
            e = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]]) - ref[:2]
            end = ["%.1f cm" % (100 * np.hypot(*e)), "%.2f 度" % abs(math.degrees(math.remainder(nodes[-1, 3] - nodes[0, 3] - ref[2], 2 * math.pi)))]
        print("%-28s %10s %10s %7.2f cm %7.2f cm %6d %6d" % (os.path.basename(f), *end, w50, w90, len(nodes), loops))
