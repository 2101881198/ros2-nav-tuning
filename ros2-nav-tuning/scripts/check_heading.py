#!/usr/bin/env python3
"""逐段对比三个转动速度：陀螺仪、里程计(EKF)、定位(激光)。用来判断是哪个传感器错了。

用法: check_heading.py 录制目录 [--step 2] [--imu /imu/data_raw] [--odom /odom]
录制里要有 /tf、/odom，最好有原始 IMU。定位是当参考用的，它本身要可信(雷达点贴在墙上)。

怎么看: 里程计跟陀螺仪一致、但都跟定位不一致 -> 陀螺仪有问题(零偏或突变)
        里程计跟陀螺仪不一致                   -> EKF 融合了别的航向来源，检查 odomN_config
        只有零星一两段、正负交替               -> 多半是急转时的时间差，不是故障"""
import argparse
import math

import numpy as np

from nav_common import Track, add_frame_args, read_bag

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("bag")
ap.add_argument("--step", type=float, default=2, help="每段多少秒")
ap.add_argument("--imu", default="/imu/data_raw")
ap.add_argument("--odom", default="/odom")
ap.add_argument("--limit", type=float, default=4, help="差多少 度/秒 算异常")
ap.add_argument("--moving", action="store_true", help="只打印车在动的段")
add_frame_args(ap)
a = ap.parse_args()

track, imu, speed = Track(a.map_frame, a.odom_frame, a.base_frame), [], []
for name, t, m in read_bag(a.bag, ["/tf", a.imu, a.odom]):
    if name == "/tf":
        track.add(t, m)
    elif name == a.imu:
        imu.append((t, m.angular_velocity.z))
    else:
        speed.append((t, m.twist.twist.linear.x))
track.finish()
imu, speed = np.array(imu).reshape(-1, 2), np.array(speed).reshape(-1, 2)
t0, t1 = max(track.odom[0, 0], track.corr[0, 0]), min(track.odom[-1, 0], track.corr[-1, 0])
print("%12s %7s %9s %9s %9s %12s" % ("时间(s)", "车速", "陀螺仪", "里程计", "定位", "里程计-定位"))
bad, run, longest, total, moving = [], 0, 0, 0.0, 0
for s in np.arange(t0, t1 - a.step / 2, a.step):
    e = min(s + a.step, t1)
    mean = lambda v: v[(v[:, 0] >= s) & (v[:, 0] < e), 1].mean() if len(v) and ((v[:, 0] >= s) & (v[:, 0] < e)).any() else float("nan")
    d_odom = track.odom_at(e)[2] - track.odom_at(s)[2]
    d_corr = math.remainder(track.corr_at(e)[2] - track.corr_at(s)[2], 2 * math.pi)
    deg = lambda v: math.degrees(v)
    err = -deg(d_corr) / (e - s)  # 定位每秒要往回拉多少，就是里程计每秒多转了多少
    total += abs(err) * (e - s) if abs(err) > a.limit else 0
    v = mean(speed)
    moving += abs(v) > 0.05
    hit = abs(err) > a.limit
    run = run + 1 if hit and (not bad or np.sign(err) == np.sign(bad[-1][1]) or run == 0) else (1 if hit else 0)
    longest = max(longest, run)
    if hit:
        bad.append((s - t0, err))
    if hit or not a.moving or abs(v) > 0.05:
        print("%5.0f-%-6.0f %+7.2f %+9.2f %+9.2f %+9.2f %+12.2f%s" % (s - t0, e - t0, v, deg(mean(imu)), deg(d_odom) / (e - s), deg(d_odom + d_corr) / (e - s), err, "  <--" if hit else ""))
print("\n角速度单位 度/秒。车在动的段 %d，异常段 %d，最长连续 %d 段" % (moving, len(bad), longest))
if longest >= 3:
    print("结论: 航向有持续错误(累计约 %.0f 度)。看陀螺仪那一列跟里程计是否一致(符号可能因安装方向相反)，判断是传感器还是融合配置" % total)
elif bad:
    print("结论: 只有零星异常，多半是急转时的时间差")
else:
    print("结论: 里程计航向和定位一致")
