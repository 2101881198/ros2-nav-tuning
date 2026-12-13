#!/usr/bin/env python3
"""导航前检查地图：未知区域会不会被当成空地、哪里有缺口、有没有孤立黑点；可以另存一张修好的导航地图。

用法: check_map.py 地图.yaml --car-width 0.20 [--out 导航地图前缀] [--preview 图.png]
原图不会改。--out 会写出 前缀.pgm 和 前缀.yaml：阈值改对，车能钻出去的缺口补成墙。"""
import argparse
import os

import cv2
import numpy as np
import yaml

from nav_common import GridMap

UNKNOWN_P = (255 - 205) / 255.0  # map_saver 用灰度 205 存未知，换算成占用概率约 0.196

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("map")
ap.add_argument("--car-width", type=float, required=True, help="车宽(米)，含轮子")
ap.add_argument("--out")
ap.add_argument("--preview")
a = ap.parse_args()

g = GridMap(a.map)
res, cell = g.res, np.ones((3, 3), np.uint8)
has_205 = bool((g.raw == 205).any())
bad = has_205 and float(g.info["free_thresh"]) > UNKNOWN_P and g.info.get("mode", "trinary") == "trinary"
print("地图 %.1f x %.1f m, 一格 %.0f mm" % (g.occ.shape[1] * res, g.occ.shape[0] * res, 1000 * res))
if bad:
    print("问题: free_thresh=%.2f 比未知区域的 0.196 大，没建过的地方会被当成空地。应改成 0.19" % float(g.info["free_thresh"]))
else:
    print("阈值正常: 未知区域不会被当成空地")
occ = g.occ
free = g.prob < min(float(g.info["free_thresh"]), 0.19)
unk = ~occ & ~free
area = lambda m2: m2 / res ** 2  # 平方米 -> 格数
_, label, stat, _ = cv2.connectedComponentsWithStats(free.astype(np.uint8), connectivity=4)
room = label == 1 + stat[1:, cv2.CC_STAT_AREA].argmax()
print("最大的连通空地 %.1f 平方米（其余互不相连的空地车到不了）" % (room.sum() * res ** 2))

# 缺口 = 空地直接挨着大片未知，而且离墙有一段距离(紧贴墙的灰边不算)
_, ulabel, ustat, _ = cv2.connectedComponentsWithStats(unk.astype(np.uint8), connectivity=4)
big = np.isin(ulabel, [i for i in range(1, len(ustat)) if ustat[i, cv2.CC_STAT_AREA] >= area(0.15)])
edge = unk & big & (cv2.dilate(room.astype(np.uint8), cell) > 0) & (g.dist > 0.075)
n, elabel, estat, center = cv2.connectedComponentsWithStats(edge.astype(np.uint8), connectivity=8)
view = cv2.cvtColor(g.raw, cv2.COLOR_GRAY2BGR)
count = 0
for i in range(1, n):
    w = max(estat[i, cv2.CC_STAT_WIDTH], estat[i, cv2.CC_STAT_HEIGHT]) * res + 0.10
    if w < 0.25:
        continue
    count += 1
    x, y = g.world(center[i][1], center[i][0])
    print("缺口 %d: 约 %.2f m 宽, 在 (%.2f, %.2f)%s" % (count, w, x, y, "  <-- 车能钻出去" if w >= a.car_width else ""))
    view[elabel == i] = (0, 0, 255)
print("缺口共 %d 处。先到现场确认是没建到、开着的门，还是玻璃/楼梯口，再决定补墙还是重建" % count)

n, olabel, ostat, center = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
for i in range(1, n):
    ring = (cv2.dilate((olabel == i).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0) & (olabel != i)
    if ostat[i, cv2.CC_STAT_AREA] <= area(0.03) and (~room & ring).sum() < 6:
        x, y = g.world(center[i][1], center[i][0])
        print("孤立黑点 %d 格, 在 (%.2f, %.2f)：可能是桌腿、栏杆立柱(旁边可能有玻璃)，也可能是人走过留下的" % (ostat[i, cv2.CC_STAT_AREA], x, y))
        view[olabel == i] = (255, 0, 255)

out = np.full(occ.shape, 205, np.uint8)
out[free | (unk & ~big)] = 254
out[occ] = 0
out[unk & big & (g.dist > 0.075) & (cv2.dilate(edge.astype(np.uint8), cell) > 0)] = 0
if a.out:
    if os.path.abspath(a.out + ".yaml") == os.path.abspath(a.map):
        raise SystemExit("--out 不能和原图同名")
    cv2.imwrite(a.out + ".pgm", out[::-1])
    yaml.safe_dump(dict(image=os.path.basename(a.out) + ".pgm", mode="trinary", resolution=res, origin=[g.ox, g.oy, 0.0], negate=0, occupied_thresh=0.65, free_thresh=0.19), open(a.out + ".yaml", "w"))
    print("已写出 %s.yaml" % a.out)
if a.preview:
    k = max(1, int(1600 / (2 * occ.shape[1])))
    pair = [cv2.resize(v[::-1], None, fx=k, fy=k, interpolation=cv2.INTER_NEAREST) for v in (view, cv2.cvtColor(out, cv2.COLOR_GRAY2BGR))]
    cv2.imwrite(a.preview, np.hstack([pair[0], np.full((pair[0].shape[0], 10, 3), 128, np.uint8), pair[1]]))
    print("对比图(左: 缺口标红、黑点标紫；右: 导航地图) %s" % a.preview)
