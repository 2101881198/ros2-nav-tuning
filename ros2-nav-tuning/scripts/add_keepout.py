#!/usr/bin/env python3
"""把楼梯口、玻璃后面这类雷达看不见的危险区封成禁区。

用法: add_keepout.py 导航地图.yaml --out 新地图前缀 --polygon 1.0,2.0 3.0,2.0 3.0,4.0 1.0,4.0
      有几块就写几个 --polygon。坐标是地图坐标(米)，可以在 RViz 用 Publish Point 点出来。
写出两张图：
  前缀.yaml          全局规划用，禁区涂黑
  前缀_keepout.yaml  只有禁区，给局部代价地图用(行驶和倒车时也不许进)，接法见 references/costmap-and-safety.md
换了地图坐标就变了，必须重新做一次。"""
import argparse
import os

import cv2
import numpy as np
import yaml

from nav_common import GridMap

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("map")
ap.add_argument("--out", required=True)
ap.add_argument("--polygon", nargs="+", action="append", required=True, metavar="x,y")
a = ap.parse_args()
if os.path.abspath(a.out + ".yaml") == os.path.abspath(a.map):
    raise SystemExit("--out 不能和原图同名，保留一份没封的")

g = GridMap(a.map)
mask = np.zeros(g.occ.shape, np.uint8)
for poly in a.polygon:
    pts = np.array([[float(v) for v in p.split(",")] for p in poly])
    if len(pts) < 3:
        raise SystemExit("一块禁区至少 3 个点")
    cv2.fillPoly(mask, [np.rint(np.c_[(pts[:, 0] - g.ox) / g.res, (pts[:, 1] - g.oy) / g.res]).astype(np.int32)], 1)
mask = mask > 0
closed = (mask & g.free).sum() * g.res ** 2
if closed == 0:
    raise SystemExit("这块区域里没有空地，检查坐标")
black, white = (255, 0) if g.info.get("negate") else (0, 254)
for name, img in ((a.out, np.where(mask, black, g.raw)), (a.out + "_keepout", np.where(mask, 0, 254))):
    cv2.imwrite(name + ".pgm", img.astype(np.uint8)[::-1])
    info = dict(g.info, image=os.path.basename(name) + ".pgm")
    if name != a.out:
        info.update(negate=0, mode="trinary")
    yaml.safe_dump(info, open(name + ".yaml", "w"))
print("封住空地 %.2f 平方米，写出 %s.yaml 和 %s_keepout.yaml" % (closed, a.out, a.out))
print("下一步: 用 plan_matrix.py 试算，确认往禁区里给目标点会失败、正常路线不受影响；现场再放一个实物挡板")
