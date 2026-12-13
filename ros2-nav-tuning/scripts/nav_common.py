"""各脚本共用：读 rosbag2、算车在地图里的位姿、读地图、算车身离墙的空隙。"""
import json
import math
import os
import sys

import numpy as np


def yaw_of(q):
    return 2 * math.atan2(q.z, q.w)


def compose(p, q):
    """位姿相乘：p 坐标系里的 q，(x, y, yaw)"""
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([p[0] + c * q[0] - s * q[1], p[1] + s * q[0] + c * q[1], p[2] + q[2]])


def read_bag(path, topics, t0=None, t1=None):
    """依次给出 (话题, 记录时间秒, 消息)。
    装了 ROS2 就用 rosbag2_py；没装(比如在自己的笔记本上分析)就用纯 Python 的 rosbags: pip install rosbags"""
    if not os.path.exists(os.path.join(path, "metadata.yaml")):
        sys.exit("%s 里没有 metadata.yaml：录制可能还没停。先正常停止录制(Ctrl+C)，或用 ros2 bag reindex 修复" % path)
    try:
        import rosbag2_py  # noqa: F401
        source = _read_ros(path, topics)
    except ImportError:
        source = _read_plain(path, topics)
    for name, t, msg in source:
        if t0 is not None and t < t0:
            continue
        if t1 is not None and t > t1:
            break
        yield name, t, msg()


def _read_ros(path, topics):
    import rosbag2_py as rb
    import yaml
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    info = yaml.safe_load(open(os.path.join(path, "metadata.yaml")))["rosbag2_bagfile_information"]
    reader = rb.SequentialReader()
    reader.open(rb.StorageOptions(uri=path, storage_id=info["storage_identifier"]), rb.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    kinds = {t: get_message(types[t]) for t in topics if t in types}
    if not kinds:
        return
    reader.set_filter(rb.StorageFilter(topics=list(kinds)))
    while reader.has_next():
        name, data, stamp = reader.read_next()
        yield name, stamp / 1e9, lambda d=data, k=kinds[name]: deserialize_message(d, k)


def _read_plain(path, topics):
    try:
        from pathlib import Path

        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        sys.exit("这台电脑没有 ROS2。先 source /opt/ros/<版本>/setup.bash，或者 pip install rosbags")
    with AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        use = [c for c in reader.connections if c.topic in topics]
        if not use:
            return
        for c, stamp, data in reader.messages(connections=use):
            yield c.topic, stamp / 1e9, lambda d=data, k=c.msgtype: reader.deserialize(d, k)


class Track:
    """由 /tf 还原车的位姿。fixed->odom 是定位的修正，odom->base 是里程计。"""

    def __init__(self, fixed="map", odom="odom", base="base_footprint"):
        self.names, self._corr, self._odom = (fixed, odom, base), [], []

    def add(self, t, tf_msg):
        for x in tf_msg.transforms:
            tr = x.transform
            v = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
            if x.child_frame_id.lstrip("/") == self.names[1] and x.header.frame_id.lstrip("/") == self.names[0]:
                self._corr.append((t,) + v)
            elif x.child_frame_id.lstrip("/") == self.names[2] and x.header.frame_id.lstrip("/") == self.names[1]:
                self._odom.append((t,) + v)

    def finish(self):
        if not self._odom:
            sys.exit("/tf 里没有 %s->%s，检查 --odom-frame / --base-frame" % (self.names[1], self.names[2]))
        if not self._corr:
            sys.exit("/tf 里没有 %s->%s：录制时没有开定位，或者要改 --map-frame" % (self.names[0], self.names[1]))
        self.odom, self.corr = np.array(self._odom), np.array(self._corr)
        self.odom[:, 3] = np.unwrap(self.odom[:, 3])
        self.corr[:, 3] = np.unwrap(self.corr[:, 3])
        return self

    def odom_at(self, t):
        return np.array([np.interp(t, self.odom[:, 0], self.odom[:, i]) for i in (1, 2, 3)])

    def corr_at(self, t):
        return self.corr[max(np.searchsorted(self.corr[:, 0], t) - 1, 0), 1:]

    def at(self, t):
        return compose(self.corr_at(t), self.odom_at(t))


def add_frame_args(ap):
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--odom-frame", default="odom")
    ap.add_argument("--base-frame", default="base_footprint")


def parse_footprint(text):
    """'0.34x0.20' 表示以 base 为中心的矩形；也可以直接给 '[[x,y],...]'"""
    if text.strip().startswith("["):
        return np.array(json.loads(text), float)
    length, width = (float(v) for v in text.lower().split("x"))
    return np.array([[length / 2, width / 2], [length / 2, -width / 2], [-length / 2, -width / 2], [-length / 2, width / 2]])


def outline(poly, step=0.01):
    """把车身轮廓加密成点"""
    pts = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        n = max(int(np.hypot(*(b - a)) / step), 1)
        pts.append(a + (b - a) * np.linspace(0, 1, n, endpoint=False)[:, None])
    return np.vstack(pts)


class GridMap:
    """Nav2 地图(yaml + 图片)，按 Nav2 的 trinary 规则分成 墙 / 空地 / 未知。数组第 0 行是 y 最小处。"""

    def __init__(self, yaml_path):
        import cv2
        import yaml

        self.path = yaml_path
        self.info = yaml.safe_load(open(yaml_path))
        image = self.info["image"]
        if not os.path.isabs(image):
            image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
        raw = cv2.imread(image, cv2.IMREAD_GRAYSCALE)
        if raw is None:
            sys.exit("读不到地图图片 " + image)
        self.raw = raw[::-1]
        self.res = float(self.info["resolution"])
        self.ox, self.oy = (float(v) for v in self.info["origin"][:2])
        if abs(float(self.info["origin"][2])) > 1e-6:
            sys.exit("地图 origin 带旋转，这些脚本不支持")
        p = self.raw / 255.0 if self.info.get("negate") else (255 - self.raw.astype(float)) / 255.0
        self.occ = p > float(self.info["occupied_thresh"])
        self.free = p < float(self.info["free_thresh"])
        self.unknown = ~self.occ & ~self.free
        self.prob = p
        self._dist = None

    @property
    def dist(self):
        """每一格到最近的墙有多远(米)"""
        if self._dist is None:
            import cv2

            self._dist = cv2.distanceTransform((~self.occ).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        return self._dist

    def index(self, x, y):
        h, w = self.occ.shape
        i = np.clip(((np.asarray(x) - self.ox) / self.res).astype(int), 0, w - 1)
        j = np.clip(((np.asarray(y) - self.oy) / self.res).astype(int), 0, h - 1)
        return j, i

    def world(self, j, i):
        return self.ox + (i + 0.5) * self.res, self.oy + (j + 0.5) * self.res

    def gap(self, pose, body):
        """车身离墙最近多少米，以及是车身上的哪一点"""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        d = self.dist[self.index(pose[0] + c * body[:, 0] - s * body[:, 1], pose[1] + s * body[:, 0] + c * body[:, 1])]
        k = int(d.argmin())
        return float(d[k]), body[k]


def side_name(p):
    return ("前" if p[0] > 0.05 else "后" if p[0] < -0.05 else "中") + ("左" if p[1] > 0 else "右")
