#!/usr/bin/env python3
"""离线重放建图前，去掉录制里旧的 map->odom，只保留建图需要的话题(需要 ROS2)。
用法: strip_map_tf.py 原录制目录 输出目录 [--map-frame map] [--topics /scan /odom /imu/data /tf /tf_static]
不去掉的话，离线的 Cartographer 会和录制里的旧定位抢同一个坐标变换。"""
import argparse
import os

import rosbag2_py as rb
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("src")
ap.add_argument("dst")
ap.add_argument("--map-frame", default="map")
ap.add_argument("--topics", nargs="+", default=["/scan", "/odom", "/imu/data", "/tf", "/tf_static"])
a = ap.parse_args()

kind = yaml.safe_load(open(os.path.join(a.src, "metadata.yaml")))["rosbag2_bagfile_information"]["storage_identifier"]
reader, writer = rb.SequentialReader(), rb.SequentialWriter()
reader.open(rb.StorageOptions(uri=a.src, storage_id=kind), rb.ConverterOptions("", ""))
writer.open(rb.StorageOptions(uri=a.dst, storage_id=kind), rb.ConverterOptions("", ""))
for t in reader.get_all_topics_and_types():
    if t.name in a.topics:
        writer.create_topic(t)
count, dropped = {}, 0
while reader.has_next():
    name, data, stamp = reader.read_next()
    if name not in a.topics:
        continue
    if name == "/tf":
        msg = deserialize_message(data, TFMessage)
        keep = [x for x in msg.transforms if x.header.frame_id.lstrip("/") != a.map_frame]
        dropped += len(msg.transforms) - len(keep)
        if not keep:
            continue
        msg.transforms = keep
        data = serialize_message(msg)
    writer.write(name, data, stamp)
    count[name] = count.get(name, 0) + 1
print("写出:", count, "\n去掉 %s->*: %d 条" % (a.map_frame, dropped))
