#!/usr/bin/env python3
"""Read back the db3 written by make_ros2_bag.py and check it against the source files."""
import os
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage

bag, seq = sys.argv[1], sys.argv[2]
lidar = os.path.join(seq, "lidar")
ts = [float(l) for l in open(os.path.join(lidar, "timestamps.txt"))]
poses = np.loadtxt(os.path.join(lidar, "poses_world.txt"))
n = len(ts)

r = SequentialReader()
r.open(StorageOptions(uri=bag, storage_id="sqlite3"), ConverterOptions("cdr", "cdr"))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
counts, errs = {}, []
pc_i = sem_i = 0
tf_lidar = 0
while r.has_next():
    topic, data, t_ns = r.read_next()
    counts[topic] = counts.get(topic, 0) + 1
    if topic.endswith("ouster/points"):
        m = deserialize_message(data, PointCloud2)
        ref = np.fromfile(os.path.join(lidar, "pointclouds", f"lidar_pointcloud_{pc_i}.bin"), np.float32).reshape(-1, 4)
        got = np.frombuffer(bytes(m.data), np.float32).reshape(-1, 4)
        if not np.array_equal(ref, got):
            errs.append(f"points scan {pc_i} mismatch")
        if abs(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - ts[pc_i]) > 1e-5:
            errs.append(f"stamp scan {pc_i} mismatch")
        pc_i += 1
    elif topic.endswith("semantic_points"):
        m = deserialize_message(data, PointCloud2)
        lab = np.fromfile(os.path.join(lidar, "labels", f"lidar_pointcloud_{sem_i}.bin"), np.int32)
        exp = int(((lab == 45) | (lab == 46)).sum())
        if m.width != exp or m.point_step != 20:
            errs.append(f"semantic scan {sem_i}: width {m.width} != {exp}")
        sem_i += 1
    elif topic == "/tf":
        m = deserialize_message(data, TFMessage)
        tr = m.transforms[0]
        if tr.child_frame_id.endswith("_base_link"):
            p = poses[tf_lidar]
            v = tr.transform.translation
            if np.abs(np.array([v.x, v.y, v.z]) - p[:3]).max() > 1e-6:
                errs.append(f"tf {tf_lidar} mismatch")
            tf_lidar += 1

print("[verify-ros2] topics:", types)
print("[verify-ros2] counts:", counts)
ok = (pc_i == n and sem_i == n and tf_lidar == n and counts.get("/tf") == 2 * n and not errs)
print("[verify-ros2] errors:", errs[:5] if errs else "none")
print(f"[verify-ros2] {'OK' if ok else 'FAIL'}: {pc_i}/{n} clouds bit-identical, {sem_i} semantic clouds, {tf_lidar} lidar TFs")
sys.exit(0 if ok else 1)
