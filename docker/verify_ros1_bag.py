#!/usr/bin/env python3
"""Read back the .bag written by make_ros1_bag.py and check it against the source files."""
import os
import sys

import numpy as np
import rosbag

bag_path, seq = sys.argv[1], sys.argv[2]
lidar = os.path.join(seq, "lidar")
ts = [float(l) for l in open(os.path.join(lidar, "timestamps.txt"))]
poses = np.loadtxt(os.path.join(lidar, "poses_world.txt"))
n = len(ts)
counts, errs = {}, []
pc_i = sem_i = tf_i = 0
with rosbag.Bag(bag_path) as bag:
    for topic, m, t in bag.read_messages():
        counts[topic] = counts.get(topic, 0) + 1
        if topic.endswith("ouster/points"):
            ref = np.fromfile(os.path.join(lidar, "pointclouds", f"lidar_pointcloud_{pc_i}.bin"), np.float32).reshape(-1, 4)
            got = np.frombuffer(m.data, np.float32).reshape(-1, 4)
            if not np.array_equal(ref, got):
                errs.append(f"points {pc_i}")
            pc_i += 1
        elif topic.endswith("semantic_points"):
            lab = np.fromfile(os.path.join(lidar, "labels", f"lidar_pointcloud_{sem_i}.bin"), np.int32)
            if m.width != int(((lab == 45) | (lab == 46)).sum()):
                errs.append(f"semantic {sem_i}")
            sem_i += 1
        elif topic == "/tf":
            v = m.transforms[0].transform.translation
            if np.abs(np.array([v.x, v.y, v.z]) - poses[tf_i][:3]).max() > 1e-6:
                errs.append(f"tf {tf_i}")
            tf_i += 1
print("[verify-ros1] counts:", counts)
print("[verify-ros1] errors:", errs[:5] if errs else "none")
ok = pc_i == n and sem_i == n and tf_i == n and not errs
print(f"[verify-ros1] {'OK' if ok else 'FAIL'}: {pc_i}/{n} clouds bit-identical, {sem_i} semantic clouds, {tf_i} TFs")
sys.exit(0 if ok else 1)
