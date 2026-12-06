#!/usr/bin/env python3
"""Generate a small SYNTHETIC CU-Multi-style sequence (the real data is on a
Globus collection that requires an account, see CLAUDE.md).

Layout written (the union of what the repo's tools read):

  <root>/<env>/robot<N>/
    lidar/timestamps.txt                       one unix time [s] per scan
    lidar/poses_world.txt                      x y z qx qy qz qw per scan (lidar in world/map)
    lidar/pointclouds/lidar_pointcloud_<i>.bin float32 x,y,z,intensity (sensor frame)
    lidar/labels/lidar_pointcloud_<i>.bin      int32 semantic label per point (converters)
    lidar/labels/gt_labels/lidar_pointcloud_<i>.bin   same labels (vis toolkit path)
    poses/groundtruth_odom.txt, poses/odom_timestamps.txt  (vis toolkit ground truth)

Scene: flat road (label 46), a ring of box buildings (label 45), scattered
vegetation (label 70); the robot drives a circle, an Ouster-like 64-beam
sensor is simulated by sampling points on the surfaces it can see.
"""
import argparse
import os

import numpy as np


def scene_points(rng):
    pts, lab = [], []
    # road / ground disc, radius 60 m, z = 0
    n = 120000
    r = 60 * np.sqrt(rng.random(n))
    th = 2 * np.pi * rng.random(n)
    pts.append(np.c_[r * np.cos(th), r * np.sin(th), np.zeros(n)])
    lab.append(np.full(n, 46))
    # 12 box buildings on a 45 m ring, 8x8x10 m, sample the walls
    for k in range(12):
        a = 2 * np.pi * k / 12
        cx, cy = 45 * np.cos(a), 45 * np.sin(a)
        m = 6000
        side = rng.integers(0, 4, m)
        u = rng.uniform(-4, 4, m)
        z = rng.uniform(0, 10, m)
        x = np.where(side == 0, -4, np.where(side == 1, 4, u)) + cx
        y = np.where(side == 2, -4, np.where(side == 3, 4, u)) + cy
        pts.append(np.c_[x, y, z])
        lab.append(np.full(m, 45))
    # vegetation blobs
    m = 20000
    c = rng.uniform(-35, 35, (40, 2))
    idx = rng.integers(0, 40, m)
    pts.append(np.c_[c[idx] + rng.normal(0, 1.0, (m, 2)), rng.uniform(0, 4, m)])
    lab.append(np.full(m, 70))
    return np.vstack(pts), np.concatenate(lab).astype(np.int32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="/root/Datasets/cu_multi")
    ap.add_argument("--env", default="kittredge_loop")
    ap.add_argument("--robot", default="1")
    ap.add_argument("--scans", type=int, default=40)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)

    seq = os.path.join(a.root, a.env, f"robot{a.robot}")
    lidar = os.path.join(seq, "lidar")
    for d in ("pointclouds", "labels", "labels/gt_labels"):
        os.makedirs(os.path.join(lidar, d), exist_ok=True)
    os.makedirs(os.path.join(seq, "poses"), exist_ok=True)

    world, wlab = scene_points(rng)
    t0 = 1716000000.0
    ts, poses = [], []
    for i in range(a.scans):
        t = t0 + 0.05 * i                       # 20 Hz like the Ouster
        phi = 2 * np.pi * i / a.scans
        pos = np.array([20 * np.cos(phi), 20 * np.sin(phi), 1.0])
        yaw = phi + np.pi / 2                    # heading tangent to the circle
        q = np.array([0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)])  # x y z w
        ts.append(t)
        poses.append(np.r_[pos, q])
        # points in sensor frame within 50 m, random 60% subset (occlusion surrogate)
        Rm = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        local = (world - pos) @ Rm               # R^T (p - t)
        rng_m = np.linalg.norm(local, axis=1)
        keep = (rng_m < 50) & (rng_m > 0.5) & (rng.random(len(local)) < 0.6)
        lp = local[keep] + rng.normal(0, 0.01, (keep.sum(), 3))
        inten = rng.uniform(0, 255, keep.sum())
        cloud = np.c_[lp, inten].astype(np.float32)
        labels = wlab[keep].astype(np.int32)
        name = f"lidar_pointcloud_{i}.bin"
        cloud.tofile(os.path.join(lidar, "pointclouds", name))
        labels.tofile(os.path.join(lidar, "labels", name))
        labels.tofile(os.path.join(lidar, "labels", "gt_labels", name))

    with open(os.path.join(lidar, "timestamps.txt"), "w") as f:
        f.writelines(f"{t:.6f}\n" for t in ts)
    for p in (os.path.join(lidar, "poses_world.txt"),
              os.path.join(seq, "poses", "groundtruth_odom.txt")):
        with open(p, "w") as f:
            f.writelines(" ".join(f"{v:.9f}" for v in pz) + "\n" for pz in poses)
    with open(os.path.join(seq, "poses", "odom_timestamps.txt"), "w") as f:
        f.writelines(f"{t:.6f}\n" for t in ts)
    print(f"[synthetic] wrote {a.scans} scans to {seq}")


if __name__ == "__main__":
    main()
