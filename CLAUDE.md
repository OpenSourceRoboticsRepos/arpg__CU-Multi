# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Support code for the **CU-Multi** dataset (ICRA 2026, "CU-Multi: A Dataset for Multi-Robot Collaborative Perception"): 4 robots x 2 CU Boulder sites (Main Campus, Kittredge Loop), Ouster LiDAR with semantic labels, RGB-D, IMU, RTK GPS and refined ground-truth poses. The repository holds **no algorithm**, only:

- `dataset_tools/ros1/conversion_scripts/make_ros1_bag.py` — unstructured sequence -> ROS 1 `.bag` (`/tf`, `/robotN/ouster/points`, `/robotN/ouster/semantic_points`).
- `dataset_tools/ros2/conversion_scripts/make_ros2_bag.py` — same to a ROS 2 sqlite3 bag (`rosbag2_py.SequentialWriter`), plus a world->robotN_map identity TF.
- `cu_multi_vis_toolkit/` — C++14 PCL/VTK viewer: library (`PointCloud`: load `.bin` scans / timestamps, transform, voxel downsample; `PoseHandler`: load, nearest, slerp-interpolate poses) + interactive `test_visualization` (keys step 50 scans, `s`/`l` save/load camera).
- `dataset_tools/*/docker/` — upstream Dockerfiles and `run_and_enter_container.bash` (with `<ABS-PATH-TO>` placeholders).

The data itself is on a Globus collection (`origin_id=ae3a873e-d159-4e7b-8a57-9be2699eea52`) that requires a Globus login; there is no anonymous HTTPS endpoint or sample.

## Data layout read by the tools

```
<root>/<env>/robot<N>/lidar/{timestamps.txt, poses_world.txt (x y z qx qy qz qw),
                             pointclouds/lidar_pointcloud_<i>.bin (float32 x,y,z,i),
                             labels/lidar_pointcloud_<i>.bin (int32)}          # converters
                     .../lidar/labels/gt_labels/..., poses/{groundtruth_odom.txt, odom_timestamps.txt}  # vis toolkit
```

Note: this differs from the released layout in the README (`<robot>-<env>_lidar/*.db3` etc.); the converters target the older unstructured release. Paths are hard-coded: converters use `/root/Datasets/cu_multi`, env `kittredge_loop`, robot `1`; the toolkit's `DATASET_PATH` is a compile-time constant in `CMakeLists.txt` (`/media/donceykong/.../kittredge_loop/robot1/`). Semantic clouds keep only labels 45/46 (OSM building/road).

## Build / run (native)

```bash
cd cu_multi_vis_toolkit && cmake -S . -B build && make -C build -j3   # needs libpcl-dev (1.12), VTK 9
./build/test_visualization                                           # needs a display
cd dataset_tools/ros2/conversion_scripts && python3 make_ros2_bag.py # sourced ROS 2 Humble
cd dataset_tools/ros1/conversion_scripts && python3 make_ros1_bag.py # roscore running (Noetic)
```

## Docker (replication)

- `Dockerfile` (root, `ros:humble`): builds the upstream toolkit unmodified + `docker/vis_demo` (headless driver linking `libcu_multi_vis_toolkit.a`). Default CMD `docker/run_demo.bash`: synthetic sequence (`docker/make_synthetic_dataset.py`) -> upstream `make_ros2_bag.py` -> `ros2 bag info` + `docker/verify_ros2_bag.py` (bit-exact point check) -> `test_visualization` under Xvfb for 20 s -> `vis_demo` accumulates a world map and saves PNG/PCD to `/root/out`. Prints `[demo] RESULT: PASS|FAIL`.
- `docker/Dockerfile.ros1` (`ros:noetic-ros-base-focal`): `docker/run_demo_ros1.bash` starts roscore on port 11300+ROS_DOMAIN_ID, runs upstream `make_ros1_bag.py`, `rosbag info`, `docker/verify_ros1_bag.py`.

```bash
docker build -t osrr/arpg__cu-multi:demo . && docker run --rm -e ROS_DOMAIN_ID=197 -v $PWD/out:/root/out osrr/arpg__cu-multi:demo
docker build -f docker/Dockerfile.ros1 -t osrr/arpg__cu-multi:ros1 . && docker run --rm -e ROS_DOMAIN_ID=197 osrr/arpg__cu-multi:ros1
```

With real data, mount it at `/root/Datasets/cu_multi` and run the converter scripts inside the containers.
