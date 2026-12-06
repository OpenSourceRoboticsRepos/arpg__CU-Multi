---
venue: ICRA
year: 2026
repo: arpg__CU-Multi
url: https://github.com/arpg/CU-Multi
commit: 705d497
paper: "CU-Multi: A Dataset for Multi-Robot Collaborative Perception"
languages: Python, C++ (PCL/VTK)
ros: ROS 2 Humble, ROS 1 Noetic
upstream_docker: "ros2 Dockerfile_ROS2 works (converter verified in it); ros1 Dockerfile_ros1 broken (pip install of openai/langchain/... fails on Python 3.8: jiter>=0.10 unavailable)"
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/Dockerfile.ros1, docker/run_demo.bash, docker/run_demo_ros1.bash, docker/make_synthetic_dataset.py, docker/verify_ros2_bag.py, docker/verify_ros1_bag.py, docker/vis_demo/{CMakeLists.txt,vis_demo.cpp}
base_image: ros:humble (demo), ros:noetic-ros-base-focal (ros1)
gpu_required: "no"
data: synthetic (40-scan Ouster-like sequence in the CU-Multi layout); real dataset only via Globus with account login
demo: synthetic sequence -> upstream make_ros2_bag.py / make_ros1_bag.py -> bag read back and checked bit-exact; upstream vis toolkit built, test_visualization run under Xvfb, headless driver accumulates a world map with the toolkit classes and saves PNG/PCD
run_command: docker build --progress=plain -t osrr/arpg__cu-multi:demo . && docker run --rm --name osrr_cumulti -e ROS_DOMAIN_ID=197 osrr/arpg__cu-multi:demo ; docker build -f docker/Dockerfile.ros1 -t osrr/arpg__cu-multi:ros1 . && docker run --rm --name osrr_cumulti_ros1 -e ROS_DOMAIN_ID=197 osrr/arpg__cu-multi:ros1
result: partial
result_detail: "real data not obtainable without a Globus account; on synthetic data ROS2 bag 160 msgs and ROS1 bag 120 msgs, 40/40 clouds bit-identical, semantic/TF checks OK; vis toolkit builds, test_visualization loads 40 poses/40 scans; 1.92 M-pt map rendered to PNG; [demo] RESULT: PASS and [demo-ros1] RESULT: PASS"
fixes: no anonymous data -> synthetic sequence generator in the layout the scripts read; hard-coded DATASET_PATH in toolkit CMakeLists -> symlink in container; upstream ros1 Dockerfile broken -> minimal docker/Dockerfile.ros1; PCLVisualizer::spinOnce segfaults (XPending) with PCL 1.12/VTK 9.1 under Xvfb -> driver renders via RenderWindow::Render(); scipy 1.3 on Focal lacks Rotation.as_matrix -> generator uses numpy
image_size: 3.06 GB (demo), 2.42 GB (ros1)
build_minutes: 10
work_minutes: 35
date: "2026-12-06"
---

## Summary

CU-Multi is a **dataset paper**: 4 robots x 2 sites on the CU Boulder campus, Ouster LiDAR with
semantic labels, RGB-D, IMU, RTK GPS and ground-truth poses. The repository holds no algorithm,
only (a) Python converters from the "unstructured" release to ROS 1 `.bag` / ROS 2 sqlite3 bags
and (b) a small C++ PCL/VTK visualization toolkit. The data is served from a Globus collection
(`origin_id=ae3a873e-d159-4e7b-8a57-9be2699eea52`) that needs a Globus login; the project page
(arpg.colorado.edu/cumulti) links only to it, the Globus transfer API refuses anonymous
requests ("No credentials supplied"), and no sample or mirror exists. No account was created.

So the tools were containerized, built and exercised end to end on a **synthetic** sequence
written in the exact file layout the scripts read. Both converters (unmodified) produce bags that
read back bit-exact; the toolkit builds and its loaders and transforms produce a correct world
map. The paper's content (the data) could not be checked, so the result is **partial**.

## Repository

- `dataset_tools/ros2/conversion_scripts/make_ros2_bag.py`: reads `lidar/{timestamps.txt, poses_world.txt, pointclouds/*.bin, labels/*.bin}` and writes `/tf` (map->base_link plus identity world->map), `robotN/ouster/points`, `robotN/ouster/semantic_points` (only labels 45/46). Paths hard-coded to `/root/Datasets/cu_multi`, `kittredge_loop`, robot 1.
- `dataset_tools/ros1/conversion_scripts/make_ros1_bag.py`: the same for ROS 1 (needs a roscore for `rospy.init_node`).
- `dataset_tools/*/docker/`: upstream Dockerfiles and run scripts (with `<ABS-PATH-TO>` placeholders, X11, `--privileged`).
- `cu_multi_vis_toolkit/`: static library (`PointCloud`, `PoseHandler`) + interactive `test_visualization`. `DATASET_PATH` is a compile-time constant pointing at the author's disk.
- The README's released layout (`<robot>-<env>_lidar/*.db3`, ...) differs from what the converters read. They target an older, unstructured release.

## Steps

1. Read the README and sources. Searched for anonymous data: project page -> Globus only; `curl https://transfer.api.globus.org/v0.10/endpoint/<id>` -> `ClientError.AuthenticationFailed: No credentials supplied`. No public HTTPS (`*.data.globus.org`) domain can be discovered without auth. No sample on arXiv either.
2. Tried the upstream Dockerfiles (`docker build`, logs in scratch):
   - `Dockerfile_ROS2` (ubuntu:22.04 + ros-humble-desktop): **builds** (4.04 GB, ~16 min at load ~10). Its `make_ros2_bag.py` run on 10 synthetic scans: `[verify-ros2] OK: 10/10 clouds bit-identical`. The image was removed afterwards.
   - `Dockerfile_ros1` (nvidia/cuda 20.04 + noetic + a long list of unrelated pip packages): **fails** at `pip3 install ... openai guidance langchain ...`: `ERROR: Could not find a version that satisfies the requirement jiter<1,>=0.10.0 (from openai)` (Python 3.8). A later RUN line also has a trailing space after `\` (`ros-noetic-turtlesim \   `), which would break that step as well.
3. Wrote `docker/make_synthetic_dataset.py`: a road disc (label 46), 12 box buildings (45) and vegetation (70); the robot drives a 20 m circle; 40 scans at 20 Hz with about 77 k points each (float32 x,y,z,i), int32 labels in both `labels/` and `labels/gt_labels/`, and poses in `lidar/poses_world.txt` and `poses/groundtruth_odom.txt`.
4. Root `Dockerfile` on `ros:humble` + libpcl-dev (PCL 1.12/VTK 9.1) + Xvfb: builds the upstream toolkit with its own CMakeLists (make -j3, clean) and `docker/vis_demo`, a headless driver linking `libcu_multi_vis_toolkit.a`.
5. First runs: `set -u` before `source setup.bash` -> `AMENT_TRACE_SETUP_FILES: unbound variable` (fixed the order). On Focal, scipy 1.3 has no `Rotation.as_matrix` (fixed with plain numpy). `vis_demo` segfaulted; gdb: `_XEventsQueued <- XPending <- vtkXRenderWindowInteractor::StartEventLoop <- PCLVisualizer::spinOnce` (a known PCL 1.12 + VTK 9 problem). Replaced it with `getRenderWindow()->Render()` + `saveScreenshot`.
6. `docker/Dockerfile.ros1` (ros:noetic-ros-base-focal + numpy/scipy/tqdm): roscore on port 11497 (11300+197), runs the upstream `make_ros1_bag.py` and checks the result.

## Result

ROS 2 / toolkit image (`uptime` load ~8-12, wall 39 s):
```
[demo] 2/4 upstream dataset_tools/ros2/conversion_scripts/make_ros2_bag.py (unmodified)
real	0m15.732s
Bag size:          98.8 MiB      Messages: 160
Topic: robot1/ouster/semantic_points | sensor_msgs/msg/PointCloud2 | Count: 40
Topic: robot1/ouster/points | sensor_msgs/msg/PointCloud2 | Count: 40
Topic: /tf | tf2_msgs/msg/TFMessage | Count: 80
[verify-ros2] OK: 40/40 clouds bit-identical, 40 semantic clouds, 40 lidar TFs
[demo] 3/4 upstream vis toolkit test_visualization (interactive viewer; 20 s under Xvfb)
Successfully loaded 40 poses.
Successfully loaded 40 LIDAR timestamps.
[demo] test_visualization: loaded data and entered viewer loop (killed by timeout as expected)
[vis] raw points: 3095464, accumulated downsampled map: 1918303, |z|<0.1 m: 1233844, interp-vs-nearest pose diff: 0
[vis] mesh loaded: 364628 polygons
[vis] screenshot: /root/out/cu_multi_map.png
[demo] RESULT: PASS
```
The PNG shows the 40 scans merged into a coherent world map: crisp building boxes and vegetation
clusters, with the road at z=0. This confirms that the toolkit's pose loading, slerp interpolation and
transform are correct.

ROS 1 image (load ~7.6, wall 15 s):
```
real	0m9.249s
size: 98.6 MB  messages: 120
/robot1/ouster/points 40 msgs, /robot1/ouster/semantic_points 40 msgs, /tf 40 msgs
[verify-ros1] OK: 40/40 clouds bit-identical, 40 semantic clouds, 40 TFs
[demo-ros1] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/arpg__CU-Multi.git
cd arpg__CU-Multi
docker build --progress=plain -t osrr/arpg__cu-multi:demo .
docker run --rm --name osrr_cumulti -e ROS_DOMAIN_ID=197 -v $PWD/out:/root/out osrr/arpg__cu-multi:demo
docker build --progress=plain -f docker/Dockerfile.ros1 -t osrr/arpg__cu-multi:ros1 .
docker run --rm --name osrr_cumulti_ros1 -e ROS_DOMAIN_ID=197 osrr/arpg__cu-multi:ros1
# with real data (Globus account required): -v <data>:/root/Datasets/cu_multi and run the converter scripts
```

## Limitations / notes

- The actual dataset (the paper's contribution) was not accessed: a Globus account is required and none was created. Nothing about the data (trajectories, GT accuracy, labels) was verified.
- The converters read an older unstructured layout (`lidar/pointclouds/*.bin`, `poses_world.txt`), not the db3-based layout the README now describes, so they may not apply directly to the current release.
- Only LiDAR/TF conversion exists in the scripts; camera, IMU and GPS streams are not handled.
- `test_visualization` is interactive (keyboard stepping); headless, it was only checked to load data and enter its render loop. `PCLVisualizer::spinOnce` crashes under Xvfb with PCL 1.12/VTK 9.1, so the driver avoids it. The toolkit's `camera.cpp` / `dataset.h` are empty stubs.
- CPU only (GPU down); nothing in the repo needs a GPU.
- Build logs: /data/ecervera/replication_scratch/arpg__CU-Multi/ (build_demo.log, build_ros1.log, build_upstream_ros1.log, build_upstream_ros2.log, run_demo.log, run_ros1.log, out/).
