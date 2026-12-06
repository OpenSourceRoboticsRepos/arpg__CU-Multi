# CU-Multi (ICRA 2026) replication image: ROS 2 Humble dataset tools + PCL/VTK vis toolkit.
# Headless, CPU only. The real dataset sits on a Globus collection that needs an account,
# so the demo runs the UNMODIFIED upstream tools on a synthetic sequence in the CU-Multi layout.
#
#   docker build --progress=plain -t osrr/arpg__cu-multi:demo .
#   docker run --rm --name osrr_cumulti -e ROS_DOMAIN_ID=197 osrr/arpg__cu-multi:demo
#   # keep outputs (bag info, PNG/PCD of the accumulated map):
#   docker run --rm --name osrr_cumulti -e ROS_DOMAIN_ID=197 -v $PWD/out:/root/out osrr/arpg__cu-multi:demo
#   # with real data (if you have it): mount it at /root/Datasets/cu_multi and run
#   #   cd /root/CU-Multi/dataset_tools/ros2/conversion_scripts && python3 make_ros2_bag.py
#
# ROS 1 converter: see docker/Dockerfile.ros1.
# Upstream dataset_tools/ros2/docker/Dockerfile_ROS2 (ubuntu:22.04 + ros-humble-desktop) also
# builds; this image is a slimmer equivalent on ros:humble.
FROM ros:humble
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-numpy python3-scipy python3-tqdm \
      ros-humble-rosbag2-storage-default-plugins ros-humble-ros2bag \
      ros-humble-sensor-msgs ros-humble-tf2-msgs \
      build-essential cmake libpcl-dev libeigen3-dev \
      xvfb xauth libgl1-mesa-dri \
    && rm -rf /var/lib/apt/lists/*
COPY . /root/CU-Multi
# upstream toolkit, untouched CMakeLists.txt (PCL 1.12 / VTK 9.1 on Jammy)
RUN cd /root/CU-Multi/cu_multi_vis_toolkit && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && make -C build -j3
RUN cp -r /root/CU-Multi/docker/vis_demo /root/vis_demo && cd /root/vis_demo \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && make -C build -j3
ENV LIBGL_ALWAYS_SOFTWARE=1
WORKDIR /root
CMD ["bash", "/root/CU-Multi/docker/run_demo.bash"]
