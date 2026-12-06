#!/usr/bin/env bash
# ROS 1 converter demo: synthetic sequence -> upstream make_ros1_bag.py -> read back.
source /opt/ros/noetic/setup.bash
set -u
PORT=$((11300 + ${ROS_DOMAIN_ID:-0}))
export ROS_MASTER_URI=http://localhost:$PORT
roscore -p $PORT > /tmp/roscore.log 2>&1 &
sleep 4
ROOT=/root/Datasets/cu_multi; ENV=kittredge_loop; SEQ=$ROOT/$ENV/robot1
fail=0
python3 /root/CU-Multi/docker/make_synthetic_dataset.py --root $ROOT --env $ENV --robot 1 --scans ${SCANS:-40} || fail=1
( cd /root/CU-Multi/dataset_tools/ros1/conversion_scripts && time python3 make_ros1_bag.py ) 2>&1 | tail -n 6
rosbag info $ROOT/${ENV}_robot1.bag || fail=1
python3 /root/CU-Multi/docker/verify_ros1_bag.py $ROOT/${ENV}_robot1.bag $SEQ || fail=1
kill %1 2>/dev/null
[ $fail -eq 0 ] && echo "[demo-ros1] RESULT: PASS" || echo "[demo-ros1] RESULT: FAIL"
exit $fail
