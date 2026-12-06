#!/usr/bin/env bash
# CU-Multi replication demo (ROS 2 Humble + vis toolkit), headless, CPU only.
# Real data needs a Globus account -> a SYNTHETIC sequence in the CU-Multi layout is used.
source /opt/ros/humble/setup.bash
set -u
ROOT=/root/Datasets/cu_multi; ENV=kittredge_loop; SEQ=$ROOT/$ENV/robot1
OUT=${OUT_DIR:-/root/out}; mkdir -p "$OUT"
fail=0
echo "[demo] 1/4 synthetic CU-Multi sequence"
python3 /root/CU-Multi/docker/make_synthetic_dataset.py --root $ROOT --env $ENV --robot 1 --scans ${SCANS:-40} || fail=1

echo "[demo] 2/4 upstream dataset_tools/ros2/conversion_scripts/make_ros2_bag.py (unmodified)"
rm -rf $ROOT/${ENV}_robot1
( cd /root/CU-Multi/dataset_tools/ros2/conversion_scripts && time python3 make_ros2_bag.py ) 2>&1 | grep -v '^\s*$' | tail -n 8 || fail=1
ros2 bag info $ROOT/${ENV}_robot1 || fail=1
python3 /root/CU-Multi/docker/verify_ros2_bag.py $ROOT/${ENV}_robot1 $SEQ || fail=1

echo "[demo] 3/4 upstream vis toolkit test_visualization (interactive viewer; 20 s under Xvfb)"
# DATASET_PATH is hard-coded in the upstream CMakeLists -> symlink it
HC=/media/donceykong/donceys_data_ssd/datasets/CU_MULTI/data/kittredge_loop
mkdir -p $HC && ln -sfn $SEQ $HC/robot1
timeout 20 xvfb-run -a -s "-screen 0 1280x1024x24" /root/CU-Multi/cu_multi_vis_toolkit/build/test_visualization > $OUT/test_visualization.log 2>&1
rc=$?
grep -E "Successfully|Error|Failed" $OUT/test_visualization.log | head
if [ $rc -eq 124 ] && grep -q "Successfully loaded .* LIDAR timestamps" $OUT/test_visualization.log; then
  echo "[demo] test_visualization: loaded data and entered viewer loop (killed by timeout as expected)"
else echo "[demo] test_visualization rc=$rc"; fail=1; fi

echo "[demo] 4/4 headless toolkit driver: accumulate map with PoseHandler/PointCloud, render PNG"
xvfb-run -a -s "-screen 0 1280x1024x24" /root/vis_demo/build/vis_demo $SEQ/ $OUT/cu_multi_map.png /root/CU-Multi/cu_multi_vis_toolkit/mesh/hunter.obj 2>&1 | grep -v -i "warning" || fail=1
[ -s $OUT/cu_multi_map.png ] && echo "[demo] PNG size: $(stat -c %s $OUT/cu_multi_map.png) bytes" || fail=1

[ $fail -eq 0 ] && echo "[demo] RESULT: PASS" || echo "[demo] RESULT: FAIL"
exit $fail
