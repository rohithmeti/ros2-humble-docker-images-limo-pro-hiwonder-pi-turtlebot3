#!/bin/bash
# dock.sh [live]  - limo2 shelf docking: shelf_stage (align from a tilted/offset start) -> docking_pid.
# Without "live" both steps are dry runs (no wheel motion). Needs limo2_dds.sh APRILTAG=1 + pallet_finder.
# Emergency stop from any limo2 terminal:  pkill -INT -f "shelf_stage|docking_pid"
source /opt/ros/humble/setup.bash
source /home/agilex/agilex_ws/install/setup.bash
unset ZENOH_CONFIG_OVERRIDE
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=0
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file:///home/agilex/agilex_ws/cyclonedds_ip.xml}
CFG=$(ros2 pkg prefix limo2_pallet_docking)/share/limo2_pallet_docking/config
DRY=true; [ "$1" = live ] && DRY=false
echo "== shelf_stage (dry_run=$DRY)"
timeout -s INT 100 ros2 run limo2_pallet_docking shelf_stage --ros-args -r __ns:=/limo2 \
    --params-file $CFG/shelf_stage.yaml -p dry_run:=$DRY || { echo "== staging did not finish - docking NOT started"; exit 1; }
[ "$DRY" = true ] && { echo "== dry run: docking_pid not started"; exit 0; }
echo "== docking_pid (live)"
timeout -s INT 60 ros2 run limo2_pallet_docking docking_pid --ros-args -r __ns:=/limo2 \
    --params-file $CFG/docking_pid.yaml -p dry_run:=false
