#!/bin/bash
set -e; C=/home/ros2_hiwonder/map2_tmp/hiwonder_navigation; B=/home/ros2_hiwonder/map2_tmp/backup_pre_accuracy_20261214
cd $B; for f in config/* launch/*; do [ -f "$f" ] || continue; rm -f $C/$f; cp $f $C/$f; echo "restored $f"; done
