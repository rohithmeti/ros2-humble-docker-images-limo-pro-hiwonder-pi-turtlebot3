#!/bin/bash
# apply the staged accuracy files (backup first); takes effect at the next nav stack start
set -e; C=/home/ros2_hiwonder/map2_tmp/hiwonder_navigation; T=/home/ros2_hiwonder/map2_tmp/accuracy_staged
B=/home/ros2_hiwonder/map2_tmp/backup_pre_accuracy_20261214; mkdir -p $B/config $B/launch
cd $T; for f in config/* launch/*; do [ -f "$f" ] || continue; cp -L $C/$f $B/$f; rm -f $C/$f; cp $f $C/$f; echo "applied $f"; done
