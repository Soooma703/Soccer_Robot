#!/usr/bin/env bash
# Stop every ROS 2 process of this project in WSL (not the discovery server) and clear Fast DDS shared memory.
pkill -9 -f 'musashi_ws/install' 2>/dev/null
pkill -9 -f 'ros2 launch' 2>/dev/null
pkill -9 -f 'ros2 topic' 2>/dev/null
pkill -9 -f '_ros2_daemon' 2>/dev/null
pkill -9 -f 'demo_nodes_cpp' 2>/dev/null
sleep 1
echo "left: $(pgrep -f 'musashi_ws/install|ros2 launch' | wc -l)"
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
echo "shm files: $(ls /dev/shm | wc -l)"
