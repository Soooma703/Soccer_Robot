#!/usr/bin/env bash
# Source this in WSL before any ROS 2 command that must talk to Isaac Sim on Windows.
# Multicast discovery does not work under WSL mirrored networking on this PC, so every
# participant (WSL nodes, ros2 CLI, Isaac Sim) uses UDP on 127.0.0.1 with localhost
# initial peers (Windows and WSL share localhost in mirrored mode).
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER
export FASTRTPS_DEFAULT_PROFILES_FILE="${D}/dds/fastdds_localhost_peers.xml"
