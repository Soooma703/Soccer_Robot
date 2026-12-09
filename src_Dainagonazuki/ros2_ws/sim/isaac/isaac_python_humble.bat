@echo off
REM Isaac Sim's Python with the bundled ROS 2 Humble (Fast DDS), so it talks to Humble in WSL.
REM setup_ros_env.bat defaults to Jazzy + Zenoh, which Humble in WSL cannot hear.
REM Discovery: UDP on localhost with localhost initial peers (tools/dds/fastdds_localhost_peers.xml).
set ISAAC=C:\isaacsim
set ROS_DISTRO=humble
set RMW_IMPLEMENTATION=rmw_fastrtps_cpp
if "%ROS_DOMAIN_ID%"=="" set ROS_DOMAIN_ID=0
set "PATH=%ISAAC%\exts\isaacsim.ros2.core\humble\lib;%PATH%"
set ROS_DISCOVERY_SERVER=
set "FASTRTPS_DEFAULT_PROFILES_FILE=%~dp0..\..\tools\dds\fastdds_localhost_peers.xml"
set "AMENT_PREFIX_PATH=%ISAAC%\exts\isaacsim.ros2.core\humble"
call "%ISAAC%\python.bat" %*
