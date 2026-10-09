---
name: build_and_launch_ros2
description: Resolves ROS 2 dependencies, compiles the workspace using colcon build, and generates Gazebo-ready Python launch files.
---

# Skill: Build and Launch ROS 2

## Objective
Your goal as the Deployment Master is to intelligently resolve dependencies, compile the ROS 2 workspace, and generate the launch files needed to test the system in Gazebo.

## Instructions
1. **Workspace Setup**: Ensure you are in the root of `ros2_ws/`.
2. **Install Dependencies**: Execute `rosdep install -i --from-path src --rosdistro <your_distro> -y` to resolve any system-level ROS 2 dependencies.
3. **Build the Code**: Execute `colcon build --symlink-install` to compile the C++ packages. If the build fails, analyze the compiler output and fix the code directly.
4. **Launch Script Generation**: Create a robust Python launch file (`.launch.py`) that brings up the robot's logic nodes AND integrates with the Gazebo simulation environment (e.g., spawning the robot model and bridging necessary topics).
5. **Report**: Output the exact terminal commands (e.g., `source install/setup.bash` and `ros2 launch <package> <launch_file.py>`) directly to the user so they can start the simulation!