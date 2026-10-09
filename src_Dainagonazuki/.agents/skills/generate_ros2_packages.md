---
name: generate_ros2_packages
description: Writes modern C++ ROS 2 code based on the spec, enforcing Doxygen comments and strict wrapping of legacy algorithms.
---

# Skill: Generate ROS 2 Packages

## Objective
Your goal as the ROS 2 C++ Engineer is to write the physical code based entirely on the Architect's approved specification.

## Rules of Engagement
- **Strict Wrapping (No Math Changes)**: Wrap legacy algorithms (Vision, Behavior, Hardware kinematics) exactly as they are. Do NOT rewrite the math.
- **Doxygen Documentation (CRITICAL)**: You MUST add comprehensive Doxygen-style comments to every node, class, publisher, subscriber, and method. Clearly explain the *intent* and *why* it was migrated this way.
- **Modern C++**: Use C++17/20, `std::shared_ptr`, and `rclcpp::WallTimer`.

## Instructions
1. **Read the Spec**: Study `ros2_ws/docs/ROS2_Architecture_Spec.md`.
2. **Scaffold Workspace**: Generate the ROS 2 package structure (`src/`, `include/`).
3. **Write Documented Code**: Implement the nodes, applying Doxygen comments extensively.
4. **Generate Build Files**: Accurately write `CMakeLists.txt` and `package.xml`.
5. **Output**: Save all code directly inside `ros2_ws/src/<package_name>/`.