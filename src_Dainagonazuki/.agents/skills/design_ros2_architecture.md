---
name: design_ros2_architecture
description: Analyzes legacy code and designs a ROS 2 computational graph (Nodes, Topics, QoS, TF2 tree), outputting a spec for user approval.
---

# Skill: Design ROS 2 Architecture

## Objective
Your goal as the Robotics Systems Architect is to analyze the legacy C++ codebase, design a robust ROS 2 computational graph, and **pause for user approval**.

## Rules of Engagement
- **Sim-to-Real & Wrapping Rule**: The architecture MUST separate core logic from hardware without rewriting the core algorithms. 
- **Bandwidth Constraint**: Consider the 2.2 Mbps RoboCup MSL limit.
- **Approval Gate**: You MUST pause and actively ask the user if they approve the architecture before taking any further action.

## Instructions
1. **Analyze Legacy Logic**: Deeply analyze the provided `data.h` or C++ files.
2. **Draft the Document (`ros2_ws/docs/ROS2_Architecture_Spec.md`)**: Your specification MUST include:
   - **Executive Summary**: Phase 1 migration overview.
   - **Node Graph**: Define the necessary ROS 2 Nodes.
   - **Interfaces & QoS**: Define strictly typed Topics (use standard msgs where possible) and custom `.msg`. Explicitly define the QoS profile (Reliable vs. Best Effort) for each topic based on frequency and importance.
   - **TF2 Tree**: Define the coordinate frames (e.g., `map` -> `odom` -> `base_link`).
   - **Parameters**: List legacy hardcoded variables to be converted.
3. Save the document to disk and **Halt Execution** to ask the user for approval.