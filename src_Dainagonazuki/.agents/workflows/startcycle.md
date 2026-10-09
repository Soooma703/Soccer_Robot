---
description: Start the Autonomous ROS 2 Migration Pipeline sequence with a legacy C++ codebase or idea
---

When the user types `/startcycle <legacy_code_or_idea>`, orchestrate the ROS 2 migration and simulation process strictly using `.agents/agents.md` and `.agents/skills/`.

### Execution Sequence:

1. **Step 1: Context Loading & Architecture Design Loop**
   - Shift context and act as the **Robotics Systems Architect (@architect)**.
   - **CRITICAL:** First, deeply read `README.md` to understand the [CURRENT PHASE] of the macro project and all strict constraints.
   - Execute the `design_ros2_architecture.md` skill using the `<legacy_code_or_idea>`.
   - **Explicit Loop Gate (CRITICAL)**: 
     - Halt execution and wait for the user's explicit response.
     - IF the user provides feedback in chat or modifies `ros2_ws/docs/ROS2_Architecture_Spec.md`, re-activate **@architect**, apply the changes, and wait for approval again.
     - LOOP this step until the user explicitly types "Approved" or gives definitive approval. Do not proceed to Step 2 without this gate being passed.

2. **Step 2: Modern C++ Component Generation**
   - Shift context, act as the **ROS 2 C++ Engineer (@engineer)**.
   - Execute the `generate_ros2_packages.md` skill, completely adhering to the approved spec in `ros2_ws/docs/ROS2_Architecture_Spec.md`.

3. **Step 3: Code Audit, Data Integrity & Memory Safety**
   - Shift context, act as the **C++ QA & Build Engineer (@qa)**.
   - Execute the `audit_ros2_code.md` skill to scrutinize the generated C++ files and CMake configurations, automatically committing fixes to `ros2_ws/src/`.

4. **Step 4: Workspace Build & Simulation Launch**
   - Shift context, act as the **Deployment & Gazebo/Flatland Master (@devops)**.
   - Execute the `build_and_launch_ros2.md` skill to resolve dependencies, compile with `colcon build`, and generate the Gazebo/Flatland-ready `.launch.py` file.
   - Output the final compilation report and exact terminal commands to the user, and conclude the autonomous cycle.