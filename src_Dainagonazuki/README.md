# [AI System Context] Project "Hibikino-Musashi" (RoboCup MSL Framework)

<purpose>
This document provides the core architectural context of "Hibikino-Musashi", an autonomous mobile robot software framework developed for the RoboCup Middle Size League (MSL). 
When acting as a coding assistant, you MUST strictly adhere to this architecture and the defined migration strategy (ROS 2 Wrapping Approach) when generating code, proposing refactors, or analyzing the system.
</purpose>

<architecture>
## 1. Core Design: Pub/Sub & TF2 (Migrating from Blackboard Pattern)
The current legacy system operates in a multi-threaded environment communicating exclusively through a massive shared structure (`src/data/data.h`). The goal is to safely dismantle this into a modern ROS 2 Pub/Sub architecture.
- **Input:** Hardware (sensors) and Vision (cameras) publish current states to specific ROS 2 topics.
- **Processing:** Behavior (AI) subscribes to these topics, computes decisions, and publishes target commands (e.g., `geometry_msgs/Twist`).
- **Output:** Hardware subscribes to command topics and controls the physical actuators.

## 2. Hardware Abstraction Layer (HAL)
The AI (Behavior) layer must remain completely agnostic to the hardware or simulator. The AI calculates pure velocity vectors and strategic intentions, while the HAL translates them for legacy Serial/Ethernet or ROS 2 Simulator (e.g., Flatland/Gazebo).
</architecture>

<migration_strategy>
## Target: ROS 2 Humble (Ubuntu 22.04)
The absolute rule for this migration is the **"Phased ROS 2 Wrapping Approach"**. Do NOT rewrite the core C++ algorithms from scratch. 

**[COMPLETED] Phase 1: ROS 2 Message Generation & Strict Wrapping**
- Legacy `data.h` successfully migrated to Pub/Sub architecture. Base nodes (`hardware`, `vision`, `behavior`) successfully built.

**[CURRENT PHASE] Phase 2: 2D Simulation Integration (Flatland)**
- **Goal:** Integrate the wrapped nodes with the Flatland 2D simulator to test robot movement and behavior logic for 1 robot.
- **Tasks:**
  1. Create Flatland model files (`.yaml`) for the RoboCup MSL field and the omni-wheel robot.
  2. Map the existing `/cmd_vel` and `/odom` topics seamlessly to Flatland.
  3. Create a unified Launch file to start Flatland, spawn the robot, and launch the player nodes.
- **Rules:** The core logic nodes (`behavior`, `vision`) must remain completely unaware that they are running in a simulator. Adhere strictly to the "Sim-to-Real" principle.
</migration_strategy>

<strict_rules>
As an AI assistant, you MUST follow these constraints:
1. **Never touch the math:** Do not propose refactoring or optimizing the MATLAB-generated code (`finger` module), Vision algorithms (Condensation, Kalman), or the geometric algorithms (Potential Fields in `behavior`). These are perfected "secret sauces".
2. **Remove Windows Dependencies:** Automatically propose ROS 2 / Linux-compatible equivalents (e.g., `rclcpp::Rate` instead of `Sleep`) when Windows APIs are encountered.
3. **Keep it Decoupled & Bandwidth Conscious:** Maintain strict Pub/Sub philosophy. Always consider topic sizes and QoS profiles (Reliability vs. Best Effort) due to the strict 2.2 Mbps tournament network limit.
4. **Coordinate Frames (TF2):** Implement and manage a standard ROS 2 `tf2` tree (`map` -> `odom` -> `base_link`) to replace legacy custom coordinate calculations.
</strict_rules>