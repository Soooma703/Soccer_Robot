# ROS 2 Architecture Specification (Phase 1)

## Executive Summary
This document outlines the ROS 2 computational graph and message design for Phase 1 of the Hibikino-Musashi RoboCup MSL migration. Our primary goal is to safely dismantle the legacy monolithic `data.h` Blackboard pattern into a modern Pub/Sub architecture without altering the core algorithms (Math/Vision/Behavior). We employ a "Strict Wrapping" approach: encapsulating the legacy logic within ROS 2 nodes, and translating ROS 2 topics back into the legacy `Data` struct just-in-time for processing.

## 1. Node Graph
Following the architectural constraints, the monolithic software will be wrapped into three primary nodes:

*   **`/hardware_node` (Hardware Abstraction Layer)**
    *   **Role:** Interfaces with the physical hardware (or Flatland/Gazebo sim).
    *   **Publishes:** Odometry, IMU (Compass/Gyro), Battery, Hardware Status.
    *   **Subscribes:** Velocity Commands (`geometry_msgs/Twist`), Kicker/Dribbler Commands.
*   **`/vision_node` (Perception)**
    *   **Role:** Runs OpenCV, Condensation, and Kalman filter algorithms.
    *   **Publishes:** Ball Position, Obstacles, Field Lines, Goal Positions.
    *   **Subscribes:** Odometry/IMU (for self-localization adjustments), Image topics (if not reading directly from camera driver).
*   **`/behavior_node` (AI / Decision Making)**
    *   **Role:** Evaluates Potential Fields and executes game logic (Attacker, Roles, OffenceState).
    *   **Publishes:** Target Velocity (`geometry_msgs/Twist`), Teammate Intents (for multi-robot communication).
    *   **Subscribes:** Vision Outputs, Game State (Referee), Teammate Status, Odometry.

## 2. Interfaces & QoS Profiles
To adhere to the strict **2.2 Mbps bandwidth limit**, standard messages are used where appropriate to minimize serialization overhead, and QoS profiles are explicitly managed.

### Standard ROS 2 Topics
| Topic | Message Type | Publisher | Subscriber | QoS Profile | Justification |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/Twist` | `/behavior_node` | `/hardware_node` | Best Effort (Sensor Data) | Old commands are useless; avoid queue buildup. |
| `/odom` | `nav_msgs/Odometry` | `/hardware_node` | `/vision`, `/behavior` | Best Effort (Sensor Data) | High frequency, drop obsolete packets. |
| `/imu/data` | `sensor_msgs/Imu` | `/hardware_node` | `/vision`, `/behavior` | Best Effort (Sensor Data) | High frequency compass/gyro updates. |
| `/battery` | `sensor_msgs/BatteryState` | `/hardware_node` | `/behavior_node` | Reliable (Transient Local) | Changes slowly, must not be missed. |

### Custom ROS 2 Topics (Deconstructed from `data.h`)
We will create a custom package `musashi_interfaces` containing:

| Topic | Message Type | Publisher | Subscriber | QoS Profile | Details / Mapping from `data.h` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/vision/ball` | `musashi_interfaces/Object` | `/vision_node` | `/behavior_node` | Best Effort | Maps to `Data::ball`. Contains Position (x,y,z,conf), Velocity. |
| `/vision/obstacles` | `geometry_msgs/PoseArray` | `/vision_node` | `/behavior_node` | Best Effort | Maps to `Data::obstacles`. `PoseArray` for lightweight transmission. |
| `/vision/lines` | `sensor_msgs/LaserScan` | `/vision_node` | `/behavior_node` | Best Effort | Maps to `Data::lines[144]`. Can be represented efficiently as a LaserScan. |
| `/game_state` | `musashi_interfaces/GameState` | Coach/Ref | All Nodes | Reliable | Maps to `Data::action`, `state`, `role`, `half`, `color`. Needs to reach all nodes reliably. |
| `/team_comm` | `musashi_interfaces/Teammate` | `/behavior_node` | Other Robots | Reliable | Maps to `Data::teammates`. Shared via WiFi. Needs reliability but small size. |
| `/hw/actuators`| `musashi_interfaces/ActuatorCmd`| `/behavior_node` | `/hardware_node` | Reliable | Maps to `KICKER`, `VARIABLEKICKER`, `FINGERS`, `servo`. Needs reliable execution. |

## 3. TF2 Tree (Coordinate Frames)
To eliminate legacy custom coordinate calculations, we will adopt a standard ROS 2 `tf2` tree:

*   `map` (Global Field Frame: center of the field)
    *   `odom` (Odometry origin frame)
        *   `base_link` (Robot center frame: mapped to `Position` of the robot)
            *   `camera_link` (Vision sensor offset)
            *   `kicker_link` (Front of the robot)

The `/vision_node` will broadcast the `map` -> `odom` transform (localization).
The `/hardware_node` will broadcast the `odom` -> `base_link` transform.

## 4. Parameters (Dynamic Reconfigure)
Legacy hardcoded variables from `data.h` will be converted to ROS 2 Parameters, loadable via `.yaml`:
*   `robot_id` (e.g., ID_GOALIE = 1, ID_PLAYER2 = 2)
*   `team_color` (0: CYAN, 1: MAGENTA)
*   `debug_mode` (0: RELEASE, 1: DEBUG)
*   Frequency parameters (converted from `loopTime`, `looptime_behavior_main`, etc. to standard timer periods in milliseconds)

---
> [!IMPORTANT]
> **Approval Required**
> As the Robotics Systems Architect, I have paused execution. Please review the above architecture specification. Once you approve, I will transition to the **ROS 2 C++ Engineer (@engineer)** to begin generating the code in the `ros2_ws/` directory.
