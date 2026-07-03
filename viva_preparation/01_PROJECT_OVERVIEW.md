# Project Overview — UR5e Vision-Based Continuous Pick & Place

## 1. What is this project?

A **ROS 2 Humble** simulation of a **UR5e 6-DOF industrial manipulator** equipped with a **vacuum gripper** and an **overhead RGB camera**. The robot picks red blocks arriving on a **conveyor belt**, identifies them with **computer vision (OpenCV)**, and places them onto a **side table** — all running continuously in a loop inside **Gazebo Classic** physics simulator.

## 2. One-Line Summary (Elevator Pitch)

> "A vision-guided UR5e robotic arm autonomously picks colour-detected objects from a moving conveyor and sorts them onto a table, using ROS 2, MoveIt 2, OpenCV, and Gazebo simulation."

## 3. Technology Stack

| Layer | Technology | Role |
|-------|-----------|------|
| **Middleware** | ROS 2 Humble | Communication, services, actions |
| **Robot Description** | URDF + Xacro | Define robot geometry, joints, links |
| **Motion Planning** | MoveIt 2 + OMPL (RRTConnect) | Collision-free path planning |
| **Kinematics** | KDL (Kinematics & Dynamics Library) | Inverse Kinematics solver |
| **Simulation** | Gazebo Classic 11 | Physics, rendering, sensor simulation |
| **Control** | ros2_control + gazebo_ros2_control | Joint trajectory execution |
| **Vision** | OpenCV + cv_bridge | Red-block detection in HSV space |
| **Language** | Python 3 | All application logic |
| **Build** | ament_cmake | ROS 2 build system |

## 4. System Architecture Diagram

```
┌─────────────────────────────────────────────────────────────┐
│                     GAZEBO SIMULATOR                        │
│  ┌──────────┐  ┌──────────┐  ┌────────┐  ┌─────────────┐  │
│  │  UR5e    │  │ Conveyor │  │ Table  │  │ 3× Red      │  │
│  │ + Vacuum │  │ Belt     │  │        │  │ Blocks      │  │
│  │ + Camera │  │ (static) │  │(static)│  │ (dynamic)   │  │
│  └────┬─────┘  └──────────┘  └────────┘  └─────────────┘  │
│       │                                                     │
│  gazebo_ros2_control        gazebo_ros_state                │
│  gazebo_ros_vacuum_gripper  gazebo_ros_camera               │
└───┬───────────────────────────┬─────────────────────────────┘
    │                           │
    │ /joint_states             │ /overhead_cam/image_raw
    │ /joint_trajectory_        │ /gazebo/set_entity_state
    │   controller/...          │ /gazebo/get_entity_state
    │                           │ /gripper/switch
    ▼                           ▼
┌───────────────────────────────────────────────────────┐
│               ROS 2 MIDDLEWARE (DDS)                  │
└───┬──────────────┬──────────────────┬─────────────────┘
    │              │                  │
    ▼              ▼                  ▼
┌────────┐  ┌───────────┐  ┌───────────────────────┐
│ RSP    │  │ MoveIt 2  │  │ pick_and_place_node   │
│(robot  │  │ move_group │  │ (YOUR Python code)    │
│ state  │  │  server    │  │ - Vision pipeline     │
│ pub)   │  │ - OMPL     │  │ - Conveyor animation  │
│        │  │ - IK/FK    │  │ - Pick/Place logic    │
│        │  │ - Collision│  │ - Gripper control     │
└────────┘  └───────────┘  └───────────────────────┘
```

## 5. What Happens When You Launch?

The launch file (`pick_and_place.launch.py`) orchestrates everything in this **event-driven sequence**:

```
1. Gazebo starts (loads world with physics settings)
       ↓  (3 seconds delay)
2. spawn_entity spawns UR5e robot into Gazebo
       ↓  (OnProcessExit event)
3. Joint State Broadcaster controller starts
       ↓  (OnProcessExit event)
4. Joint Trajectory Controller starts
       ↓  (OnProcessExit event)
5. Spawn Table + Spawn Conveyor + MoveIt 2 + RViz
       ↓  (OnProcessExit of conveyor → 2s delay)
6. Spawn 3 red blocks on conveyor
       ↓  (OnProcessExit of table → 10s delay)
7. pick_and_place_node.py starts
```

## 6. The Pick & Place Cycle (What the Robot Actually Does)

```
FOR EACH CYCLE (repeats forever):
    FOR EACH BLOCK (block_1, block_2, block_3):
        1. CONVEYOR MOVE  → Animate block from spawn X to pickup X=0.0
        2. VISION DETECT  → Camera detects red blob, converts pixel→world coords
        3. APPROACH        → Move gripper above block (Z=0.50 in base_link)
        4. LOWER           → Move gripper down to block top (Z=0.42)
        5. GRIP            → Activate vacuum, start tracking block to gripper
        6. LIFT            → Move gripper up with block attached
        7. HOME            → Return to home position
        8. APPROACH TABLE  → Move above table placement position
        9. LOWER TO TABLE  → Lower block onto table surface
       10. RELEASE         → Deactivate vacuum, teleport block to exact position
       11. RETREAT         → Move up from table
       12. HOME            → Return to home position
    
    RESET ALL BLOCKS → Teleport blocks back to conveyor spawn positions
```

## 7. Key Numbers to Remember

| Parameter | Value | What it means |
|-----------|-------|---------------|
| Robot base_link height | 0.5m (world) | Robot sits on a 0.5m pedestal |
| Conveyor surface | 0.75m (world) | Belt is at this height |
| Block size | 4×4×4 cm | Small red cube |
| Block mass | 50g | Very light (vacuum gripper) |
| Pedestal mass | 1000 kg | Extremely heavy to prevent vibration |
| Conveyor speed | 0.12 m/s | Programmatic animation speed |
| Conveyor step rate | 40ms intervals | Smooth animation via state service |
| Camera resolution | 640×480 | Overhead RGB camera |
| Camera HFOV | 60° (1.047 rad) | Field of view |
| Camera height | 1.5m (world) | Looking straight down at conveyor |
| MoveIt velocity scaling | 5% (0.05) | Very slow, safe movements |
| IK solver | KDL | With angle normalization |
| Path planner | RRTConnect | Rapidly-exploring Random Trees |
