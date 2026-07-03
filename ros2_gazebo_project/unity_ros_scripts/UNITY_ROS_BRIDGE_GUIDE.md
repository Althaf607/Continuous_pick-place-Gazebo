# Unity ↔ ROS 2 Bridge — Setup & Connection Guide

> How to run the live Unity visualization of the Gazebo pick-and-place simulation.

## Architecture

```
┌─────────────────────────┐    TCP Port 10000    ┌─────────────────────────┐
│     ROS 2 (Ubuntu)      │ ◄═══════════════════► │     Unity (Editor)      │
│                         │                       │                         │
│  Gazebo Simulation      │                       │  ROSConnectionManager   │
│  ├─ /joint_states       │ ──────────────────►   │  ├─ ROSJointSubscriber  │
│  ├─ /overhead_cam/*     │ ──────────────────►   │  ├─ ROSImageSubscriber  │
│  ├─ /gazebo/model_states│ ──────────────────►   │  ├─ ROSEntityPoller     │
│  └─ /gripper/switch     │ ◄──────────────────   │  └─ ROSGripperPublisher │
│                         │                       │                         │
│  ros_tcp_endpoint       │                       │  ROS-TCP-Connector      │
│  (TCP server :10000)    │                       │  (Unity package)        │
└─────────────────────────┘                       └─────────────────────────┘
```

---

## Step 1: ROS 2 Side — Build & Launch

```bash
# Terminal 1: Build everything
cd ~/cont_pick_place
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Launch Gazebo + MoveIt + ROS-TCP-Endpoint (all-in-one)
ros2 launch ur5_pick_and_place unity_bridge.launch.py
```

This starts the full simulation **plus** the `ros_tcp_endpoint` on port 10000.

---

## Step 2: Unity Side — Package Installation

The `manifest.json` has been updated with the required packages:

| Package | Git URL |
|---------|---------|
| **ROS-TCP-Connector** | `ROS-TCP-Connector.git?path=/com.unity.robotics.ros-tcp-connector#main` |
| **Robotics Visualizations** | `ROS-TCP-Connector.git?path=/com.unity.robotics.visualizations#main` |
| **URDF Importer** | `URDF-Importer.git?path=/com.unity.robotics.urdf-importer#main` |

When you open the Unity project, these will auto-download. If you already installed them via Package Manager, they're already there.

---

## Step 3: Unity Scene Setup

### 3a. Configure ROS Connection
1. In Unity menu: **Robotics → ROS Settings**
2. Set **ROS IP Address**: `127.0.0.1` (or your ROS machine IP)
3. Set **ROS Port**: `10000`
4. Protocol: **ROS2**

### 3b. Create the Manager GameObject
1. Create an empty GameObject: `ROS_Bridge_Manager`
2. Add these scripts as components:
   - `ROSConnectionManager` (manages overall connection)
   - `ROSJointStateSubscriber` (mirrors arm pose)
   - `ROSImageSubscriber` (shows camera feed)
   - `ROSEntityPoller` (tracks block positions)
   - `ROSEntityStateSubscriber` (applies block transforms)
   - `ROSGripperPublisher` (sends gripper commands)

### 3c. Wire Up References
In `ROSConnectionManager`:
- Set `rosIPAddress` = `127.0.0.1`
- Set `rosPort` = `10000`
- Drag `ROSJointStateSubscriber` component → `Joint Subscriber`
- Drag `ROSGripperPublisher` component → `Gripper Publisher`
- Drag `ROSImageSubscriber` component → `Image Subscriber`

In `ROSJointStateSubscriber`:
- Assign the 6 UR5e joint transforms in order

In `ROSEntityStateSubscriber`:
- Add entity mappings: `block_1`, `block_2`, `block_3`, `conveyor`, `table`
- Assign their Unity GameObjects

---

## Step 4: Import UR5e URDF into Unity

1. Copy the expanded URDF to the Unity project:
   ```bash
   cp ~/cont_pick_place/src/ur5_pick_and_place/urdf/ur5e_with_gripper.urdf.xacro /tmp/
   cd /tmp && xacro ur5e_with_gripper.urdf.xacro name:=ur ur_type:=ur5e sim_gazebo:=false > ur5e_unity.urdf
   ```
   
2. In Unity: **Assets → Import Robot from URDF**
3. Select the URDF file
4. The robot hierarchy will be created with all links and joints

---

## Step 5: Run!

1. **Terminal**: Launch `unity_bridge.launch.py`
2. **Unity**: Press Play
3. You should see:
   -  Green "● ROS Connected" indicator (top-right)
   -  Robot arm mirroring Gazebo joint states
   -  Camera feed overlay (bottom-right)
   -  Blocks moving in sync with Gazebo

---

## Troubleshooting

| Problem | Solution |
|---------|----------|
| "ROS Disconnected" in Unity | Check `ros_tcp_endpoint` is running: `ros2 node list \| grep tcp` |
| No joint movement | Check topic: `ros2 topic echo /joint_states` |
| No camera feed | Check: `ros2 topic hz /overhead_cam/image_annotated` |
| Coordinate mismatch | Ensure `convertCoordinates = true` in ROSEntityStateSubscriber |
| Firewall blocking | Allow port 10000: `sudo ufw allow 10000` |

---

## Data Flow Summary

```
Gazebo physics     → /joint_states          → ros_tcp_endpoint → Unity ROSJointStateSubscriber → UR5e arm pose
Gazebo camera      → /overhead_cam/image_*   → ros_tcp_endpoint → Unity ROSImageSubscriber     → camera overlay
Gazebo state       → /gazebo/model_states    → ros_tcp_endpoint → Unity ROSEntityPoller         → block positions
Unity gripper btn  → ROSGripperPublisher     → ros_tcp_endpoint → /gripper/switch               → Gazebo vacuum
```
