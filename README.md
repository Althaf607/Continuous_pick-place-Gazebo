# Vision-Guided Robotic Pick-and-Place System with Real-Time Digital Twin Integration

This repository contains the implementation of an autonomous, vision-guided sorting system utilizing a UR5e robotic manipulator. The system is deployed in a physics-based simulation environment (Gazebo Classic) and synchronized with a real-time digital twin visualization inside the Unity game engine. 

The software stack integrates ROS 2 Humble, MoveIt 2 for motion planning, OpenCV for camera-based object detection, and a TCP-based communication bridge for Unity synchronization.

---

## 1. System Architecture

The project consists of three main components:
1. **Physical Simulation (Gazebo Classic 11):** Simulates the UR5e robot with a customized vacuum gripper, an overhead RGB camera, a conveyor belt, and a sorting table. Physics calculations are driven by the Open Dynamics Engine (ODE).
2. **Control & Decision Node (ROS 2 Humble / MoveIt 2):** Coordinates the sorting loop. It processes camera frames using OpenCV, calculates joint trajectories via MoveIt 2, and commands joint states through `ros2_control`.
3. **Digital Twin (Unity 2022.3 LTS):** Receives state telemetry (joint states, object positions, camera feed, and gripper status) over a TCP link to provide a high-fidelity 3D visualization.

```
+-----------------------------------------------------------------------+
|                           Gazebo Simulation                           |
|  - UR5e Arm & Pedestal       - Vacuum Gripper Plugin                  |
|  - Camera Node               - Physics World (ODE)                    |
+-------------------+-----------------------------------+---------------+
                    | (Image / Joint States)            ^ (State Commands)
                    v                                   |
+-------------------+-----------------------------------+---------------+
|                             ROS 2 Nodes                               |
|  - pick_and_place_node.py (OpenCV Centroid, Decision Logic)           |
|  - MoveIt 2 / OMPL (RRTConnect Planning)                              |
|  - ros2_control (Joint Trajectory Controller)                         |
+-------------------+---------------------------------------------------+
                    | (TCP Telemetry on Port 10000)
                    v
+-------------------+---------------------------------------------------+
|                        Unity Digital Twin                             |
|  - ROS-TCP-Connector        - C# Robot Controllers                    |
|  - Scene Visualization      - Coordinate Transformation (RH <=> LH)   |
+-----------------------------------------------------------------------+
```

---

## 2. Directory Structure

```
cont_pick_place/
├── README.md                           # Main project documentation
├── ros2_gazebo_project/                # ROS 2 & Gazebo files and workspace references
│   ├── CMakeLists.txt                  # Build configuration
│   ├── package.xml                     # Package manifest
│   ├── build.sh                        # Workspace build script
│   ├── source_code/
│   │   └── pick_and_place_node.py      # Control node (vision, IK, gripper, logic)
│   ├── launch_files/
│   │   ├── pick_and_place.launch.py    # Main launch sequence
│   │   └── unity_bridge.launch.py      # TCP bridge launch configuration
│   ├── robot_description/
│   │   ├── ur5e_with_gripper.urdf.xacro # Robot description file
│   │   ├── ur.srdf.xacro               # MoveIt semantic description
│   │   └── ur_controllers_relaxed.yaml  # Control configuration
│   ├── config/
│   │   ├── ompl_planning.yaml          # Path planner configuration
│   │   └── kinematics.yaml             # KDL IK solver configuration
│   ├── gazebo_models/                  # Models (blocks, table, conveyor)
│   └── unity_ros_scripts/              # Reference C# scripts for ROS-Unity bridge
├── unity_project/                      # Standalone Unity Project files
│   ├── Assets/                         # C# scripts, scenes, and prefabs
│   └── SETUP_GUIDE.md                  # Unity environment configuration guide
└── viva_preparation/                   # Technical guides and viva reference Q&A
```

---

## 3. Technical Implementation Details

### 3.1. Joint Coordinate Normalization (IK Branch-Jumping Solution)
The MoveIt 2 KDL inverse kinematics solver operates without constraint on the physical joint bounds of the UR5e, which permits multiple revolutions. Raw solutions returned from the `/compute_ik` service often jump configuration branches (e.g., swapping from $+3\pi/2$ to $-\pi/2$), causing trajectory planning failures in the OMPL RRTConnect planner.

To resolve this, the control node applies a wrapping function to the calculated joint angles:

$$\theta_{\text{normalized}} = \theta_{\text{current}} + \text{wrap\_to\_pi}(\theta_{\text{raw}} - \theta_{\text{current}})$$

This maps the target configuration to the minimum angular displacement relative to the current joint state, ensuring smooth movements and eliminating OMPL planning timeouts.

### 3.2. Coordinate Frame Transformation & Computer Vision
The overhead camera publishes a 640x480 RGB image at 30 Hz. Red blocks are identified via HSV color-space thresholding (using two masks to capture the wrapping of red hues at $0^\circ$ and $180^\circ$). Centroids are calculated from spatial moments ($m_{10}, m_{01}, m_{00}$):

$$x_c = \frac{m_{10}}{m_{00}}, \quad y_c = \frac{m_{01}}{m_{00}}$$

The pixel coordinates $(x_c, y_c)$ are mapped to the robot base frame using the pinhole camera projection equations. Given a camera height $h_c = 1.5\text{ m}$, conveyor surface height $h_b = 0.75\text{ m}$, and focal length $f$:

$$X_{\text{world}} = X_{\text{cam}} + d \cdot \frac{y_0 - y_c}{f}, \quad Y_{\text{world}} = Y_{\text{cam}} - d \cdot \frac{x_c - x_0}{f}$$

where $d = h_c - h_b = 0.75\text{ m}$.

### 3.3. Physics and Gripper Telemetry
In Gazebo Classic, fixed joints between the robot flange and the custom gripper link are simplified during XML parsing, which removes the vacuum link from the physics tree. To prevent this, the connection is configured as a revolute joint with coincident limits (lower/upper bound $= 0$).

To prevent drift or slip in the physics simulation during rapid trajectories, a tracking timer queries the exact world pose of the gripper link at 50 Hz and maintains the gripped block position via the `SetEntityState` service:

$$Z_{\text{block}} = Z_{\text{gripper\_link}} - 0.12\text{ m}$$

On release, the block is placed at its sorting destination and the gripper switch service is deactivated.

### 3.4. Unity Coordinate Systems
Gazebo operates in a right-handed system (X-forward, Y-left, Z-up), whereas Unity uses a left-handed coordinate system (X-right, Y-up, Z-forward). The ROS-Unity bridge translates coordinates and rotation quaternions:

$$X_{\text{Unity}} = -Y_{\text{ROS}}, \quad Y_{\text{Unity}} = Z_{\text{ROS}}, \quad Z_{\text{Unity}} = X_{\text{ROS}}$$

---

## 4. Setup and Installation

### 4.1. Prerequisites
- **Operating System:** Ubuntu 22.04 LTS
- **Middleware:** ROS 2 Humble Hawksbill (Desktop-Full installation recommended)
- **Dependencies:** MoveIt 2, `ros2_control`, `ros2_controllers`, `gazebo_ros2_control`
- **Visualization:** Unity Editor 2022.3 LTS

### 4.2. Compiling the ROS 2 Workspace
Clone this repository to your workspace source directory, then build:
```bash
cd ~/cont_pick_place
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 5. Running the Simulation

### 5.1. Starting the Gazebo Simulation
Launch the physics environment and MoveIt planners:
```bash
ros2 launch ur5_pick_and_place pick_and_place.launch.py
```
This handles the spawn sequence, launches the joint controllers, initializes the MoveIt motion group, and spawns the sorting blocks.

### 5.2. Establishing the Unity Bridge
To run the simulation with the Unity digital twin:
1. Launch the TCP endpoint node:
   ```bash
   ros2 launch ur5_pick_and_place unity_bridge.launch.py
   ```
2. Open the Unity project in `unity_project/` using Unity Hub.
3. Open the main scene and press **Play**.
