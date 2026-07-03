# ROS 2 and Gazebo Simulation Package

This subdirectory contains the ROS 2 Humble packages and Gazebo simulation environments for the UR5e pick-and-place system. It defines the robot description (URDF/Xacro), control configurations, motion planning parameters, and launch orchestrators.

## Directory Structure

```
ros2_gazebo_project/
├── CMakeLists.txt                  # Build configuration
├── package.xml                     # Package manifest
├── build.sh                        # Workspace build script
├── source_code/
│   └── pick_and_place_node.py      # Main Python application
├── launch_files/
│   ├── pick_and_place.launch.py    # Main launch orchestrator
│   └── unity_bridge.launch.py      # Unity bridge launcher
├── robot_description/
│   ├── ur5e_with_gripper.urdf.xacro # UR5e URDF with pedestal and gripper
│   ├── ur_controllers_relaxed.yaml # Controller parameters
│   ├── ur.srdf.xacro               # SRDF source xacro
│   └── ur5e.srdf                   # Generated SRDF
├── gazebo_models/
│   ├── block/                      # Red block model description
│   ├── conveyor/                   # Conveyor belt static geometry
│   ├── table/                      # Placement table model
│   └── pick_and_place.world        # Physics world configuration
├── config/
│   ├── controllers.yaml            # Controller definitions
│   ├── kinematics.yaml             # KDL IK solver parameters
│   ├── ompl_planning.yaml          # OMPL planning parameters
│   ├── joint_limits.yaml           # Velocity and acceleration limits
│   ├── ur_servo.yaml               # Servo mode parameters
│   └── view_robot.rviz             # RViz configuration
├── commands_reference/
│   └── ALL_COMMANDS.md             # Compilation and runtime commands
├── viva_questions/
│   └── COMPLETE_VIVA_QA.md         # Technical Q&A document
└── documentation/
    └── [01-09]_*.md                # Technical explanation documents
```

## Compilation and Execution

To compile this package within your workspace:
```bash
cd ~/cont_pick_place
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

To launch the standalone simulation:
```bash
ros2 launch ur5_pick_and_place pick_and_place.launch.py
```

To launch with the Unity bridge active:
```bash
ros2 launch ur5_pick_and_place unity_bridge.launch.py
```
