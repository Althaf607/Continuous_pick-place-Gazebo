# All ROS 2 Commands Reference — UR5e Pick & Place

> Every command used in the project, grouped by category.

---

## 1. BUILD & SETUP

```bash
# Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# Build the project
cd ~/cont_pick_place
colcon build --symlink-install

# Build only our package (faster)
colcon build --packages-select ur5_pick_and_place --symlink-install

# Source the workspace overlay
source ~/cont_pick_place/install/setup.bash

# Quick build (uses build.sh)
bash ~/cont_pick_place/build.sh

# Make Python script executable
chmod +x src/ur5_pick_and_place/scripts/pick_and_place_node.py
```

---

## 2. LAUNCH COMMANDS

```bash
# Launch the full pick-and-place system (Gazebo + MoveIt + everything)
ros2 launch ur5_pick_and_place pick_and_place.launch.py

# Launch with Unity bridge (adds ROS-TCP-Endpoint)
ros2 launch ur5_pick_and_place unity_bridge.launch.py

# Launch with custom Unity bridge settings
ros2 launch ur5_pick_and_place unity_bridge.launch.py tcp_ip:=192.168.1.100 tcp_port:=10000
```

---

## 3. NODE INSPECTION

```bash
# List all running nodes
ros2 node list

# Expected output:
# /gazebo
# /robot_state_publisher
# /move_group
# /rviz2_moveit
# /pick_and_place_node
# /controller_manager
# /joint_state_broadcaster
# /joint_trajectory_controller

# Get info about a specific node
ros2 node info /pick_and_place_node

# List node parameters
ros2 param list /pick_and_place_node
```

---

## 4. TOPIC COMMANDS

```bash
# List all active topics
ros2 topic list

# List with message types
ros2 topic list -t

# Key topics:
# /joint_states                    (sensor_msgs/msg/JointState)
# /overhead_cam/image_raw          (sensor_msgs/msg/Image)
# /overhead_cam/image_annotated    (sensor_msgs/msg/Image)
# /overhead_cam/camera_info        (sensor_msgs/msg/CameraInfo)
# /tf                              (tf2_msgs/msg/TFMessage)
# /tf_static                       (tf2_msgs/msg/TFMessage)
# /robot_description               (std_msgs/msg/String)
# /planning_scene                  (moveit_msgs/msg/PlanningScene)

# Monitor joint states live
ros2 topic echo /joint_states

# Monitor joint states (compact — no position arrays)
ros2 topic echo /joint_states --no-arr

# Check topic publishing rate
ros2 topic hz /joint_states
ros2 topic hz /overhead_cam/image_raw

# Check topic bandwidth
ros2 topic bw /overhead_cam/image_raw

# Get topic info
ros2 topic info /joint_states

# Publish to a topic (testing)
ros2 topic pub --once /gripper/switch std_srvs/srv/SetBool "{data: true}"
```

---

## 5. SERVICE COMMANDS

```bash
# List all available services
ros2 service list

# Key services:
# /compute_ik                        (moveit_msgs/srv/GetPositionIK)
# /gazebo/set_entity_state           (gazebo_msgs/srv/SetEntityState)
# /gazebo/get_entity_state           (gazebo_msgs/srv/GetEntityState)
# /gazebo/spawn_entity               (gazebo_msgs/srv/SpawnEntity)
# /gazebo/delete_entity              (gazebo_msgs/srv/DeleteEntity)
# /gripper/switch                    (std_srvs/srv/SetBool)

# Check service type
ros2 service type /compute_ik

# Call a service manually (turn gripper ON)
ros2 service call /gripper/switch std_srvs/srv/SetBool "{data: true}"

# Call a service manually (turn gripper OFF)
ros2 service call /gripper/switch std_srvs/srv/SetBool "{data: false}"

# Get entity state (check block position)
ros2 service call /gazebo/get_entity_state gazebo_msgs/srv/GetEntityState "{name: 'block_1', reference_frame: 'world'}"

# Teleport a block
ros2 service call /gazebo/set_entity_state gazebo_msgs/srv/SetEntityState "{state: {name: 'block_1', pose: {position: {x: 0.0, y: 0.5, z: 0.79}}, reference_frame: 'world'}}"
```

---

## 6. ACTION COMMANDS

```bash
# List all actions
ros2 action list

# Key actions:
# /move_action    (moveit_msgs/action/MoveGroup)

# Get action info
ros2 action info /move_action

# Check action server status
ros2 action list -t
```

---

## 7. CONTROLLER COMMANDS

```bash
# List all controllers
ros2 control list_controllers

# Expected output:
# joint_state_broadcaster    [active]   joint_state_broadcaster/JointStateBroadcaster
# joint_trajectory_controller [active]  joint_trajectory_controller/JointTrajectoryController

# List hardware interfaces
ros2 control list_hardware_interfaces

# Load a controller (if not loaded)
ros2 control load_controller joint_state_broadcaster

# Activate a controller
ros2 control set_controller_state joint_trajectory_controller active
```

---

## 8. TF (TRANSFORM) COMMANDS

```bash
# Show all frames as a tree
ros2 run tf2_tools view_frames

# Look up a specific transform
ros2 run tf2_ros tf2_echo base_link tool0

# Look up gripper position in world
ros2 run tf2_ros tf2_echo world vacuum_gripper_link

# Monitor transform rate
ros2 run tf2_ros tf2_monitor
```

---

## 9. ROS BAG COMMANDS

```bash
# Bags are auto-recorded when you launch (saved to ~/rosbags/)

# Record manually (all topics)
ros2 bag record -a -o ~/rosbags/manual_recording

# Record specific topics only
ros2 bag record -o ~/rosbags/joints_only /joint_states /tf

# Play back a recording
ros2 bag play ~/rosbags/20260701_123456_pick_and_place

# Play at half speed
ros2 bag play ~/rosbags/20260701_123456_pick_and_place --rate 0.5

# Show bag info (size, duration, topics)
ros2 bag info ~/rosbags/20260701_123456_pick_and_place

# List topics in a bag
ros2 bag info ~/rosbags/20260701_123456_pick_and_place | grep "Topic"
```

---

## 10. GAZEBO COMMANDS

```bash
# List all models in the scene
ros2 service call /gazebo/get_world_properties gazebo_msgs/srv/GetWorldProperties

# Pause the simulation
ros2 service call /gazebo/pause_physics std_srvs/srv/Empty

# Resume the simulation
ros2 service call /gazebo/unpause_physics std_srvs/srv/Empty

# Reset the simulation
ros2 service call /gazebo/reset_simulation std_srvs/srv/Empty

# Spawn a model from file
ros2 run gazebo_ros spawn_entity.py -entity block_new -file ~/cont_pick_place/src/ur5_pick_and_place/models/block/model.sdf -x 0.2 -y 0.5 -z 0.79

# Delete a model
ros2 service call /gazebo/delete_entity gazebo_msgs/srv/DeleteEntity "{name: 'block_1'}"
```

---

## 11. MOVEIT COMMANDS

```bash
# Check if MoveIt is running
ros2 node info /move_group

# View planning scene
ros2 topic echo /planning_scene --once

# View planned paths
ros2 topic echo /display_planned_path
```

---

## 12. DEBUGGING COMMANDS

```bash
# Check ROS 2 environment
printenv | grep ROS

# Check which packages are installed
ros2 pkg list | grep ur

# Find a package path
ros2 pkg prefix ur5_pick_and_place

# Check URDF parsing
xacro src/ur5_pick_and_place/urdf/ur5e_with_gripper.urdf.xacro name:=ur ur_type:=ur5e sim_gazebo:=true simulation_controllers:=/tmp/ur_controllers_relaxed.yaml

# View running processes (find Gazebo, MoveIt, etc.)
ps aux | grep -E "gazebo|moveit|pick_and_place"

# Check ROS 2 daemon
ros2 daemon status

# Kill all ROS nodes (nuclear option)
killall -9 gzserver gzclient

# Clean build artifacts
cd ~/cont_pick_place && rm -rf build/ install/ log/
```

---

## 13. RVIZ COMMANDS

```bash
# Launch RViz with config
rviz2 -d ~/cont_pick_place/src/ur5_pick_and_place/rviz/view_robot.rviz

# Launch RViz standalone
rviz2
```

---

## 14. CAMERA / VISION COMMANDS

```bash
# View camera image in rqt
ros2 run rqt_image_view rqt_image_view

# View annotated vision output
ros2 run rqt_image_view rqt_image_view /overhead_cam/image_annotated

# Check camera info
ros2 topic echo /overhead_cam/camera_info --once

# Check camera publishing rate
ros2 topic hz /overhead_cam/image_raw
```

---

## 15. SYSTEM / ENVIRONMENT

```bash
# Check ROS 2 version
ros2 --version

# Check Gazebo version
gazebo --version

# Check Python version
python3 --version

# Check OpenCV version
python3 -c "import cv2; print(cv2.__version__)"

# Check workspace packages
colcon list --packages-select ur5_pick_and_place

# Check dependencies
rosdep check --from-paths src --ignore-src
```
