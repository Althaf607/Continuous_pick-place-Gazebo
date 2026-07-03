# Key Concepts — Technical Terms You Must Know

## 1. ROS 2 Concepts

| Term | Definition |
|------|-----------|
| **Node** | An independent process in ROS 2 (e.g., `pick_and_place_node`) |
| **Topic** | Named bus for pub/sub messages (e.g., `/joint_states`) |
| **Service** | Synchronous request/response (e.g., `/compute_ik`) |
| **Action** | Async goal with feedback + result (e.g., `move_action`) |
| **Publisher** | Sends messages to a topic |
| **Subscriber** | Receives messages from a topic |
| **ActionClient** | Sends goals to an action server |
| **rclpy** | ROS 2 Python client library |
| **DDS** | Data Distribution Service — underlying middleware |

## 2. Robot Concepts

| Term | Definition |
|------|-----------|
| **DOF (Degrees of Freedom)** | Number of independent joint axes — UR5e has 6 |
| **URDF** | XML file describing robot geometry, joints, links |
| **SRDF** | Semantic description — move groups, collision pairs |
| **Xacro** | XML macro language for parameterized URDF |
| **Forward Kinematics (FK)** | Joint angles → end-effector position |
| **Inverse Kinematics (IK)** | End-effector position → joint angles |
| **End Effector** | Tool at the robot's wrist (our vacuum gripper) |
| **Joint Space** | Space of all possible joint angle combinations |
| **Cartesian Space** | 3D XYZ position + orientation space |
| **base_link** | Reference frame at the robot's base |
| **tool0** | Frame at the robot's tool flange |

## 3. Motion Planning Concepts

| Term | Definition |
|------|-----------|
| **MoveIt 2** | Motion planning framework for ROS 2 |
| **OMPL** | Open Motion Planning Library (used by MoveIt) |
| **RRTConnect** | Bi-directional Rapidly-exploring Random Tree planner |
| **Planning Scene** | World model with obstacles for collision checking |
| **Trajectory** | Sequence of joint positions over time |
| **Joint Trajectory Controller** | Executes planned trajectories on real/sim joints |
| **Collision Checking** | Verifying robot doesn't hit obstacles or itself |
| **Self-Collision** | Robot hitting its own body parts |

## 4. Simulation Concepts

| Term | Definition |
|------|-----------|
| **Gazebo** | Physics simulator for robotics |
| **SDF** | Simulation Description Format (models, worlds) |
| **ros2_control** | Hardware abstraction layer for controllers |
| **gazebo_ros2_control** | Plugin bridging ros2_control to Gazebo physics |
| **Entity** | Any object in Gazebo (robot, table, block) |
| **Static Model** | Model that doesn't move under physics (e.g., conveyor) |
| **Dynamic Model** | Model affected by physics (e.g., blocks) |

## 5. Computer Vision Concepts

| Term | Definition |
|------|-----------|
| **HSV** | Hue-Saturation-Value color space (better for color detection than RGB) |
| **Color Mask** | Binary image: white where color matches, black elsewhere |
| **Contour** | Boundary of a detected region |
| **Image Moments** | Statistical properties of a shape (used for centroid) |
| **Centroid** | Center point of a detected blob |
| **Pinhole Camera Model** | Mathematical model relating 3D world → 2D image |
| **Focal Length (fx, fy)** | Camera parameter relating pixel size to angles |
| **Morphological Operations** | Open/close — removes noise from binary images |
| **cv_bridge** | ROS ↔ OpenCV image converter |

## 6. Physics Simulation Concepts

| Term | Definition |
|------|-----------|
| **ODE** | Open Dynamics Engine — Gazebo's physics solver |
| **Inertia Tensor** | 3×3 matrix describing mass distribution |
| **Friction (mu)** | Coefficient of friction between surfaces |
| **Real-time Factor** | Ratio of sim time to wall time (1.0 = real-time) |
| **Step Size** | Physics simulation time step (0.001s = 1ms) |
