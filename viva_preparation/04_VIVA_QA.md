# Viva Q&A — Predicted Questions and Answers

---

## Q1: How does the conveyor work? Is the movement random?

**A:** The conveyor is NOT random. The conveyor model in Gazebo is a **static box** — it has no motor or physics-driven belt. I control block movement **programmatically** using Gazebo's `/gazebo/set_entity_state` service. My Python code uses **linear interpolation** to move each block from its spawn position to the pickup zone at a constant speed of 0.12 m/s, updating every 40ms. The movement is **deterministic and sequential** — the robot arm waits for the conveyor to finish delivering the block before it starts its pick motion.

---

## Q2: Is the UR5 movement coordinated with the conveyor?

**A:** Yes, they are **sequentially coordinated**. The sequence is:
1. Conveyor moves block to pickup zone (robot waits)
2. Vision system confirms block has arrived
3. Only then does the robot start moving to pick

The robot never moves simultaneously with the conveyor. This is a **sequential, event-driven pipeline** — not parallel or asynchronous.

---

## Q3: Show me where the conveyor code is in Python

**A:** In `pick_and_place_node.py`, the method `_conveyor_move()` at **line 304**:
- Lines 305-312: Calculate speed, step count, and timing
- Lines 315-331: Loop that linearly interpolates X position and calls `SetEntityState` service
- `speed = 0.12` m/s, `dt = 0.04` seconds between steps
- The block moves along constant Y=0.5, Z=0.79

---

## Q4: How does the vision system detect the block?

**A:** I use **OpenCV** with **HSV color space** detection:
1. Convert camera image BGR → HSV
2. Apply TWO red color masks (H=0-10 and H=170-180) because red wraps around in HSV
3. Morphological open/close to remove noise
4. Find contours, filter by minimum area (100 px²)
5. Calculate centroid using image moments (`M['m10']/M['m00']`, `M['m01']/M['m00']`)
6. Convert pixel coordinates → world coordinates using **pinhole camera model**

---

## Q5: How do you convert pixel coordinates to robot coordinates?

**A:** Using the **pinhole camera model**:
- Camera is at (0, 0.5, 1.5) looking straight down at conveyor (0.75m surface)
- Distance d = 1.5 - 0.75 = 0.75m
- Focal length fx = (width/2) / tan(HFOV/2) = 320 / tan(30°) = 554.26 pixels
- Normalized coords: `x_cam = (px - 320) / 554.26`
- World coords: `world_x = 0 + 0.75 × y_cam`, `world_y = 0.5 - 0.75 × x_cam`
- Base_link coords: subtract robot base position (at origin)

---

## Q6: What is MoveIt 2 and why do you use it?

**A:** MoveIt 2 is a **motion planning framework** for ROS 2. I use it because:
- It provides **collision-free path planning** using OMPL (RRTConnect algorithm)
- It computes **inverse kinematics** (convert XYZ position → joint angles)
- It handles **trajectory execution** through ros2_control
- It manages the **planning scene** (knows about obstacles)

Without MoveIt, I would have to manually solve IK and plan collision-free paths — extremely complex.

---

## Q7: What is inverse kinematics (IK)?

**A:** IK converts a **desired end-effector position (X, Y, Z)** into the **6 joint angles** needed to reach that position. For the UR5e with 6 joints, there are usually **multiple valid solutions** (different arm configurations). I use the **KDL solver** (Kinematics and Dynamics Library) through MoveIt's `/compute_ik` service. I seed the solver with the current joint state so it returns the **nearest solution**.

---

## Q8: What is IK normalization and why is it critical?

**A:** UR5e joints can rotate ±360°. The IK solver might return 4.71 rad when the current position is -1.57 rad — these are the **same physical position** but different numerical values. Without normalization, MoveIt would plan a full 360° rotation to reach the "same" position.

My `_normalize_angle()` function wraps the IK solution to within [-π, π] of the current joint value, preventing **branch-jumping** and **OMPL timeouts**.

---

## Q9: What is the vacuum gripper and how does it work?

**A:** The vacuum gripper is defined in the URDF using the `gazebo_ros_vacuum_gripper` plugin. It:
- Is activated/deactivated via the `/gripper/switch` service (True/False)
- Has a max pickup distance of 0.15m
- In simulation, I additionally run a **50 Hz tracking timer** that reads the gripper link position and teleports the held block to match it, ensuring the block stays "attached" during movement.

---

## Q10: What is the URDF and what does it define?

**A:** URDF (Unified Robot Description Format) is an XML file that describes:
- **Links**: Physical bodies (base, pedestal, arm segments, gripper, camera)
- **Joints**: Connections between links (fixed, revolute)
- **Inertial properties**: Mass, inertia tensors
- **Visual/Collision geometry**: What the robot looks like and its collision shape
- **Gazebo plugins**: ros2_control, vacuum gripper, camera sensor

My URDF adds to the standard UR5e description:
- A 1000kg pedestal (prevents vibration)
- A vacuum gripper on the wrist
- An overhead camera fixed to the world

---

## Q11: What is ROS 2 and what version do you use?

**A:** ROS 2 (Robot Operating System 2) is middleware for robotics. I use **ROS 2 Humble** (LTS release). Key concepts:
- **Nodes**: Independent processes (my pick_and_place_node, MoveIt, Gazebo)
- **Topics**: Publish/subscribe messaging (e.g., /joint_states, /overhead_cam/image_raw)
- **Services**: Request/response calls (e.g., /compute_ik, /gazebo/set_entity_state)
- **Actions**: Long-running goals with feedback (e.g., MoveGroup move_action)

---

## Q12: Why is the pedestal 1000 kg?

**A:** In simulation, the UR5e arm weighs about 20 kg and moves dynamically. If the pedestal is too light, **Newton's third law** causes the base to vibrate and oscillate when the arm moves. A 1000 kg pedestal makes the base essentially immovable, preventing physics instability.

---

## Q13: What is OMPL/RRTConnect?

**A:** OMPL = **Open Motion Planning Library**. RRTConnect = **Rapidly-exploring Random Tree Connect**:
- Grows TWO random trees: one from start, one from goal
- Trees explore the joint space randomly
- When trees connect → path found
- It's **probabilistically complete** — will find a path if one exists
- Very fast for 6-DOF arms (typically < 1 second)

---

## Q14: What happens in the launch file?

**A:** The launch file (`pick_and_place.launch.py`) orchestrates:
1. Expands URDF/SRDF from xacro at generation time
2. Strips XML comments to reduce size (avoids ROS 2 buffer crash)
3. Writes RSP parameters to a temp YAML file (avoids CLI buffer limit)
4. Launches Gazebo → Robot spawn → Controllers → MoveIt → Environment → My node
5. Uses **event-driven sequencing** (OnProcessExit handlers) — each step waits for the previous to complete

---

## Q15: What frame transforms are involved?

**A:** Key frames:
- **world**: Gazebo's global frame (Z=0 is ground)
- **base_link**: Robot base (at world Z=0.5, on top of pedestal)
- **tool0**: UR5e end-effector flange
- **vacuum_gripper_link**: Gripper tip (below tool0)
- **overhead_camera_link**: Camera at (0, 0.5, 1.5) in world

All IK computations happen in **base_link** frame. Vision converts from **camera pixels** → **world** → **base_link**.

---

## Q16: What ROS 2 services does your code use?

| Service | Type | Purpose |
|---------|------|---------|
| `/move_action` | MoveGroup (Action) | Send motion plans to MoveIt |
| `/compute_ik` | GetPositionIK | Convert XYZ → joint angles |
| `/gazebo/set_entity_state` | SetEntityState | Teleport objects in simulation |
| `/gazebo/get_entity_state` | GetEntityState | Read object positions |
| `/gripper/switch` | SetBool | Turn vacuum gripper on/off |

---

## Q17: How do you handle errors and retries?

**A:**
- `_move_to_xyz()` retries up to **5 times** if IK or motion fails
- `_move()` retries up to **3 times** for joint-space goals
- `_wait_for_block_in_pickup_zone()` has a **30-second timeout**
- MoveIt is configured with **15 planning attempts** and **20 seconds** allowed planning time
- If a block pick fails, the code logs a warning and moves to the next block

---

## Q18: What are the controller configurations?

**A:** Two controllers:
1. **Joint State Broadcaster** — publishes current joint positions/velocities to `/joint_states`
2. **Joint Trajectory Controller** — executes trajectory commands on joints (position control)

Relaxed constraints: 1.5 rad tolerance per joint (very forgiving for simulation physics).
