# Complete Viva Q&A — ROS 2 Gazebo UR5e Pick & Place

Questions covering aspects of the project organized by category.

---

## SECTION A: PROJECT OVERVIEW (Q1–Q5)

### Q1: What is this project about?
**A:** It's a vision-guided UR5e robotic arm that autonomously picks colour-detected red blocks from a conveyor belt and sorts them onto a table. It runs in Gazebo simulation using ROS 2 Humble, MoveIt 2 for motion planning, and OpenCV for computer vision. The entire operation is continuous — it loops forever.

### Q2: What is your one-line elevator pitch?
**A:** "A vision-guided UR5e robotic arm autonomously picks colour-detected objects from a moving conveyor and sorts them onto a table, using ROS 2, MoveIt 2, OpenCV, and Gazebo simulation."

### Q3: What is the technology stack?
**A:** ROS 2 Humble (middleware), Gazebo Classic 11 (simulation), MoveIt 2 + OMPL/RRTConnect (motion planning), KDL (inverse kinematics), ros2_control (hardware abstraction), OpenCV + cv_bridge (vision), Python 3 (application logic), URDF + Xacro (robot description), ament_cmake (build system).

### Q4: What are the main software components?
**A:** Five key components: (1) Gazebo — physics simulation with sensor plugins, (2) Robot State Publisher — broadcasts URDF transforms, (3) MoveIt 2 move_group — computes collision-free paths, (4) ros2_control — trajectory execution on joints, (5) pick_and_place_node.py — my Python node that does vision, conveyor animation, IK, and gripper control.

### Q5: How does the system start up (launch sequence)?
**A:** The launch file uses event-driven sequencing: Gazebo starts → (3s) → UR5e is spawned → Joint State Broadcaster starts → Joint Trajectory Controller starts → MoveIt + Table + Conveyor + ROS bag recorder start → (2s) → 3 blocks spawn → (10s) → pick_and_place_node starts. Each step waits for the previous to complete using `OnProcessExit` event handlers.

---

## SECTION B: CONVEYOR & COORDINATION (Q6–Q10)

### Q6: How does the conveyor work? Is it random?
**A:** The conveyor is NOT random. The conveyor model is a static box in Gazebo — no motor. I animate block movement programmatically using Gazebo's `/gazebo/set_entity_state` service. My Python code uses linear interpolation to move each block from its spawn position to X=0.0 at 0.12 m/s, updating every 40ms. It's completely deterministic.

### Q7: Is the robot movement coordinated with the conveyor?
**A:** Yes, sequentially. The conveyor finishes moving the block first. Then the vision system confirms the block has arrived. Only then does the robot start picking. They never move simultaneously.

### Q8: Why programmatic animation instead of physics-based conveyor?
**A:** Four reasons: (1) Deterministic timing — we know exactly when the block arrives, (2) Vision still verifies position — camera confirms, not hardcoded, (3) Simpler debugging — no physics glitches, (4) Focus on robot manipulation — that's the project goal.

### Q9: Where is the conveyor code?
**A:** In `pick_and_place_node.py`, method `_conveyor_move()`. It calculates `steps = distance / (speed × dt)`, then loops through each step, calling `SetEntityState` to interpolate the block's X position from spawn to pickup (X=0.0).

### Q10: What are the conveyor parameters?
**A:** Speed: 0.12 m/s. Step interval: 40ms. Block Y: 0.5 (constant). Block Z: 0.79 (on belt surface). Block spawn X: 0.50, 0.30, 0.10 for blocks 1–3. Pickup point: X=0.0.

---

## SECTION C: COMPUTER VISION (Q11–Q17)

### Q11: How does the vision system detect blocks?
**A:** OpenCV HSV colour detection: (1) Convert BGR → HSV, (2) Apply TWO red masks (H=0-10 and H=170-180 because red wraps in HSV), (3) Morphological open + close to remove noise, (4) Find contours, filter by area > 100px², (5) Compute centroid using image moments.

### Q12: Why two red masks?
**A:** In HSV colour space, red wraps around — hue values near 0° and near 180° are both red. So we need two ranges: H=0-10 (low red) and H=170-180 (high red), then combine them with bitwise OR.

### Q13: What are image moments and how do you find the centroid?
**A:** Image moments are weighted sums of pixel coordinates. The centroid is: `cx = M['m10'] / M['m00']` and `cy = M['m01'] / M['m00']` where m00 is the total area, m10 is the sum of x-coordinates, m01 is the sum of y-coordinates.

### Q14: How do you convert pixel coordinates to robot coordinates?
**A:** Using the pinhole camera model. Camera is at (0, 0.5, 1.5) looking straight down. Distance to belt: d = 1.5 - 0.75 = 0.75m. Focal length: fx = (640/2) / tan(30°) = 554.26px. Then: `world_x = cam_x + d × (py - cy) / fy` and `world_y = cam_y - d × (px - cx) / fx`. Axes are swapped because camera is rotated 90°.

### Q15: What camera is used?
**A:** A simulated overhead RGB camera defined in the URDF. Resolution: 640×480. HFOV: 60° (1.047 rad). Position: (0, 0.5, 1.5) in world frame, looking straight down at the conveyor. Published on `/overhead_cam/image_raw` at 30 Hz.

### Q16: What is the pickup zone and how is it defined?
**A:** The pickup zone is a ±8cm band around X=0.0 in base_link frame. If a detected block has |X - 0.0| ≤ 0.08m, it's considered "in the pickup zone" and ready to be picked.

### Q17: What happens if vision doesn't detect a block?
**A:** The system polls every 200ms for up to 30 seconds (`_wait_for_block_in_pickup_zone`). If timeout expires, it logs a warning and moves to the next block.

---

## SECTION D: MOTION PLANNING & IK (Q18–Q25)

### Q18: What is inverse kinematics (IK)?
**A:** IK converts a desired end-effector position (X, Y, Z) into the 6 joint angles needed to reach that position. For the UR5e with 6 DOF, there are usually multiple valid solutions. I use the KDL solver through MoveIt's `/compute_ik` service, seeded with current joint state for the nearest solution.

### Q19: What is IK normalization and why is it critical?
**A:** UR5e joints can rotate ±360°. The IK solver might return 4.71 rad when current is -1.57 rad — same physical position, different numerical value. Without normalization, MoveIt would plan a full 360° rotation. My `_normalize_angle()` wraps the IK solution to within [-π, π] of the current joint value: `diff = (a - ref + π) % (2π) - π; return ref + diff`. This prevents branch-jumping and OMPL timeouts.

### Q20: What is MoveIt 2 and why use it?
**A:** MoveIt 2 is a motion planning framework for ROS 2. It provides: collision-free path planning (OMPL/RRTConnect), inverse kinematics (KDL), trajectory execution via ros2_control, and planning scene management. Without it, I'd have to solve IK and plan paths manually — extremely complex.

### Q21: What is OMPL/RRTConnect?
**A:** OMPL = Open Motion Planning Library. RRTConnect = Rapidly-exploring Random Tree Connect. It grows TWO random trees — one from start, one from goal — that explore joint space. When trees connect, a path is found. It's probabilistically complete and very fast for 6-DOF arms (typically < 1s).

### Q22: What MoveIt parameters did you tune?
**A:** 15 planning attempts, 20s allowed planning time, 5% velocity scaling (0.05), 5% acceleration scaling, 0.5 rad joint tolerance, joint_trajectory_controller with 1.5 rad tolerance, start state bounds error of 0.1.

### Q23: How does the robot actually execute a motion?
**A:** My code creates a `MoveGroup.Goal` with target joint angles, sends it as an action to `/move_action`, MoveIt plans a collision-free path using OMPL, then the `joint_trajectory_controller` executes the trajectory on the Gazebo joints via ros2_control.

### Q24: What is the planning scene?
**A:** The planning scene is MoveIt's internal representation of the world. It knows about the robot geometry, joint limits, and obstacles. MoveIt uses it for collision checking during path planning.

### Q25: How do retries work?
**A:** `_move_to_xyz()` retries up to 5 times if IK or motion fails. `_move()` retries 3 times for joint-space goals. MoveIt itself does 15 planning attempts per request with 20s timeout.

---

## SECTION E: GRIPPER & PHYSICS (Q26–Q32)

### Q26: How does the vacuum gripper work?
**A:** Defined in URDF using the `gazebo_ros_vacuum_gripper` plugin. Activated/deactivated via `/gripper/switch` (SetBool service). Max pickup distance: 0.15m. Additionally, I run a 50 Hz tracking timer that teleports the block to match the gripper position, ensuring reliable attachment.

### Q27: Why the 50 Hz tracking timer?
**A:** Gazebo's vacuum gripper plugin has limited force. Fast arm movements cause the block to detach. So my `_grip_timer_cb` reads the gripper pose via `GetEntityState`, then teleports the block to match (offset by 0.12m for gripper length + block half-height), 50 times per second.

### Q28: How does block release work?
**A:** On release: (1) Set `_held_block = None` to stop tracking, (2) Call gripper switch with False, (3) Teleport block to exact table position via `set_entity_state` for clean, deterministic placement.

### Q29: Why is the pedestal 1000 kg?
**A:** Newton's third law. The UR5e arm (~20kg) generates reaction forces when moving. A light pedestal would vibrate and oscillate. 1000 kg makes the base essentially immovable, preventing physics instability.

### Q30: Why is the gripper joint `revolute` instead of `fixed`?
**A:** Gazebo Classic merges links connected by `fixed` joints, which would delete the `vacuum_gripper_link` and break the vacuum plugin. Using `revolute` with zero-range limits (`lower=0, upper=0`) keeps it effectively rigid while preserving the separate link.

### Q31: What physics engine does Gazebo use?
**A:** ODE (Open Dynamics Engine). Configured with: step size 0.001s, 150 solver iterations, SOR parameter 1.3, real-time factor 1.0.

### Q32: What are the Z-height calculations?
**A:** base_link is at world Z=0.5. Block top is at world Z=0.81 → base_link Z=0.31. Gripper tip is at tool0_z - 0.11m (0.01 joint offset + 0.10 cylinder). To touch block top: tool0_z = 0.31 + 0.11 = **0.42m** (PICK_DOWN_Z). Table surface at world Z=0.37 → base_link Z=-0.13. Place height: tool0_z = 0.02m.

---

## SECTION F: URDF & ROBOT DESCRIPTION (Q33–Q37)

### Q33: What is URDF?
**A:** Unified Robot Description Format — an XML file that defines links (physical bodies with inertia, visual, collision geometry), joints (fixed, revolute), and Gazebo plugins. My URDF extends the standard UR5e with a 1000kg pedestal, vacuum gripper, and overhead camera.

### Q34: What is SRDF?
**A:** Semantic Robot Description Format — defines move groups (which joints belong to `ur_manipulator`), self-collision pairs to ignore, and default joint configurations. My SRDF disables collisions between vacuum_gripper_link and wrist links.

### Q35: What is Xacro?
**A:** XML macro language for parameterized robot descriptions. It adds variables, conditionals, and includes to URDF. My file `ur5e_with_gripper.urdf.xacro` includes the standard UR5e macro from `ur_description` and adds custom links/plugins.

### Q36: What Gazebo plugins are used?
**A:** Four: (1) `gazebo_ros2_control` — bridges ros2_control to Gazebo joints, (2) `gazebo_ros_vacuum_gripper` — vacuum suction on gripper link, (3) `gazebo_ros_camera` — overhead camera sensor, (4) `gazebo_ros_state` — entity state services for teleportation.

### Q37: What are the coordinate frames?
**A:** `world` → ground level. `robot_pedestal` → at origin. `base_link` → at world Z=0.5 (on pedestal). `tool0` → UR5e flange. `vacuum_gripper_link` → gripper tip (below tool0). `overhead_camera_link` → at (0, 0.5, 1.5) looking down. All IK is in `base_link` frame.

---

## SECTION G: ROS 2 CONCEPTS (Q38–Q44)

### Q38: What is ROS 2?
**A:** Robot Operating System 2 — middleware for robotics. It provides structured communication (topics, services, actions), hardware abstraction, package management, and a build system. I use ROS 2 Humble (LTS).

### Q39: What is the difference between topics, services, and actions?
**A:** Topics = async publish/subscribe (e.g., `/joint_states` streams at 100 Hz). Services = synchronous request/response (e.g., `/compute_ik` returns joint angles). Actions = long-running goals with feedback (e.g., `move_action` sends a trajectory goal and reports progress).

### Q40: What topics does your system use?
**A:** `/joint_states` (joint positions), `/overhead_cam/image_raw` (camera), `/overhead_cam/image_annotated` (annotated vision output), `/tf` and `/tf_static` (transforms), `/robot_description` (URDF), `/planning_scene`, `/display_planned_path`.

### Q41: What services does your system use?
**A:** `/compute_ik` (IK computation), `/gazebo/set_entity_state` (teleport objects), `/gazebo/get_entity_state` (read positions), `/gripper/switch` (vacuum on/off), `/move_action` (MoveIt action).

### Q42: What is ros2_control?
**A:** A hardware abstraction layer for robot controllers. It provides standard interfaces (position, velocity, effort) and controller plugins. In simulation, `gazebo_ros2_control` bridges these interfaces to Gazebo's physics engine.

### Q43: What controllers are used?
**A:** Two: (1) Joint State Broadcaster — publishes current joint positions/velocities to `/joint_states`, (2) Joint Trajectory Controller — executes trajectory commands on joints (position control) with 1.5 rad tolerance per joint.

### Q44: What is DDS?
**A:** Data Distribution Service — the underlying middleware that ROS 2 uses for inter-process communication. It handles message serialization, discovery, and transport over network.

---

## SECTION H: LAUNCH FILE DEEP DIVE (Q45–Q48)

### Q45: What workarounds does the launch file use?
**A:** Three critical workarounds: (1) Strip XML comments from expanded URDF/SRDF to avoid ROS 2 YAML parser crash, (2) Write RSP parameters to temp YAML file on disk (bypasses CLI buffer limit of 4096 chars), (3) Configure `gazebo_ros2_control` to fetch URDF from ROS network instead of CLI.

### Q46: Why event-driven sequencing instead of timers?
**A:** Gazebo startup time is variable (depends on GPU, CPU, model complexity). Fixed delays would either be too short (crash) or too long (waste time). Event handlers wait for each process to actually finish before starting the next.

### Q47: What does the ROS bag recorder capture?
**A:** `/joint_states`, `/tf`, `/tf_static`, `/robot_description`, `/overhead_cam/image_raw`, `/overhead_cam/image_annotated`, `/overhead_cam/camera_info`, `/gripper/switch`, MoveIt action status/feedback, `/planning_scene`, `/display_planned_path`, Gazebo entity services, and `/joint_trajectory_controller/state`. Saved to `~/rosbags/<timestamp>_pick_and_place/`.

### Q48: What is the Unity bridge launch?
**A:** `unity_bridge.launch.py` includes the standard launch plus a `ros_tcp_endpoint` node that creates a TCP server on port 10000. Unity's ROS-TCP-Connector connects to this, enabling real-time visualization of the Gazebo simulation in Unity.

---

## SECTION I: CHALLENGES & SOLUTIONS (Q49–Q55)

### Q49: What was the biggest challenge?
**A:** MoveIt path planning failures due to IK branch-jumping. The solver would return mathematically valid but numerically distant joint angles (e.g., +4.71 instead of -1.57 rad), causing OMPL to plan impossible 360° rotations. Solved with angle normalization.

### Q50: How did you fix the Gazebo crash on startup?
**A:** Removed duplicate `gazebo_ros2_control` plugin blocks in the URDF. Only ONE instance should exist.

### Q51: How did you fix the ROS 2 buffer overflow?
**A:** The expanded URDF exceeded ROS 2's CLI argument buffer (4096 chars). Fixed by: stripping XML comments, writing parameters to temp YAML files on disk, and having `gazebo_ros2_control` fetch URDF from ROS network.

### Q52: How did you fix MoveIt self-collision false positives?
**A:** Added `<disable_collisions>` entries in SRDF for vacuum_gripper_link ↔ wrist links. The default collision matrix didn't account for the custom gripper.

### Q53: Why do blocks drift during release?
**A:** Gazebo physics makes blocks bounce/slide when dropped. Fixed by teleporting blocks to exact table positions on release using `set_entity_state`.

### Q54: How is the continuous loop implemented?
**A:** After placing all 3 blocks, `_reset_blocks()` teleports them back to conveyor spawn positions. The `_run()` method loops forever with `while rclpy.ok()`.

### Q55: How would you improve this system for real hardware?
**A:** Replace simulated conveyor with real conveyor encoder data, use a real depth camera (Intel RealSense) for 3D vision, replace vacuum gripper teleportation with force/torque feedback, add proper error recovery and safety stops, tune MoveIt velocity for real dynamics.

---

## SECTION J: UNITY INTEGRATION (Q56–Q60)

### Q56: How does Unity connect to ROS 2?
**A:** Unity uses the ROS-TCP-Connector package. On the ROS 2 side, a `ros_tcp_endpoint` node creates a TCP server on port 10000. Unity connects to this and subscribes/publishes ROS topics through the TCP bridge. Data flow: ROS 2 nodes → ROS topics → ros_tcp_endpoint (TCP port 10000) → Unity ROS-TCP-Connector → Unity scene.

### Q57: What does Unity show?
**A:** Unity mirrors the Gazebo simulation in real-time: UR5e arm pose (from `/joint_states`), block positions (from Gazebo entity states), overhead camera feed (from `/overhead_cam/image_annotated`), and gripper state. Users can also send gripper commands from Unity back to ROS.

### Q58: Why Unity in addition to Gazebo?
**A:** Unity provides: (1) Better visual quality (real-time rendering, materials, lighting), (2) Interactive camera controls, (3) Platform for future AR/VR integration, (4) Familiar game-engine workflow for UI/visualization.

### Q59: What coordinate conversion is needed?
**A:** Gazebo uses X=forward, Y=left, Z=up (right-handed). Unity uses X=right, Y=up, Z=forward (left-handed). Conversion: Unity.X = -Gazebo.Y, Unity.Y = Gazebo.Z, Unity.Z = Gazebo.X. Quaternions need similar axis remapping.

### Q60: What ROS messages are used in Unity?
**A:** `JointStateMsg` (sensor_msgs/JointState), `ImageMsg` (sensor_msgs/Image), `BoolMsg` (std_msgs/Bool), `ModelStatesMsg` (gazebo_msgs/ModelStates), `PoseMsg` (geometry_msgs/Pose).
