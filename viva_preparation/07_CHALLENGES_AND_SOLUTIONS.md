# ️ Challenges Faced & How They Were Solved

## 1. Gazebo Crash — Segmentation Fault on Startup

**Problem:** The `gazebo_ros2_control` plugin caused a segfault during loading.
**Root Cause:** Duplicate plugin instantiations in the URDF xacro.
**Fix:** Removed duplicate `<plugin>` blocks, ensured only ONE `gazebo_ros2_control` instance.

## 2. Robot Base Vibration

**Problem:** The UR5e arm shook and oscillated when moving.
**Root Cause:** Pedestal was too light — Newton's third law caused reaction forces.
**Fix:** Increased pedestal mass to **1000 kg** and inertia to 100 kg·m² each axis. This makes the base essentially immovable.

## 3. ROS 2 Argument Buffer Overflow (rcl/arguments.c:343)

**Problem:** Launch crashed with "string too long" error.
**Root Cause:** The expanded URDF string exceeded ROS 2's CLI argument buffer (4096 chars).
**Fix:**
- Stripped XML comments from URDF/SRDF before passing
- Wrote RSP parameters to a **temp YAML file on disk** instead of CLI injection
- Configured `gazebo_ros2_control` to fetch URDF from ROS network

## 4. MoveIt OMPL Timeout — Path Planning Failures

**Problem:** MoveIt often failed to find a path, timing out after 5 seconds.
**Root Cause:** IK solutions "branch-jumped" — returning joint angles on different rotation cycles (e.g., +4.71 instead of -1.57).
**Fix:** Added `_normalize_angle()` function that wraps IK solutions to within [-π, π] of current joint values. This ensures MoveIt plans minimal-motion paths.

## 5. Block Not Sticking to Gripper During Movement

**Problem:** The vacuum gripper plugin didn't reliably hold blocks in simulation.
**Root Cause:** Gazebo vacuum gripper has limited force, and fast movements break the attachment.
**Fix:** Added a **50 Hz tracking timer** (`_grip_timer_cb`) that reads the gripper's position and teleports the held block to match it 50 times per second.

## 6. MoveIt Self-Collision False Positives

**Problem:** MoveIt rejected valid poses due to "self-collision" between gripper and wrist.
**Root Cause:** Default collision matrix didn't account for the custom vacuum gripper link.
**Fix:** Added `<disable_collisions>` entries in SRDF for vacuum_gripper_link ↔ wrist links.

## 7. Vacuum Gripper Joint Type

**Problem:** Gazebo removed the fixed joint between wrist and gripper, breaking the plugin.
**Root Cause:** Gazebo Classic merges fixed joints into parent links, losing the gripper link.
**Fix:** Changed joint type to `revolute` with **zero-range limits** (lower=0, upper=0), making it effectively fixed while preserving the separate link.

## 8. Block Placement Accuracy

**Problem:** Blocks didn't land cleanly on the table — drifted during release.
**Root Cause:** Physics simulation made blocks bounce/slide after dropping.
**Fix:** On release, the block is **teleported** to the exact table position using `set_entity_state`, ensuring clean, deterministic placement.
