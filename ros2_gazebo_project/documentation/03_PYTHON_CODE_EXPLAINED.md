# Python Code — Line-by-Line Explanation

## File: `pick_and_place_node.py` (653 lines)

This is the **main application** — the brain of the entire system.

---

## CLASS: `PickAndPlaceNode` (inherits from `rclpy.Node`)

### Constants (Lines 42-95)

| Constant | Value | Meaning |
|----------|-------|---------|
| `JOINT_NAMES` | 6 joints | The 6 revolute joints of the UR5e |
| `HOME` | [1.57, -1.57, 1.57, -1.57, -1.57, 0.0] | Safe resting position (radians) |
| `BLOCK_SPAWN_X` | {0.50, 0.30, 0.10} | Where each block starts on conveyor |
| `CONVEYOR_Y` | 0.5 | Conveyor is at Y=0.5 in world frame |
| `CONVEYOR_Z` | 0.79 | Block spawn height on belt |
| `PICKUP_X` | 0.0 | X position where robot picks (directly in front) |
| `PICK_APPROACH_Z` | 0.50 | Safe height above block (base_link frame) |
| `PICK_DOWN_Z` | 0.42 | Gripper touches block top (base_link frame) |
| `TABLE_Y` | -0.5 | Table is at Y=-0.5 (opposite side of conveyor) |

### Constructor `__init__` (Lines 96-125)

Creates these ROS 2 interfaces:
1. **ActionClient** for MoveGroup → sends motion goals to MoveIt
2. **ServiceClient** for `/compute_ik` → computes inverse kinematics
3. **ServiceClient** for `/gazebo/set_entity_state` → teleports objects
4. **ServiceClient** for `/gazebo/get_entity_state` → reads gripper position
5. **ServiceClient** for `/gripper/switch` → turns vacuum on/off
6. **Subscription** to `/joint_states` → reads current joint angles
7. **Subscription** to `/overhead_cam/image_raw` → receives camera images
8. **Timer** at 50 Hz → grip tracking timer (keeps block attached to gripper)
9. **Thread** → runs the main loop in background

---

## VISION PIPELINE (Lines 151-222)

### `_detect_red_blocks(self, cv_img)` — Color Detection

```
1. Convert BGR → HSV color space
2. Create TWO red masks (red wraps around in HSV):
   - Mask1: H=0-10  (low-end red)
   - Mask2: H=170-180 (high-end red)
3. Combine masks: mask = mask1 | mask2
4. Morphological operations (open + close) → remove noise
5. Find contours → get blob boundaries
6. Filter by area > 100 pixels → reject tiny noise
7. Compute centroid using image moments
8. Return list of (pixel_x, pixel_y, area)
```

### `_pixel_to_world(self, px, py)` — Coordinate Transform

The camera is mounted at (0.0, 0.5, 1.5) looking straight down.
We use the **pinhole camera model** to convert pixels → world coordinates:

```
d = camera_height - belt_surface = 1.5 - 0.75 = 0.75m
x_cam = (pixel_x - cx) / fx     ← normalized image coordinate
y_cam = (pixel_y - cy) / fy
world_x = cam_x + d × y_cam     ← note: axes are swapped due to camera orientation
world_y = cam_y - d × x_cam
```

### `_pixel_to_baselink` — World → Robot Frame

Simply subtracts the robot base position (which is at world origin):
```
base_link_x = world_x - 0.0
base_link_y = world_y - 0.0
```

### `_detect_block_in_pickup_zone` — Checks if block is at pickup

Detects all red blocks, then checks if any has `|X - 0.0| < 0.08m` (within 8cm of pickup X).

### `_wait_for_block_in_pickup_zone` — Polling Loop

Calls `_detect_block_in_pickup_zone()` every 200ms for up to 30 seconds.

---

## GRIPPER CONTROL (Lines 224-300)

### `_grip_timer_cb` — The "Virtual Attachment" (50 Hz Timer)

Since Gazebo's vacuum gripper plugin is unreliable in sim, we **manually track the block to the gripper tip** at 50 Hz:

```
1. Get current pose of vacuum_gripper_link (from Gazebo)
2. Set block position = gripper position - 0.12m (gripper length + half block)
3. Call set_entity_state to teleport block there
```

This runs every 20ms — making the block "stick" to the gripper.

### `_grip(blk)` — Activate Vacuum
- Calls `/gripper/switch` with `True`
- Sets `self._held_block = blk` (starts the tracking timer)
- Waits 1 second for settling

### `_release(blk)` — Deactivate & Place
- Calls `/gripper/switch` with `False`
- Sets `self._held_block = None` (stops tracking)
- **Teleports** block to exact table position (ensures clean placement)

---

## IK AND MOTION PLANNING (Lines 334-637)

### `_normalize_angle(a, ref)` — CRITICAL FIX

The UR5e has joints that can rotate ±2π. Without normalization, IK might return 4.71 rad instead of -1.57 rad (same position, different "branch"). This causes MoveIt to plan a 6.28 rad rotation instead of staying still.

```python
diff = a - ref
diff = (diff + π) % (2π) - π    # wrap to [-π, π]
return ref + diff
```

### `_normalize_ik(ik_joints)` — Normalize All 6 Joints

Reads current joint positions and normalizes each IK solution joint to be within [-π, π] of the current value.

### `_get_ik(x, y, z)` — Compute Joint Angles for XYZ Position

1. Creates IK request for MoveIt's `/compute_ik` service
2. Sets target pose with orientation = **pointing straight down** (180° around X-axis)
3. Seeds solver with current joint state (for nearest solution)
4. Normalizes the result to prevent branch-jumping

### `_send_goal(target)` — Execute Motion via MoveIt

1. Creates `MoveGroup.Goal` with target joint angles
2. Sets velocity/acceleration scaling to 5% (very slow, safe)
3. Sets tolerance to 0.5 rad (relaxed for simulation)
4. Sends as an action goal (non-blocking with callback)
5. Waits up to 60 seconds for execution

---

## MAIN LOOP `_run()` (Lines 430-512)

```python
1. Wait 8 seconds for simulator startup
2. Wait for joint states to be published
3. Wait for MoveIt action server
4. Wait for IK service
5. Wait for Gazebo entity service
6. Wait for vacuum gripper service
7. Wait for camera stream
8. Go to HOME position
9. LOOP FOREVER:
    For each block:
        a. Animate conveyor
        b. Wait for vision detection
        c. Pick with vision coordinates
        d. Place on table
        e. Return HOME
    Reset all blocks to spawn positions
```
