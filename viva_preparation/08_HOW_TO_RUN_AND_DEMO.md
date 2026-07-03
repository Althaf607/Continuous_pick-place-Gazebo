# Quick Reference — How to Run & Demo

## Build the Project

```bash
cd ~/cont_pick_place
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Launch Everything

```bash
ros2 launch ur5_pick_and_place pick_and_place.launch.py
```

This single command starts: Gazebo + Robot + Controllers + MoveIt + RViz + Environment + Pick&Place Node

## Useful Debug Commands

```bash
# Check running nodes
ros2 node list

# Check active topics
ros2 topic list

# Monitor joint states
ros2 topic echo /joint_states

# Watch camera feed
ros2 topic echo /overhead_cam/image_raw --no-arr

# Check controller status
ros2 control list_controllers

# Check services available
ros2 service list | grep gazebo
```

## What to Show the Professor

1. **Launch** the project → Watch Gazebo window
2. **Point at terminal** → Show logs of conveyor movement, vision detection, IK computation
3. **Open the Python file** → Walk through the `_run()` method (main loop)
4. **Show conveyor code** → `_conveyor_move()` method (line 304)
5. **Show vision code** → `_detect_red_blocks()` method (line 151)
6. **Show IK normalization** → `_normalize_angle()` method (line 337)

## Key Log Messages to Explain

```
 Conveyor: moving block_1 to pickup point...     ← Conveyor animation
 Waiting for block in pickup zone...               ← Vision polling
 Detection: pixel=(320,240) → base_link=(0.002, 0.498)  ← Vision result
 Vision confirmed block at base_link (0.002, 0.498)      ← Block found
 Vision target: X=0.002, Y=0.498                        ← Pick target
[PICK] Approaching block_1 at (0.002, 0.498)              ← Approach phase
[PICK] Lowering to block_1                                 ← Descend
 Gripping block_1 (activating vacuum)                     ← Grip on
[PICK] Lifting block_1                                     ← Lift
[PLACE] transit HOME                                       ← Go home
[PLACE] approach table                                     ← Move to table
[PLACE] lower block_1 to table                             ← Place
 Releasing block_1 (deactivating vacuum)                 ← Grip off
 block_1 placed on table                                 ← Done!
```
