# Project File Structure — What Each File Does

```
cont_pick_place/
├── src/ur5_pick_and_place/
│   ├── package.xml                 ← ROS 2 package manifest (dependencies)
│   ├── CMakeLists.txt              ← Build configuration
│   │
│   ├── scripts/
│   │   └── pick_and_place_node.py  ←  MAIN PYTHON CODE (653 lines)
│   │                                  - Vision pipeline (OpenCV)
│   │                                  - Conveyor animation
│   │                                  - Pick & place logic
│   │                                  - Gripper control
│   │                                  - MoveIt integration
│   │
│   ├── launch/
│   │   └── pick_and_place.launch.py ← Launch orchestrator (321 lines)
│   │                                  - Starts Gazebo, RSP, controllers
│   │                                  - Launches MoveIt 2 inline
│   │                                  - Spawns all models
│   │                                  - Event-driven sequencing
│   │
│   ├── urdf/
│   │   ├── ur5e_with_gripper.urdf.xacro  ← Robot description (176 lines)
│   │   │                                   - UR5e arm (from ur_description)
│   │   │                                   - 1000kg pedestal
│   │   │                                   - Vacuum gripper
│   │   │                                   - Overhead camera
│   │   │                                   - gazebo_ros2_control plugin
│   │   │
│   │   └── ur_controllers_relaxed.yaml   ← Controller config for Gazebo
│   │                                       - 1.5 rad tolerance per joint
│   │                                       - 100 Hz update rate
│   │
│   ├── config/
│   │   ├── controllers.yaml        ← Basic controller definitions
│   │   ├── kinematics.yaml         ← KDL IK solver config
│   │   ├── ompl_planning.yaml      ← Motion planner config (RRTConnect)
│   │   └── joint_limits.yaml       ← Velocity/acceleration limits
│   │
│   ├── srdf/
│   │   ├── ur.srdf.xacro           ← Semantic robot description
│   │   └── ur5e.srdf               ← Expanded SRDF (move groups, ACM)
│   │
│   ├── models/
│   │   ├── block/model.sdf         ← Red block (4cm cube, 50g)
│   │   ├── conveyor/model.sdf      ← Conveyor belt (static, 1.5m long)
│   │   └── table/model.sdf         ← Placement table (0.6m square)
│   │
│   ├── worlds/
│   │   └── pick_and_place.world    ← Gazebo world (physics, lighting)
│   │
│   └── rviz/                       ← RViz visualization config
│
├── build.sh                        ← Build script
├── accomplishments_and_methodology.md
├── project_survival_guide.md
└── status_report.md
```

---

## What the Professor Will Want to See

1. **`pick_and_place_node.py`** — This is YOUR code. Know every function.
2. **`pick_and_place.launch.py`** — Shows you understand system integration.
3. **`ur5e_with_gripper.urdf.xacro`** — Shows you understand robot modeling.
4. **`conveyor/model.sdf`** — Shows it's a static model (no motor).
