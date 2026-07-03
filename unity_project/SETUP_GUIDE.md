# Unity UR5e Pick & Place — Complete Setup Guide

## All scripts are ready at: `~/cont_pick_place/unity_project/Assets/Scripts/`

---

## Step 1: Install Unity Hub

Open a terminal and run:

```bash
# Add Unity GPG key and repository
wget -qO - https://hub.unity3d.com/linux/keys/public | sudo gpg --dearmor -o /usr/share/keyrings/Unity_Technologies_ApS.gpg

echo "deb [signed-by=/usr/share/keyrings/Unity_Technologies_ApS.gpg] https://hub.unity3d.com/linux/repos/deb stable main" | sudo tee /etc/apt/sources.list.d/unityhub.list

sudo apt-get update
sudo apt-get install -y unityhub
```

## Step 2: Open Unity Hub and Install Editor

```bash
unityhub &
```

1. **Sign in** (or create a free Unity account)
2. Go to **Installs** tab → **Install Editor**
3. Select **Unity 2022.3 LTS** (any recent patch)
4. In modules, check: **Linux Build Support (IL2CPP)**
5. Click **Install** — wait 10-20 minutes

## Step 3: Create New Project

1. In Unity Hub → **Projects** tab → **New Project**
2. Template: **3D (Built-in Render Pipeline)** ← simpler than URP for this project
3. Project name: `ur5e_pick_and_place_unity`
4. Location: `/home/althaf/`
5. Click **Create Project** — Unity Editor opens

## Step 4: Copy Scripts into Project

Once Unity opens, run this in terminal:

```bash
# Copy all pre-built scripts into the Unity project
cp -r ~/cont_pick_place/unity_project/Assets/Scripts/* \
      ~/ur5e_pick_and_place_unity/Assets/Scripts/

# Create Materials directory
mkdir -p ~/ur5e_pick_and_place_unity/Assets/Materials
```

Unity will auto-detect and compile the scripts.

## Step 5: Build the Scene (One Click!)

1. In Unity Editor, go to menu: **UR5e** → **Build Complete Scene**
2. Click **Build** in the dialog
3. The entire scene is created automatically:
   - Robot pedestal + arm with 6 joints
   - Conveyor belt with rails and legs
   - Placement table
   - 3 red blocks on conveyor
   - Overhead camera
   - Lighting and ground plane

## Step 6: Press Play!

Click the **▶ Play** button at the top of Unity Editor.

The simulation will:
1. Move robot to HOME position
2. Animate blocks on conveyor
3. Pick each block using IK
4. Place blocks on the table
5. Reset and repeat

---

## What Each Script Does

| Script | File | Purpose |
|--------|------|---------|
| **UR5eController** | `Scripts/Robot/UR5eController.cs` | Joint control, IK solver, motion |
| **VacuumGripper** | `Scripts/Robot/VacuumGripper.cs` | Pick/release with position tracking |
| **ConveyorController** | `Scripts/Environment/ConveyorController.cs` | Block animation on belt |
| **OverheadVision** | `Scripts/Vision/OverheadVision.cs` | Camera-based red detection |
| **PickAndPlaceManager** | `Scripts/Core/PickAndPlaceManager.cs` | Main state machine |
| **CameraOrbit** | `Scripts/Core/CameraOrbit.cs` | Interactive camera control |
| **SceneBuilder** | `Scripts/Editor/SceneBuilder.cs` | One-click scene creation |

---

## Mapping: Python (Gazebo) → C# (Unity)

| Python (pick_and_place_node.py) | C# (Unity) |
|--------------------------------|------------|
| `_run()` main loop | `PickAndPlaceManager.MainLoop()` coroutine |
| `_conveyor_move()` | `ConveyorController.MoveBlockToPickup()` |
| `_detect_red_blocks()` | `OverheadVision.DetectBlockInPickupZone()` |
| `_get_ik()` | `UR5eController.SolveIK()` |
| `_normalize_angle()` | `UR5eController.NormalizeAngle()` |
| `_grip()` / `_release()` | `VacuumGripper.Grip()` / `.Release()` |
| `_move_to_xyz()` | `UR5eController.MoveToPosition()` |
| `_send_goal()` via MoveIt | `UR5eController.MoveToJointAngles()` |
| `SetEntityState` service | `Transform.position = ...` |
| `_grip_timer_cb()` 50Hz | `VacuumGripper.FixedUpdate()` |
| ROS 2 `rclpy.spin()` | Unity game loop (automatic) |
