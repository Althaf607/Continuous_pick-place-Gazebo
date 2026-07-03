# Importing UR5e URDF to Unity

Follow these steps to import the flattened UR5e robot with its gripper and camera into Unity.

---

## Prerequisites
Ensure your Unity Project has the **Unity Robotics URDF Importer** package installed. 
If it is not already installed:
1. In Unity, go to **Window** -> **Package Manager**.
2. Click the **+** (Add) button in the top-left corner -> **Add package from git URL...**
3. Enter the following URL:
   ```text
   https://github.com/Unity-Technologies/URDF-Importer.git?path=/com.unity.robotics.urdf-importer#main
   ```
4. Click **Add**.

---

## Step-by-Step Import Guide

### 1. Copy Resources into Unity
Copy the `unity_resouuces` folder from the ROS workspace into your Unity project's `Assets` folder:
```bash
cp -r ~/cont_pick_place/src/ur5_pick_and_place/urdf/unity_resouuces ~/your_unity_project/Assets/
```
*(Make sure the `meshes` directory and `ur5e_with_gripper.urdf` stay together in the same folder so the relative paths resolve correctly).*

### 2. Initiate the Import
1. Open the Unity Editor.
2. In the **Project** tab, navigate to `Assets/unity_resouuces/`.
3. Right-click on **`ur5e_with_gripper.urdf`** and select **Import Robot from URDF**.
   *(Alternatively, go to the top menu: **Robotics** -> **Import Robot from URDF** and select the URDF file).*

### 3. Configure Import Settings
When the import dialog appears, verify the following settings:
- **Axis Type**: Choose **Y Axis** (This converts the standard ROS Z-Up coordinate system to Unity's Y-Up system).
- **Mesh Decomposer**: Keep the default **VHACD** (this creates accurate convex hull collision meshes from the STL collision models).
- **Convert Colliders**: Checked.

### 4. Complete the Import
1. Click **Import** in the dialog window.
2. The URDF Importer will parse the file, generate visual meshes, generate collider shapes, and automatically construct the link hierarchy with Unity `ArticulationBody` components for physics.
3. A GameObject named **`ur`** (the robot name in URDF) will appear in your hierarchy and as a Prefab in your Assets folder.

---

## Verifying the Hierarchy
The imported Prefab will have the following structure:
* `world` (fixed root)
  * `robot_pedestal` (pedestal link)
    * `base_link`
      * `base_link_inertia`
        * `shoulder_link` (revolute joint)
          * `upper_arm_link` (revolute joint)
            * `forearm_link` (revolute joint)
              * `wrist_1_link` (revolute joint)
                * `wrist_2_link` (revolute joint)
                  * `wrist_3_link` (revolute joint)
                    * `vacuum_gripper_link` (revolute joint with limits [0, 0] for Gazebo compatibility)
                      * *(Note: In Unity, you can add your custom gripper controller script here)*
  * `overhead_camera_link` (fixed camera position)
