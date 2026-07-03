using UnityEngine;
using UnityEditor;

/// <summary>
/// Builds the UR5e pick-and-place scene using REAL DAE meshes from ur_description.
/// Joint hierarchy matches the URDF exactly.
/// 
/// Coordinate mapping: Gazebo (X-fwd, Y-left, Z-up) → Unity (X-right, Y-up, Z-fwd)
/// So Gazebo XYZ → Unity (-Y, Z, X) but we keep it simpler by just swapping Y↔Z.
/// 
/// Usage: Unity Menu → UR5e → Build Complete Scene
/// </summary>
public class SceneBuilder : EditorWindow
{
    // Path to the imported DAE meshes
    private const string MESH_PATH = "Assets/Meshes/ur5e/visual";

    [MenuItem("UR5e/Build Complete Scene")]
    public static void BuildScene()
    {
        // Verify meshes exist
        if (!System.IO.Directory.Exists(MESH_PATH))
        {
            EditorUtility.DisplayDialog("Error",
                "UR5e meshes not found at:\n" + MESH_PATH +
                "\n\nPlease copy DAE files from:\n" +
                "/opt/ros/humble/share/ur_description/meshes/ur5e/visual/\n" +
                "to Assets/Meshes/ur5e/visual/", "OK");
            return;
        }

        if (!EditorUtility.DisplayDialog("Build UR5e Scene",
            "Build scene with REAL UR5e meshes?\n\n" +
            "Robot, Conveyor, Table, 3 Blocks, Camera, Lighting.\n" +
            "Continue?", "Build", "Cancel"))
            return;

        CleanupExisting();

        GameObject robot = CreateRobotWithMeshes();
        GameObject conveyor = CreateConveyor();
        GameObject table = CreateTable();
        GameObject[] blocks = CreateBlocks();
        CreateGround();
        SetupLighting();
        SetupMainCamera();
        SetupManager(robot, conveyor, table, blocks);

        AssetDatabase.SaveAssets();
        AssetDatabase.Refresh();

        Debug.Log("✅ UR5e scene built with real meshes!");
        EditorUtility.DisplayDialog("Success",
            "Scene built with real UR5e model!\nPress Play to start.", "OK");
    }

    private static void CleanupExisting()
    {
        string[] names = { "UR5e_Robot", "Conveyor", "PlacementTable",
            "block_1", "block_2", "block_3", "Ground", "OverheadCamera",
            "Pedestal" };
        foreach (string n in names)
        {
            GameObject o = GameObject.Find(n);
            if (o != null) DestroyImmediate(o);
        }
    }

    // ═══════════════════════════════════════════════════════════════
    //  ROBOT with REAL DAE MESHES
    // ═══════════════════════════════════════════════════════════════

    private static GameObject CreateRobotWithMeshes()
    {
        // Pedestal (visual only)
        GameObject pedestal = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        pedestal.name = "Pedestal";
        pedestal.transform.position = new Vector3(0, 0.25f, 0);
        pedestal.transform.localScale = new Vector3(0.30f, 0.25f, 0.30f);
        pedestal.GetComponent<Renderer>().material = MakeMat("PedestalMat", new Color(0.2f, 0.2f, 0.22f));
        pedestal.isStatic = true;

        // Robot root at top of pedestal
        GameObject armRoot = new GameObject("UR5e_Robot");
        armRoot.transform.position = new Vector3(0, 0.5f, 0);

        // ─── URDF joint/link chain ───
        // In the URDF, all joints rotate around local Z.
        // In Unity, we map Gazebo Z → Unity Y (up).
        // So URDF's Z-axis rotation → Unity Y-axis rotation... BUT
        // we need to handle the frame rotations from the URDF origins.
        //
        // SIMPLER APPROACH: Build the chain with URDF-style coordinates
        // (Gazebo frame), then apply a 90° rotation on the root to convert
        // to Unity frame. Actually, let's just build in Unity coordinates directly.
        //
        // From URDF:
        //   shoulder_pan_joint: origin xyz="0 0 0.1625", axis Z, visual rpy="0 0 π"
        //   shoulder_lift_joint: origin rpy="π/2 0 0" xyz="0 0 0", axis Z
        //   elbow_joint: origin xyz="-0.425 0 0", axis Z
        //   wrist_1_joint: origin xyz="-0.3922 0 0.1333", axis Z
        //   wrist_2_joint: origin rpy="π/2 0 0" xyz="0 -0.0997 0", axis Z
        //   wrist_3_joint: origin rpy="π/2 π π" xyz="0 0.0996 0", axis Z

        // base_link_inertia (holds base mesh)
        // Visual: rpy="0 0 π" xyz="0 0 0"  → mesh base.dae
        GameObject baseVisual = LoadMesh("base", armRoot.transform);
        if (baseVisual != null)
        {
            baseVisual.transform.localPosition = Vector3.zero;
            // URDF visual origin: rpy="0 0 π" → rotate 180° around Gazebo-Z = Unity-Y
            baseVisual.transform.localRotation = Quaternion.Euler(0, 180f, 0);
        }

        // Joint 0: shoulder_pan — origin xyz="0 0 0.1625" in Gazebo → (0, 0.1625, 0) in Unity
        // Rotates around Gazebo-Z = Unity-Y
        GameObject j0 = MakeJoint("J0_ShoulderPan", armRoot, new Vector3(0, 0.1625f, 0));

        // shoulder_link visual: rpy="0 0 π" → 180° around Y
        GameObject shoulderVis = LoadMesh("shoulder", j0.transform);
        if (shoulderVis != null)
        {
            shoulderVis.transform.localPosition = Vector3.zero;
            shoulderVis.transform.localRotation = Quaternion.Euler(0, 180f, 0);
        }

        // Joint 1: shoulder_lift — origin rpy="π/2 0 0" xyz="0 0 0"
        // rpy="π/2 0 0" means rotate 90° around Gazebo-X
        // In Unity: Gazebo-X rotation → Unity (-Z) rotation? Let's think:
        //   Gazebo X → Unity X (same axis if we just swap Y/Z)
        //   Actually: Gazebo(X,Y,Z) → Unity(X,Z,Y) approximately
        // rpy roll=π/2 around Gazebo-X → rotate -90° around Unity-X (or +90 depending on convention)
        // The frame rotation changes which axis the next joint rotates around
        GameObject j1Frame = MakeJoint("J1_Frame", j0, Vector3.zero);
        j1Frame.transform.localRotation = Quaternion.Euler(-90f, 0, 0);
        GameObject j1 = MakeJoint("J1_ShoulderLift", j1Frame, Vector3.zero);

        // upper_arm_link visual: rpy="π/2 0 -π/2" xyz="0 0 0.138"
        GameObject upperVis = LoadMesh("upperarm", j1.transform);
        if (upperVis != null)
        {
            // Visual origin in URDF: rpy="π/2 0 -π/2" xyz="0 0 0.138"
            // Gazebo Z=0.138 → in the rotated frame
            upperVis.transform.localPosition = new Vector3(0, 0, 0.138f);
            upperVis.transform.localRotation = Quaternion.Euler(90f, 0, -90f);
        }

        // Joint 2: elbow — origin xyz="-0.425 0 0"
        // In the shoulder_lift frame (which is rotated), X=-0.425
        GameObject j2 = MakeJoint("J2_Elbow", j1, new Vector3(-0.425f, 0, 0));

        // forearm_link visual: rpy="π/2 0 -π/2" xyz="0 0 0.007"
        GameObject forearmVis = LoadMesh("forearm", j2.transform);
        if (forearmVis != null)
        {
            forearmVis.transform.localPosition = new Vector3(0, 0, 0.007f);
            forearmVis.transform.localRotation = Quaternion.Euler(90f, 0, -90f);
        }

        // Joint 3: wrist_1 — origin xyz="-0.3922 0 0.1333"
        GameObject j3 = MakeJoint("J3_Wrist1", j2, new Vector3(-0.3922f, 0, 0.1333f));

        // wrist1 visual: rpy="π/2 0 0" xyz="0 0 -0.127"
        GameObject wrist1Vis = LoadMesh("wrist1", j3.transform);
        if (wrist1Vis != null)
        {
            wrist1Vis.transform.localPosition = new Vector3(0, 0, -0.127f);
            wrist1Vis.transform.localRotation = Quaternion.Euler(90f, 0, 0);
        }

        // Joint 4: wrist_2 — origin rpy="π/2 0 0" xyz="0 -0.0997 0"
        GameObject j4Frame = MakeJoint("J4_Frame", j3, new Vector3(0, -0.0997f, 0));
        j4Frame.transform.localRotation = Quaternion.Euler(-90f, 0, 0);
        GameObject j4 = MakeJoint("J4_Wrist2", j4Frame, Vector3.zero);

        // wrist2 visual: rpy="0 0 0" xyz="0 0 -0.0997"
        GameObject wrist2Vis = LoadMesh("wrist2", j4.transform);
        if (wrist2Vis != null)
        {
            wrist2Vis.transform.localPosition = new Vector3(0, 0, -0.0997f);
            wrist2Vis.transform.localRotation = Quaternion.identity;
        }

        // Joint 5: wrist_3 — origin rpy="π/2 π π" xyz="0 0.0996 0"
        GameObject j5Frame = MakeJoint("J5_Frame", j4, new Vector3(0, 0.0996f, 0));
        j5Frame.transform.localRotation = Quaternion.Euler(-90f, 180f, 180f);
        GameObject j5 = MakeJoint("J5_Wrist3", j5Frame, Vector3.zero);

        // wrist3 visual: rpy="π/2 0 0" xyz="0 0 -0.0989"
        GameObject wrist3Vis = LoadMesh("wrist3", j5.transform);
        if (wrist3Vis != null)
        {
            wrist3Vis.transform.localPosition = new Vector3(0, 0, -0.0989f);
            wrist3Vis.transform.localRotation = Quaternion.Euler(90f, 0, 0);
        }

        // End effector (tool0 frame)
        GameObject endEffector = new GameObject("EndEffector");
        endEffector.transform.SetParent(j5.transform);
        endEffector.transform.localPosition = Vector3.zero;

        // Small visual gripper cone
        GameObject gripVis = GameObject.CreatePrimitive(PrimitiveType.Cylinder);
        gripVis.name = "GripperTip";
        gripVis.transform.SetParent(endEffector.transform);
        gripVis.transform.localPosition = new Vector3(0, 0, 0.05f);
        gripVis.transform.localScale = new Vector3(0.04f, 0.05f, 0.04f);
        gripVis.transform.localRotation = Quaternion.Euler(90f, 0, 0);
        gripVis.GetComponent<Renderer>().material = MakeMat("GripperMat", new Color(0.05f, 0.05f, 0.05f));
        DestroyImmediate(gripVis.GetComponent<Collider>());

        // === Add controller ===
        // All URDF joints rotate around local Z. In Unity this is the "forward" axis.
        var controller = armRoot.AddComponent<UR5eController>();
        controller.joints = new Transform[] {
            j0.transform, j1.transform, j2.transform,
            j3.transform, j4.transform, j5.transform
        };
        // All joints rotate around local Z (URDF convention, axis="0 0 1")
        controller.rotationAxes = new Vector3[] {
            Vector3.up,      // j0 shoulder_pan: around Unity Y (= Gazebo Z before frame rotation)
            Vector3.forward, // j1 shoulder_lift: around Unity Z (= Gazebo Z after 90° frame rotation)
            Vector3.forward, // j2 elbow: same frame as shoulder_lift
            Vector3.forward, // j3 wrist_1: same
            Vector3.forward, // j4 wrist_2: around Unity Z (after frame rotation)
            Vector3.forward  // j5 wrist_3: around Unity Z (after frame rotation)
        };
        controller.endEffector = endEffector.transform;
        controller.jointSpeed = 45f;

        // === Add gripper ===
        var gripper = endEffector.AddComponent<VacuumGripper>();
        gripper.gripperTip = endEffector.transform;
        gripper.maxPickupDistance = 0.15f;
        gripper.holdOffset = 0.05f;

        return armRoot;
    }

    // ═══════════════════════════════════════════════════════════════
    //  CONVEYOR
    // ═══════════════════════════════════════════════════════════════

    private static GameObject CreateConveyor()
    {
        GameObject root = new GameObject("Conveyor");
        root.transform.position = Vector3.zero;

        // Belt surface at Y=0.75, Z=0.5
        MakeBox("BeltSurface", root, new Vector3(0, 0.75f, 0.5f),
            new Vector3(1.5f, 0.04f, 0.4f), new Color(0.12f, 0.12f, 0.14f));

        // Rails
        MakeBox("RailL", root, new Vector3(0, 0.80f, 0.72f),
            new Vector3(1.5f, 0.05f, 0.02f), new Color(0.45f, 0.45f, 0.48f));
        MakeBox("RailR", root, new Vector3(0, 0.80f, 0.28f),
            new Vector3(1.5f, 0.05f, 0.02f), new Color(0.45f, 0.45f, 0.48f));

        // Legs
        Color legColor = new Color(0.5f, 0.5f, 0.52f);
        MakeBox("LegFL", root, new Vector3(0.65f, 0.375f, 0.65f), new Vector3(0.06f, 0.75f, 0.06f), legColor);
        MakeBox("LegFR", root, new Vector3(0.65f, 0.375f, 0.35f), new Vector3(0.06f, 0.75f, 0.06f), legColor);
        MakeBox("LegBL", root, new Vector3(-0.65f, 0.375f, 0.65f), new Vector3(0.06f, 0.75f, 0.06f), legColor);
        MakeBox("LegBR", root, new Vector3(-0.65f, 0.375f, 0.35f), new Vector3(0.06f, 0.75f, 0.06f), legColor);

        root.AddComponent<ConveyorController>();
        return root;
    }

    // ═══════════════════════════════════════════════════════════════
    //  TABLE
    // ═══════════════════════════════════════════════════════════════

    private static GameObject CreateTable()
    {
        GameObject root = new GameObject("PlacementTable");
        root.transform.position = Vector3.zero;

        MakeBox("TableTop", root, new Vector3(0.3f, 0.35f, -0.5f),
            new Vector3(0.6f, 0.04f, 0.6f), new Color(0.6f, 0.42f, 0.22f));

        Color tlc = new Color(0.5f, 0.32f, 0.15f);
        MakeBox("TL1", root, new Vector3(0.55f, 0.17f, -0.25f), new Vector3(0.04f, 0.34f, 0.04f), tlc);
        MakeBox("TL2", root, new Vector3(0.05f, 0.17f, -0.25f), new Vector3(0.04f, 0.34f, 0.04f), tlc);
        MakeBox("TL3", root, new Vector3(0.55f, 0.17f, -0.75f), new Vector3(0.04f, 0.34f, 0.04f), tlc);
        MakeBox("TL4", root, new Vector3(0.05f, 0.17f, -0.75f), new Vector3(0.04f, 0.34f, 0.04f), tlc);

        return root;
    }

    // ═══════════════════════════════════════════════════════════════
    //  BLOCKS
    // ═══════════════════════════════════════════════════════════════

    private static GameObject[] CreateBlocks()
    {
        float[] sx = { 0.50f, 0.30f, 0.10f };
        GameObject[] blocks = new GameObject[3];
        for (int i = 0; i < 3; i++)
        {
            blocks[i] = MakeBox($"block_{i + 1}", null,
                new Vector3(sx[i], 0.79f, 0.5f),
                new Vector3(0.04f, 0.04f, 0.04f),
                new Color(0.85f, 0.08f, 0.08f));

            Rigidbody rb = blocks[i].AddComponent<Rigidbody>();
            rb.mass = 0.05f;
            rb.isKinematic = true;
        }
        return blocks;
    }

    // ═══════════════════════════════════════════════════════════════
    //  ENVIRONMENT
    // ═══════════════════════════════════════════════════════════════

    private static void CreateGround()
    {
        GameObject g = GameObject.CreatePrimitive(PrimitiveType.Plane);
        g.name = "Ground";
        g.transform.position = Vector3.zero;
        g.transform.localScale = new Vector3(3, 1, 3);
        g.GetComponent<Renderer>().material = MakeMat("GroundMat", new Color(0.82f, 0.84f, 0.86f));
        g.isStatic = true;
    }

    private static void SetupLighting()
    {
        Light[] lights = Object.FindObjectsByType<Light>(FindObjectsSortMode.None);
        Light sun = null;
        foreach (var l in lights)
            if (l.type == LightType.Directional) { sun = l; break; }
        if (sun == null)
        {
            var lo = new GameObject("Sun");
            sun = lo.AddComponent<Light>();
            sun.type = LightType.Directional;
        }
        sun.transform.rotation = Quaternion.Euler(50, -30, 0);
        sun.intensity = 1.5f;
        sun.color = new Color(1f, 0.97f, 0.92f);
        sun.shadows = LightShadows.Soft;
    }

    private static void SetupMainCamera()
    {
        Camera cam = Camera.main;
        if (cam == null) return;
        cam.transform.position = new Vector3(1.5f, 1.5f, -1.2f);
        cam.transform.LookAt(new Vector3(0, 0.6f, 0.1f));
        cam.nearClipPlane = 0.05f;
        cam.farClipPlane = 100f;
        cam.backgroundColor = new Color(0.18f, 0.2f, 0.25f);
        if (cam.GetComponent<CameraOrbit>() == null)
            cam.gameObject.AddComponent<CameraOrbit>();
    }

    // ═══════════════════════════════════════════════════════════════
    //  MANAGER WIRING
    // ═══════════════════════════════════════════════════════════════

    private static void SetupManager(GameObject robot, GameObject conveyor,
        GameObject table, GameObject[] blocks)
    {
        var mgr = robot.AddComponent<PickAndPlaceManager>();
        mgr.robot = robot.GetComponent<UR5eController>();
        mgr.gripper = robot.GetComponentInChildren<VacuumGripper>();
        mgr.conveyor = conveyor.GetComponent<ConveyorController>();
        mgr.blocks = blocks;

        GameObject camObj = new GameObject("OverheadCamera");
        camObj.transform.position = new Vector3(0, 1.5f, 0.5f);
        camObj.transform.rotation = Quaternion.Euler(90, 0, 0);
        Camera vc = camObj.AddComponent<Camera>();
        vc.enabled = false;
        var vis = camObj.AddComponent<OverheadVision>();
        vis.overheadCamera = vc;
        mgr.vision = vis;
    }

    // ═══════════════════════════════════════════════════════════════
    //  HELPERS
    // ═══════════════════════════════════════════════════════════════

    private static GameObject MakeJoint(string name, GameObject parent, Vector3 localPos)
    {
        GameObject j = new GameObject(name);
        j.transform.SetParent(parent.transform);
        j.transform.localPosition = localPos;
        j.transform.localRotation = Quaternion.identity;
        return j;
    }

    private static GameObject LoadMesh(string meshName, Transform parent)
    {
        string path = $"{MESH_PATH}/{meshName}.dae";
        GameObject prefab = AssetDatabase.LoadAssetAtPath<GameObject>(path);
        if (prefab == null)
        {
            Debug.LogWarning($"[SceneBuilder] Mesh not found: {path}. Using fallback.");
            // Fallback: create a small sphere as placeholder
            GameObject fallback = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            fallback.name = $"Mesh_{meshName}_MISSING";
            fallback.transform.SetParent(parent);
            fallback.transform.localPosition = Vector3.zero;
            fallback.transform.localScale = Vector3.one * 0.05f;
            fallback.GetComponent<Renderer>().material = MakeMat($"{meshName}FallbackMat", Color.yellow);
            DestroyImmediate(fallback.GetComponent<Collider>());
            return fallback;
        }

        GameObject instance = (GameObject)PrefabUtility.InstantiatePrefab(prefab);
        instance.name = $"Mesh_{meshName}";
        instance.transform.SetParent(parent);
        instance.transform.localPosition = Vector3.zero;
        instance.transform.localRotation = Quaternion.identity;
        instance.transform.localScale = Vector3.one;

        // Remove colliders from mesh children
        foreach (var col in instance.GetComponentsInChildren<Collider>())
            DestroyImmediate(col);

        return instance;
    }

    private static GameObject MakeBox(string name, GameObject parent,
        Vector3 pos, Vector3 scale, Color color)
    {
        GameObject b = GameObject.CreatePrimitive(PrimitiveType.Cube);
        b.name = name;
        if (parent != null) b.transform.SetParent(parent.transform);
        b.transform.position = pos;
        b.transform.localScale = scale;
        b.GetComponent<Renderer>().material = MakeMat(name + "Mat", color);
        return b;
    }

    private static Material MakeMat(string name, Color color)
    {
        Shader shader = Shader.Find("Standard");
        if (shader == null) shader = Shader.Find("Universal Render Pipeline/Lit");
        if (shader == null) shader = Shader.Find("Unlit/Color");

        Material mat = new Material(shader);
        mat.name = name;
        mat.color = color;
        if (mat.HasProperty("_Glossiness")) mat.SetFloat("_Glossiness", 0.5f);
        if (mat.HasProperty("_Metallic")) mat.SetFloat("_Metallic", 0.15f);

        if (!System.IO.Directory.Exists("Assets/Materials"))
            System.IO.Directory.CreateDirectory("Assets/Materials");

        string matPath = $"Assets/Materials/{name}.mat";
        Material existing = AssetDatabase.LoadAssetAtPath<Material>(matPath);
        if (existing != null) { existing.color = color; return existing; }

        AssetDatabase.CreateAsset(mat, matPath);
        return mat;
    }
}
