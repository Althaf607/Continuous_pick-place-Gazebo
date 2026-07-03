using UnityEngine;
using System.Collections;

/// <summary>
/// Main state machine that orchestrates the pick-and-place cycle.
/// Port of _run() from pick_and_place_node.py.
/// 
/// Uses pre-defined joint angle poses for reliable motion.
/// </summary>
public class PickAndPlaceManager : MonoBehaviour
{
    [Header("═══ Component References ═══")]
    public UR5eController robot;
    public VacuumGripper gripper;
    public ConveyorController conveyor;
    public OverheadVision vision;

    [Header("═══ Block References ═══")]
    public GameObject[] blocks = new GameObject[3];

    [Header("═══ Block Spawn Positions (X) ═══")]
    public float[] blockSpawnX = { 0.50f, 0.30f, 0.10f };

    [Header("═══ Pre-defined Poses (degrees) ═══")]
    [Tooltip("Home: arm tucked, safe position")]
    public float[] homeAngles = { 90f, -90f, 90f, -90f, -90f, 0f };

    [Tooltip("Above pickup zone on conveyor")]
    public float[] pickApproachAngles = { 90f, -45f, 45f, -90f, -90f, 0f };

    [Tooltip("Lowered to block on conveyor")]
    public float[] pickDownAngles = { 90f, -30f, 30f, -90f, -90f, 0f };

    [Tooltip("Above table placement - position 1")]
    public float[] placeApproach1 = { 180f, -60f, 60f, -90f, -90f, 0f };

    [Tooltip("Lowered to table - position 1")]
    public float[] placeDown1 = { 180f, -45f, 45f, -90f, -90f, 0f };

    [Tooltip("Above table placement - position 2")]
    public float[] placeApproach2 = { 200f, -60f, 60f, -90f, -90f, 0f };

    [Tooltip("Lowered to table - position 2")]
    public float[] placeDown2 = { 200f, -45f, 45f, -90f, -90f, 0f };

    [Tooltip("Above table placement - position 3")]
    public float[] placeApproach3 = { 220f, -60f, 60f, -90f, -90f, 0f };

    [Tooltip("Lowered to table - position 3")]
    public float[] placeDown3 = { 220f, -45f, 45f, -90f, -90f, 0f };

    [Header("═══ World Coordinates ═══")]
    [Tooltip("Y height for blocks placed on table")]
    public float tableSurfaceY = 0.39f;

    [Tooltip("Table world Z position")]
    public float tableWorldZ = -0.5f;

    [Tooltip("Table X positions for placed blocks")]
    public float[] tablePosX = { 0.15f, 0.30f, 0.45f };

    [Header("═══ Timing ═══")]
    public float actionDelay = 0.8f;

    // State
    private int cycleCount = 0;
    private int totalPlaced = 0;
    private string currentStatus = "Initializing...";

    void Start()
    {
        StartCoroutine(MainLoop());
    }

    void OnGUI()
    {
        GUIStyle boxStyle = new GUIStyle(GUI.skin.box);
        GUI.Box(new Rect(10, 10, 460, 110), "", boxStyle);

        GUIStyle titleStyle = new GUIStyle(GUI.skin.label);
        titleStyle.fontSize = 20;
        titleStyle.fontStyle = FontStyle.Bold;
        titleStyle.normal.textColor = Color.white;
        GUI.Label(new Rect(20, 15, 440, 30), "═══ UR5e Pick & Place (Unity) ═══", titleStyle);

        GUIStyle infoStyle = new GUIStyle(GUI.skin.label);
        infoStyle.fontSize = 16;
        infoStyle.normal.textColor = Color.white;
        GUI.Label(new Rect(20, 42, 440, 25), $"Cycle: {cycleCount}  |  Total Placed: {totalPlaced}", infoStyle);

        GUIStyle statusStyle = new GUIStyle(GUI.skin.label);
        statusStyle.fontSize = 14;
        statusStyle.normal.textColor = Color.cyan;
        GUI.Label(new Rect(20, 65, 440, 25), $"Status: {currentStatus}", statusStyle);

        GUIStyle subStyle = new GUIStyle(GUI.skin.label);
        subStyle.fontSize = 11;
        subStyle.normal.textColor = Color.gray;
        GUI.Label(new Rect(20, 88, 440, 20), "Mirrors: Gazebo/ROS 2 pick_and_place_node.py", subStyle);
    }

    private IEnumerator MainLoop()
    {
        SetStatus("⏳ Waiting for startup...");
        yield return new WaitForSeconds(2.0f);

        if (robot == null || gripper == null || conveyor == null)
        {
            SetStatus("❌ Missing references!");
            Debug.LogError("[Manager] Missing robot, gripper, or conveyor!");
            yield break;
        }

        // Go to home position
        SetStatus("🏠 Moving to HOME...");
        yield return robot.MoveToJointAngles(homeAngles);
        yield return new WaitForSeconds(actionDelay);

        Debug.Log("[Manager] ✅ Ready! Starting continuous pick & place...");

        // Get place poses as arrays
        float[][] placeApproach = { placeApproach1, placeApproach2, placeApproach3 };
        float[][] placeDown = { placeDown1, placeDown2, placeDown3 };

        while (true)
        {
            cycleCount++;
            Debug.Log($"\n{'='} CYCLE {cycleCount} {'='}");
            int placed = 0;

            for (int i = 0; i < blocks.Length; i++)
            {
                if (blocks[i] == null) continue;
                string blockName = blocks[i].name;

                // ─── 1. Conveyor Move ──────────────────────────
                SetStatus($"🏭 Conveyor: moving {blockName}...");
                yield return conveyor.MoveBlockToPickup(blocks[i], blockSpawnX[i]);
                yield return new WaitForSeconds(actionDelay);

                // ─── 2. Approach above block ───────────────────
                SetStatus($"⬆️ Approaching {blockName}...");
                yield return robot.MoveToJointAngles(pickApproachAngles);
                yield return new WaitForSeconds(actionDelay);

                // ─── 3. Lower to block ─────────────────────────
                SetStatus($"⬇️ Lowering to {blockName}...");
                yield return robot.MoveToJointAngles(pickDownAngles);
                yield return new WaitForSeconds(actionDelay);

                // ─── 4. Grip ───────────────────────────────────
                SetStatus($"✋ Gripping {blockName}...");
                gripper.Grip(blocks[i]);
                yield return new WaitForSeconds(actionDelay);

                // ─── 5. Lift ───────────────────────────────────
                SetStatus($"⬆️ Lifting {blockName}...");
                yield return robot.MoveToJointAngles(pickApproachAngles);
                yield return new WaitForSeconds(actionDelay);

                // ─── 6. Go home ────────────────────────────────
                SetStatus($"🏠 Transit HOME with {blockName}...");
                yield return robot.MoveToJointAngles(homeAngles);
                yield return new WaitForSeconds(actionDelay);

                // ─── 7. Approach table ─────────────────────────
                SetStatus($"📍 Approaching table for {blockName}...");
                yield return robot.MoveToJointAngles(placeApproach[i]);
                yield return new WaitForSeconds(actionDelay);

                // ─── 8. Lower to table ─────────────────────────
                SetStatus($"⬇️ Lowering {blockName} to table...");
                yield return robot.MoveToJointAngles(placeDown[i]);
                yield return new WaitForSeconds(actionDelay);

                // ─── 9. Release ────────────────────────────────
                SetStatus($"📦 Releasing {blockName}...");
                Vector3 placePos = new Vector3(tablePosX[i], tableSurfaceY, tableWorldZ);
                gripper.ReleaseAtPosition(placePos);
                yield return new WaitForSeconds(actionDelay);

                // ─── 10. Retreat ───────────────────────────────
                SetStatus($"⬆️ Retreating...");
                yield return robot.MoveToJointAngles(placeApproach[i]);
                yield return new WaitForSeconds(actionDelay);

                placed++;
                totalPlaced++;
                Debug.Log($"[Manager] ✅ {blockName} placed!");

                // Return home
                SetStatus("🏠 Returning HOME...");
                yield return robot.MoveToJointAngles(homeAngles);
                yield return new WaitForSeconds(actionDelay);
            }

            Debug.Log($"\n{'='} CYCLE {cycleCount} DONE — {placed}/{blocks.Length} placed {'='}");

            // Reset blocks for next cycle
            SetStatus("🔄 Resetting blocks...");
            for (int i = 0; i < blocks.Length; i++)
            {
                if (blocks[i] != null)
                    conveyor.ResetBlock(blocks[i], blockSpawnX[i]);
            }
            yield return new WaitForSeconds(2.0f);
        }
    }

    private void SetStatus(string status)
    {
        currentStatus = status;
        Debug.Log($"[Manager] {status}");
    }
}
