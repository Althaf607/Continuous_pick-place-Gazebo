using UnityEngine;
using RosMessageTypes.Sensor;
using System.Collections.Generic;

/// <summary>
/// Subscribes to /joint_states from ROS and applies the joint positions
/// to the Unity UR5e robot model in real time.
/// 
/// Maps ROS joint_states (radians) → Unity Transform rotations (degrees).
/// This makes Unity mirror the exact arm pose from Gazebo.
/// 
/// Mirrors: pick_and_place_node.py _js_cb() and joint state consumption
/// </summary>
public class ROSJointStateSubscriber : MonoBehaviour
{
    [Header("═══ Joint Transforms ═══")]
    [Tooltip("The 6 UR5e joint transforms in order")]
    public Transform[] jointTransforms = new Transform[6];

    [Header("═══ Joint Rotation Axes (local space) ═══")]
    [Tooltip("Rotation axis for each joint in local space")]
    public Vector3[] rotationAxes = new Vector3[] {
        Vector3.up,       // shoulder_pan: Y axis
        Vector3.right,    // shoulder_lift: X axis (was Z in original)
        Vector3.right,    // elbow: X axis
        Vector3.right,    // wrist_1: X axis
        Vector3.up,       // wrist_2: Y axis
        Vector3.right     // wrist_3: X axis
    };

    [Header("═══ Smoothing ═══")]
    [Tooltip("How quickly joints move to target (higher = faster)")]
    public float smoothSpeed = 10f;

    [Tooltip("Apply smoothing to joint movements")]
    public bool enableSmoothing = true;

    // Joint name → index mapping (from ROS)
    private static readonly string[] JOINT_NAMES = {
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint"
    };

    // Current target angles from ROS (degrees)
    private float[] targetAngles = new float[6];
    private float[] currentAngles = new float[6];
    private bool hasReceivedData = false;
    private int messageCount = 0;

    public bool HasReceivedData => hasReceivedData;
    public int MessageCount => messageCount;

    /// <summary>
    /// Called by ROSConnectionManager when a JointState message arrives.
    /// Converts radians from ROS to degrees for Unity.
    /// </summary>
    public void UpdateJoints(JointStateMsg msg)
    {
        if (msg.name == null || msg.position == null) return;

        // Build name → position map
        Dictionary<string, double> jointMap = new Dictionary<string, double>();
        for (int i = 0; i < msg.name.Length && i < msg.position.Length; i++)
        {
            jointMap[msg.name[i]] = msg.position[i];
        }

        // Extract UR5e joint values and convert radians → degrees
        for (int i = 0; i < JOINT_NAMES.Length; i++)
        {
            if (jointMap.TryGetValue(JOINT_NAMES[i], out double radians))
            {
                targetAngles[i] = (float)(radians * Mathf.Rad2Deg);
            }
        }

        hasReceivedData = true;
        messageCount++;
    }

    void Update()
    {
        if (!hasReceivedData) return;

        for (int i = 0; i < 6; i++)
        {
            if (jointTransforms[i] == null) continue;

            if (enableSmoothing)
            {
                currentAngles[i] = Mathf.LerpAngle(
                    currentAngles[i],
                    targetAngles[i],
                    smoothSpeed * Time.deltaTime
                );
            }
            else
            {
                currentAngles[i] = targetAngles[i];
            }

            // Apply rotation around the designated axis
            jointTransforms[i].localRotation = Quaternion.AngleAxis(
                currentAngles[i],
                rotationAxes[i]
            );
        }
    }

    void OnGUI()
    {
        if (!hasReceivedData) return;

        // Display joint angles in a compact overlay
        GUIStyle style = new GUIStyle(GUI.skin.label);
        style.fontSize = 11;
        style.normal.textColor = Color.white;

        float y = 130f;
        GUI.Label(new Rect(10, y, 300, 18), "─── Joint States (from ROS) ───", style);
        y += 18;

        for (int i = 0; i < 6; i++)
        {
            string label = $"  J{i + 1}: {currentAngles[i]:F1}° → {targetAngles[i]:F1}°";
            GUI.Label(new Rect(10, y, 300, 16), label, style);
            y += 16;
        }

        GUIStyle countStyle = new GUIStyle(style);
        countStyle.normal.textColor = Color.gray;
        GUI.Label(new Rect(10, y, 300, 16), $"  Messages: {messageCount}", countStyle);
    }
}
