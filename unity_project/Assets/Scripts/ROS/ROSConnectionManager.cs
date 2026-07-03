using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using Unity.Robotics.ROSTCPConnector.ROSGeometry;
using RosMessageTypes.Sensor;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;

/// <summary>
/// Manages the ROS TCP connection between Unity and the ROS 2 Gazebo simulation.
/// Uses Unity's ROS-TCP-Connector package to subscribe to joint states,
/// camera images, and entity states from the running Gazebo simulation.
/// 
/// ARCHITECTURE:
///   Unity ←→ ROS-TCP-Endpoint (ROS 2 node) ←→ Gazebo/MoveIt/Nodes
///   
/// This replaces the standalone Unity simulation with a live bridge
/// that mirrors the real Gazebo simulation in Unity.
/// </summary>
public class ROSConnectionManager : MonoBehaviour
{
    [Header("═══ ROS Connection Settings ═══")]
    [Tooltip("IP address of the machine running ROS 2")]
    public string rosIPAddress = "127.0.0.1";

    [Tooltip("Port for ROS TCP Endpoint (default 10000)")]
    public int rosPort = 10000;

    [Header("═══ Topic Names ═══")]
    public string jointStateTopic = "/joint_states";
    public string gripperSwitchTopic = "/gripper/switch";
    public string annotatedImageTopic = "/overhead_cam/image_annotated";

    [Header("═══ Component References ═══")]
    public ROSJointStateSubscriber jointSubscriber;
    public ROSGripperPublisher gripperPublisher;
    public ROSImageSubscriber imageSubscriber;

    // Connection state
    private ROSConnection ros;
    private bool isConnected = false;

    public bool IsConnected => isConnected;
    public ROSConnection Connection => ros;

    void Start()
    {
        // Get or create the ROSConnection singleton
        ros = ROSConnection.GetOrCreateInstance();
        ros.RosIPAddress = rosIPAddress;
        ros.RosPort = rosPort;

        Debug.Log($"[ROS] ═══ Connecting to ROS at {rosIPAddress}:{rosPort} ═══");

        // Register publishers
        ros.RegisterPublisher<BoolMsg>(gripperSwitchTopic);

        // Register subscribers
        ros.Subscribe<JointStateMsg>(jointStateTopic, OnJointStateReceived);
        ros.Subscribe<ImageMsg>(annotatedImageTopic, OnAnnotatedImageReceived);

        isConnected = true;
        Debug.Log("[ROS] ✅ ROS-TCP-Connector initialized — subscriptions active");
    }

    // ─── Callbacks ──────────────────────────────────────────────────

    private void OnJointStateReceived(JointStateMsg msg)
    {
        if (jointSubscriber != null)
            jointSubscriber.UpdateJoints(msg);
    }

    private void OnAnnotatedImageReceived(ImageMsg msg)
    {
        if (imageSubscriber != null)
            imageSubscriber.UpdateImage(msg);
    }

    // ─── Public API ─────────────────────────────────────────────────

    /// <summary>Send gripper on/off command to ROS.</summary>
    public void SendGripperCommand(bool activate)
    {
        if (ros == null) return;
        var msg = new BoolMsg(activate);
        ros.Publish(gripperSwitchTopic, msg);
        Debug.Log($"[ROS] Gripper command sent: {(activate ? "GRIP" : "RELEASE")}");
    }

    void OnGUI()
    {
        // Connection status indicator
        GUIStyle style = new GUIStyle(GUI.skin.label);
        style.fontSize = 12;
        style.normal.textColor = isConnected ? Color.green : Color.red;

        string status = isConnected 
            ? $"● ROS Connected ({rosIPAddress}:{rosPort})" 
            : "○ ROS Disconnected";

        GUI.Label(new Rect(Screen.width - 300, 10, 290, 25), status, style);
    }
}
