using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Std;

/// <summary>
/// Publishes gripper commands (SetBool) to ROS from Unity.
/// Maps Unity gripper actions → /gripper/switch service on ROS side.
/// 
/// In the Gazebo simulation, the gripper is controlled via a SetBool service.
/// This publisher bridges that same interface through ROS-TCP-Connector.
/// 
/// Mirrors: pick_and_place_node.py _grip() and _release()
/// </summary>
public class ROSGripperPublisher : MonoBehaviour
{
    [Header("═══ ROS Settings ═══")]
    public string gripperTopic = "/gripper/switch";

    [Header("═══ Local Gripper Reference ═══")]
    [Tooltip("Optional: local VacuumGripper for visual feedback")]
    public VacuumGripper localGripper;

    private ROSConnection ros;
    private bool isGripping = false;

    public bool IsGripping => isGripping;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<BoolMsg>(gripperTopic);
    }

    /// <summary>
    /// Activate the vacuum gripper via ROS.
    /// Sends Bool(true) to /gripper/switch.
    /// </summary>
    public void GripViaROS()
    {
        if (ros == null) return;

        var msg = new BoolMsg(true);
        ros.Publish(gripperTopic, msg);
        isGripping = true;

        Debug.Log("[ROS Gripper] ✋ GRIP command sent to Gazebo");
    }

    /// <summary>
    /// Deactivate the vacuum gripper via ROS.
    /// Sends Bool(false) to /gripper/switch.
    /// </summary>
    public void ReleaseViaROS()
    {
        if (ros == null) return;

        var msg = new BoolMsg(false);
        ros.Publish(gripperTopic, msg);
        isGripping = false;

        Debug.Log("[ROS Gripper] 📦 RELEASE command sent to Gazebo");
    }

    /// <summary>Toggle gripper state.</summary>
    public void ToggleGripper()
    {
        if (isGripping)
            ReleaseViaROS();
        else
            GripViaROS();
    }
}
