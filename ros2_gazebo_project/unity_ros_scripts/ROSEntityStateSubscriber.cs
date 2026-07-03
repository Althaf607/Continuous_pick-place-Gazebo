using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Gazebo;
using RosMessageTypes.Geometry;
using System.Collections.Generic;

/// <summary>
/// Subscribes to Gazebo entity state updates and mirrors object positions
/// in Unity. Tracks blocks, conveyor, and table positions from Gazebo
/// and applies them to Unity GameObjects.
/// 
/// This makes the Unity scene a live mirror of the Gazebo world.
/// 
/// Mirrors: pick_and_place_node.py _conveyor_move(), _grip_timer_cb()
///          (the entity state updates that position blocks)
/// </summary>
public class ROSEntityStateSubscriber : MonoBehaviour
{
    [Header("═══ Entity Tracking ═══")]
    [Tooltip("Map Gazebo entity names to Unity GameObjects")]
    public EntityMapping[] entityMappings;

    [Header("═══ Coordinate Conversion ═══")]
    [Tooltip("Gazebo uses X=fwd, Y=left, Z=up; Unity uses X=right, Y=up, Z=fwd")]
    public bool convertCoordinates = true;

    [Header("═══ Smoothing ═══")]
    public float positionSmoothSpeed = 15f;
    public bool enableSmoothing = true;

    [System.Serializable]
    public class EntityMapping
    {
        public string gazeboEntityName;
        public GameObject unityObject;
        [HideInInspector] public Vector3 targetPosition;
        [HideInInspector] public Quaternion targetRotation;
        [HideInInspector] public bool hasData;
    }

    // Dictionary for fast lookup
    private Dictionary<string, EntityMapping> entityMap;

    void Start()
    {
        // Build lookup dictionary
        entityMap = new Dictionary<string, EntityMapping>();
        if (entityMappings != null)
        {
            foreach (var mapping in entityMappings)
            {
                if (!string.IsNullOrEmpty(mapping.gazeboEntityName))
                {
                    entityMap[mapping.gazeboEntityName] = mapping;
                }
            }
        }

        Debug.Log($"[ROS Entity] Tracking {entityMap.Count} entities from Gazebo");
    }

    /// <summary>
    /// Update an entity's position from a Gazebo EntityState message.
    /// Called when entity state is received from ROS.
    /// </summary>
    public void UpdateEntityState(string entityName, Vector3 position, Quaternion rotation)
    {
        if (entityMap.TryGetValue(entityName, out EntityMapping mapping))
        {
            if (convertCoordinates)
            {
                // Gazebo (X=fwd, Y=left, Z=up) → Unity (X=right, Y=up, Z=fwd)
                mapping.targetPosition = new Vector3(-position.y, position.z, position.x);

                // ROS quaternion (x,y,z,w) with coordinate swap
                mapping.targetRotation = new Quaternion(
                    -rotation.y,  // Unity X ← -Gazebo Y
                     rotation.z,  // Unity Y ← Gazebo Z
                     rotation.x,  // Unity Z ← Gazebo X
                     rotation.w
                );
            }
            else
            {
                mapping.targetPosition = position;
                mapping.targetRotation = rotation;
            }
            mapping.hasData = true;
        }
    }

    /// <summary>
    /// Directly update an entity from a Gazebo world position (no coordinate conversion).
    /// Useful when you already have Unity-space coordinates.
    /// </summary>
    public void UpdateEntityDirect(string entityName, Vector3 unityPosition, Quaternion unityRotation)
    {
        if (entityMap.TryGetValue(entityName, out EntityMapping mapping))
        {
            mapping.targetPosition = unityPosition;
            mapping.targetRotation = unityRotation;
            mapping.hasData = true;
        }
    }

    void Update()
    {
        if (entityMappings == null) return;

        foreach (var mapping in entityMappings)
        {
            if (!mapping.hasData || mapping.unityObject == null) continue;

            if (enableSmoothing)
            {
                mapping.unityObject.transform.position = Vector3.Lerp(
                    mapping.unityObject.transform.position,
                    mapping.targetPosition,
                    positionSmoothSpeed * Time.deltaTime
                );
                mapping.unityObject.transform.rotation = Quaternion.Slerp(
                    mapping.unityObject.transform.rotation,
                    mapping.targetRotation,
                    positionSmoothSpeed * Time.deltaTime
                );
            }
            else
            {
                mapping.unityObject.transform.position = mapping.targetPosition;
                mapping.unityObject.transform.rotation = mapping.targetRotation;
            }
        }
    }
}
