using UnityEngine;

/// <summary>
/// Orbit camera controller for viewing the simulation.
/// Middle mouse to pan, right mouse to orbit, scroll to zoom.
/// </summary>
public class CameraOrbit : MonoBehaviour
{
    [Header("═══ Orbit Settings ═══")]
    public Transform target;
    public float distance = 3.0f;
    public float xSpeed = 120.0f;
    public float ySpeed = 120.0f;
    public float yMinLimit = -20f;
    public float yMaxLimit = 80f;
    public float distanceMin = 0.5f;
    public float distanceMax = 15f;
    public float panSpeed = 0.3f;
    public float smoothTime = 0.1f;

    private float x = 0.0f;
    private float y = 0.0f;
    private Vector3 velocity = Vector3.zero;
    private Vector3 panOffset = Vector3.zero;

    void Start()
    {
        Vector3 angles = transform.eulerAngles;
        x = angles.y;
        y = angles.x;

        if (target == null)
        {
            // Default target: center of the scene
            GameObject targetObj = new GameObject("CameraTarget");
            targetObj.transform.position = new Vector3(0, 0.5f, 0);
            target = targetObj.transform;
        }
    }

    void LateUpdate()
    {
        if (target == null) return;

        // Right mouse button: orbit
        if (Input.GetMouseButton(1))
        {
            x += Input.GetAxis("Mouse X") * xSpeed * 0.02f;
            y -= Input.GetAxis("Mouse Y") * ySpeed * 0.02f;
            y = ClampAngle(y, yMinLimit, yMaxLimit);
        }

        // Middle mouse button: pan
        if (Input.GetMouseButton(2))
        {
            panOffset -= transform.right * Input.GetAxis("Mouse X") * panSpeed;
            panOffset -= transform.up * Input.GetAxis("Mouse Y") * panSpeed;
        }

        // Scroll wheel: zoom
        distance -= Input.GetAxis("Mouse ScrollWheel") * 2f;
        distance = Mathf.Clamp(distance, distanceMin, distanceMax);

        Quaternion rotation = Quaternion.Euler(y, x, 0);
        Vector3 position = rotation * new Vector3(0, 0, -distance) + target.position + panOffset;

        transform.rotation = rotation;
        transform.position = Vector3.SmoothDamp(transform.position, position, ref velocity, smoothTime);
    }

    private static float ClampAngle(float angle, float min, float max)
    {
        if (angle < -360f) angle += 360f;
        if (angle > 360f) angle -= 360f;
        return Mathf.Clamp(angle, min, max);
    }
}
