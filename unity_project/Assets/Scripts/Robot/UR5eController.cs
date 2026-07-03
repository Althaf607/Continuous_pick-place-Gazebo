using UnityEngine;
using System;
using System.Collections;

/// <summary>
/// Controls the UR5e robot arm via Transform rotation (no physics).
/// Each joint rotates around its designated local axis.
/// Uses smooth interpolation for reliable, clean motion.
/// </summary>
public class UR5eController : MonoBehaviour
{
    [Header("═══ Joint Transforms ═══")]
    [Tooltip("The 6 joint transforms in order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3")]
    public Transform[] joints = new Transform[6];

    [Header("═══ Joint Rotation Axes (local space) ═══")]
    public Vector3[] rotationAxes = new Vector3[] {
        Vector3.up,       // shoulder_pan: rotate around Y
        Vector3.right,    // shoulder_lift: rotate around X (was Z in original)
        Vector3.right,    // elbow: rotate around X
        Vector3.right,    // wrist_1: rotate around X
        Vector3.up,       // wrist_2: rotate around Y
        Vector3.right     // wrist_3: rotate around X
    };

    [Header("═══ End Effector ═══")]
    public Transform endEffector;

    [Header("═══ Motion Parameters ═══")]
    [Tooltip("Joint movement speed (degrees/second)")]
    public float jointSpeed = 60f;

    [Tooltip("Tolerance to consider motion complete (degrees)")]
    public float jointTolerance = 0.5f;

    // Home position: [90, -90, 90, -90, -90, 0] degrees
    // Matches Gazebo: [1.57, -1.57, 1.57, -1.57, -1.57, 0.0] radians
    public static readonly float[] HOME_DEGREES = { 90f, -90f, 90f, -90f, -90f, 0f };

    // Current and target angles in degrees
    private float[] currentAngles = new float[6];
    private float[] targetAngles = new float[6];
    private bool isMoving = false;

    public bool IsMoving => isMoving;

    void Start()
    {
        // Initialize to zero position
        for (int i = 0; i < 6; i++)
        {
            currentAngles[i] = 0f;
            targetAngles[i] = 0f;
        }
    }

    void Update()
    {
        if (!isMoving) return;

        bool allReached = true;
        for (int i = 0; i < 6; i++)
        {
            if (joints[i] == null) continue;

            float diff = targetAngles[i] - currentAngles[i];
            if (Mathf.Abs(diff) > jointTolerance)
            {
                allReached = false;
                float step = Mathf.Sign(diff) * Mathf.Min(Mathf.Abs(diff), jointSpeed * Time.deltaTime);
                currentAngles[i] += step;
            }
            else
            {
                currentAngles[i] = targetAngles[i];
            }

            // Apply rotation to transform
            ApplyJointAngle(i, currentAngles[i]);
        }

        if (allReached) isMoving = false;
    }

    private void ApplyJointAngle(int index, float angleDeg)
    {
        if (joints[index] == null) return;
        joints[index].localRotation = Quaternion.AngleAxis(angleDeg, rotationAxes[index]);
    }

    // ═══════════════════════════════════════════════════════════════
    //  PUBLIC API
    // ═══════════════════════════════════════════════════════════════

    /// <summary>Move to home position.</summary>
    public Coroutine MoveHome()
    {
        return StartCoroutine(MoveToAnglesCoroutine(HOME_DEGREES));
    }

    /// <summary>Move to specific joint angles (degrees).</summary>
    public Coroutine MoveToJointAngles(float[] anglesDeg)
    {
        return StartCoroutine(MoveToAnglesCoroutine(anglesDeg));
    }

    /// <summary>
    /// Move end effector to a position using pre-computed IK.
    /// targetPos is in base_link frame: X=forward, Y=left, Z=up (Gazebo convention).
    /// </summary>
    public Coroutine MoveToPosition(Vector3 targetPos)
    {
        return StartCoroutine(MoveToPositionCoroutine(targetPos));
    }

    // ═══════════════════════════════════════════════════════════════
    //  COROUTINES
    // ═══════════════════════════════════════════════════════════════

    private IEnumerator MoveToAnglesCoroutine(float[] anglesDeg)
    {
        Array.Copy(anglesDeg, targetAngles, 6);
        isMoving = true;

        float timeout = 30f;
        float elapsed = 0f;
        while (isMoving && elapsed < timeout)
        {
            elapsed += Time.deltaTime;
            yield return null;
        }
        isMoving = false;
    }

    private IEnumerator MoveToPositionCoroutine(Vector3 targetPos)
    {
        float[] solution = SolveIK(targetPos);
        if (solution != null)
        {
            yield return MoveToAnglesCoroutine(solution);
        }
        else
        {
            Debug.LogWarning($"[UR5e] IK failed for {targetPos}, using analytical fallback");
            float[] fallback = AnalyticalIK(targetPos);
            yield return MoveToAnglesCoroutine(fallback);
        }
    }

    // ═══════════════════════════════════════════════════════════════
    //  INVERSE KINEMATICS — CCD on actual transforms
    // ═══════════════════════════════════════════════════════════════

    public float[] SolveIK(Vector3 targetBaseFrame)
    {
        // Convert base_link frame (X=fwd, Y=left, Z=up) to Unity world
        // Robot base is at transform.position, facing forward along Z
        Vector3 worldTarget = BaseFrameToWorld(targetBaseFrame);

        // Save current state
        float[] savedAngles = new float[6];
        Array.Copy(currentAngles, savedAngles, 6);

        // Start from current angles
        float[] testAngles = new float[6];
        Array.Copy(currentAngles, testAngles, 6);

        int maxIterations = 50;
        float threshold = 0.01f;

        for (int iter = 0; iter < maxIterations; iter++)
        {
            // Apply test angles temporarily
            for (int i = 0; i < 6; i++) ApplyJointAngle(i, testAngles[i]);

            Vector3 eePos = endEffector != null ? endEffector.position : GetJointWorldPos(5);
            float error = Vector3.Distance(eePos, worldTarget);

            if (error < threshold)
            {
                // Restore and return solution
                for (int i = 0; i < 6; i++) ApplyJointAngle(i, savedAngles[i]);
                return testAngles;
            }

            // CCD: iterate from wrist to shoulder
            for (int j = 5; j >= 0; j--)
            {
                if (joints[j] == null) continue;

                // Apply current test angles
                for (int i = 0; i < 6; i++) ApplyJointAngle(i, testAngles[i]);

                Vector3 jointPos = joints[j].position;
                eePos = endEffector != null ? endEffector.position : GetJointWorldPos(5);

                Vector3 toEE = (eePos - jointPos).normalized;
                Vector3 toTarget = (worldTarget - jointPos).normalized;

                if (toEE.magnitude < 0.001f || toTarget.magnitude < 0.001f) continue;

                // Get world-space rotation axis for this joint
                Vector3 worldAxis = joints[j].TransformDirection(rotationAxes[j]);

                // Project onto plane perpendicular to axis
                Vector3 projEE = Vector3.ProjectOnPlane(toEE, worldAxis);
                Vector3 projTarget = Vector3.ProjectOnPlane(toTarget, worldAxis);

                if (projEE.magnitude < 0.001f || projTarget.magnitude < 0.001f) continue;

                float angle = Vector3.SignedAngle(projEE, projTarget, worldAxis);
                testAngles[j] += angle;

                // Clamp
                testAngles[j] = Mathf.Clamp(testAngles[j], -360f, 360f);
            }
        }

        // Check final error
        for (int i = 0; i < 6; i++) ApplyJointAngle(i, testAngles[i]);
        Vector3 finalEE = endEffector != null ? endEffector.position : GetJointWorldPos(5);
        float finalError = Vector3.Distance(finalEE, worldTarget);

        // Restore
        for (int i = 0; i < 6; i++) ApplyJointAngle(i, savedAngles[i]);

        if (finalError < 0.05f) return testAngles;

        Debug.LogWarning($"[UR5e] CCD IK error: {finalError:F3}m");
        return null;
    }

    /// <summary>Simple analytical fallback for pick/place positions.</summary>
    private float[] AnalyticalIK(Vector3 targetBaseFrame)
    {
        float x = targetBaseFrame.x;
        float y = targetBaseFrame.y;
        float z = targetBaseFrame.z;

        // Shoulder pan: atan2(y, x)
        float q1 = Mathf.Atan2(y, x) * Mathf.Rad2Deg;

        // Approximate reach in the arm plane
        float r = Mathf.Sqrt(x * x + y * y);
        float zRel = z - 0.1625f; // relative to shoulder height

        float L1 = 0.425f;  // upper arm
        float L2 = 0.3922f; // forearm

        float D = Mathf.Sqrt(r * r + zRel * zRel);
        D = Mathf.Clamp(D, 0.01f, L1 + L2 - 0.01f);

        // Elbow angle
        float cosQ3 = (D * D - L1 * L1 - L2 * L2) / (2f * L1 * L2);
        cosQ3 = Mathf.Clamp(cosQ3, -1f, 1f);
        float q3 = Mathf.Acos(cosQ3) * Mathf.Rad2Deg;

        // Shoulder lift
        float phi = Mathf.Atan2(zRel, r) * Mathf.Rad2Deg;
        float beta = Mathf.Atan2(L2 * Mathf.Sin(q3 * Mathf.Deg2Rad), L1 + L2 * cosQ3) * Mathf.Rad2Deg;
        float q2 = -(phi + beta);

        // Wrist angles to keep tool pointing down
        float q4 = -(q2 + q3) - 90f;
        float q5 = -90f;
        float q6 = 0f;

        return new float[] { q1, q2, q3, q4, q5, q6 };
    }

    private Vector3 BaseFrameToWorld(Vector3 baseFrame)
    {
        // base_link: X=forward(Gazebo), Y=left, Z=up
        // Unity: X=right, Y=up, Z=forward
        // Robot base position is transform.position
        Vector3 unityOffset = new Vector3(baseFrame.y, baseFrame.z, baseFrame.x);
        return transform.position + transform.rotation * unityOffset;
    }

    private Vector3 GetJointWorldPos(int index)
    {
        if (index < joints.Length && joints[index] != null)
            return joints[index].position;
        return transform.position;
    }

    /// <summary>Get end effector world position.</summary>
    public Vector3 GetEndEffectorPosition()
    {
        if (endEffector != null) return endEffector.position;
        return transform.position;
    }
}
