using UnityEngine;

/// <summary>
/// Vacuum gripper that picks and releases blocks using Transform parenting.
/// No physics — just parent the block to the gripper for reliable behavior.
/// </summary>
public class VacuumGripper : MonoBehaviour
{
    [Header("═══ Gripper Settings ═══")]
    public Transform gripperTip;

    [Tooltip("Maximum distance to pick up a block")]
    public float maxPickupDistance = 0.15f;

    [Tooltip("Offset below gripper tip to hold the block")]
    public float holdOffset = 0.05f;

    // State
    private GameObject heldBlock = null;
    private Transform originalParent = null;
    private bool isGripping = false;

    public bool IsHolding => heldBlock != null;
    public GameObject HeldBlock => heldBlock;

    /// <summary>Grip a specific block by parenting it to the gripper.</summary>
    public void Grip(GameObject block)
    {
        if (block == null || heldBlock != null) return;

        heldBlock = block;
        originalParent = block.transform.parent;
        isGripping = true;

        // Disable physics on the block
        Rigidbody rb = block.GetComponent<Rigidbody>();
        if (rb != null)
        {
            rb.isKinematic = true;
            rb.linearVelocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
        }

        // Parent to gripper
        Transform tip = gripperTip != null ? gripperTip : transform;
        block.transform.SetParent(tip);
        block.transform.localPosition = new Vector3(0, -holdOffset, 0);
        block.transform.localRotation = Quaternion.identity;

        Debug.Log($"[Gripper] ✅ Gripped {block.name}");
    }

    /// <summary>Release the held block at its current position.</summary>
    public void Release()
    {
        if (heldBlock == null) return;

        // Unparent
        heldBlock.transform.SetParent(originalParent);

        // Re-enable physics
        Rigidbody rb = heldBlock.GetComponent<Rigidbody>();
        if (rb != null)
        {
            rb.isKinematic = false;
        }

        Debug.Log($"[Gripper] 📦 Released {heldBlock.name} at {heldBlock.transform.position}");

        heldBlock = null;
        originalParent = null;
        isGripping = false;
    }

    /// <summary>Release the block at a specific world position.</summary>
    public void ReleaseAtPosition(Vector3 worldPos)
    {
        if (heldBlock == null) return;

        // Unparent first
        heldBlock.transform.SetParent(null);
        heldBlock.transform.position = worldPos;

        // Re-enable physics
        Rigidbody rb = heldBlock.GetComponent<Rigidbody>();
        if (rb != null)
        {
            rb.isKinematic = false;
            rb.linearVelocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
        }

        Debug.Log($"[Gripper] 📦 Released {heldBlock.name} at {worldPos}");

        heldBlock = null;
        originalParent = null;
        isGripping = false;
    }
}
