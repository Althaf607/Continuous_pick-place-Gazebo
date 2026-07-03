using UnityEngine;
using System.Collections;

/// <summary>
/// Controls conveyor belt animation by moving blocks from spawn to pickup position.
/// Direct port of _conveyor_move() from pick_and_place_node.py.
/// </summary>
public class ConveyorController : MonoBehaviour
{
    [Header("═══ Conveyor Settings ═══")]
    [Tooltip("Speed of block movement on conveyor (m/s)")]
    public float conveyorSpeed = 0.12f;

    [Tooltip("Time between position updates (seconds)")]
    public float updateInterval = 0.04f;

    [Tooltip("The X position where blocks should be picked up")]
    public float pickupX = 0.0f;

    [Tooltip("The Z position of the conveyor in Unity world")]
    public float conveyorZ = 0.5f;

    [Tooltip("The Y height where blocks sit on the conveyor surface")]
    public float blockY = 0.79f;

    private bool isAnimating = false;
    public bool IsAnimating => isAnimating;

    /// <summary>Animate a block from spawn to pickup.</summary>
    public Coroutine MoveBlockToPickup(GameObject block, float spawnX)
    {
        return StartCoroutine(MoveBlockCoroutine(block, spawnX));
    }

    private IEnumerator MoveBlockCoroutine(GameObject block, float spawnX)
    {
        isAnimating = true;
        float targetX = pickupX;
        float distance = Mathf.Abs(targetX - spawnX);

        if (distance < 0.01f)
        {
            isAnimating = false;
            yield break;
        }

        int steps = Mathf.Max(Mathf.FloorToInt(distance / (conveyorSpeed * updateInterval)), 1);
        Debug.Log($"[Conveyor] 🏭 Moving {block.name} ({steps} steps)...");

        Rigidbody rb = block.GetComponent<Rigidbody>();
        if (rb != null) rb.isKinematic = true;

        for (int i = 0; i <= steps; i++)
        {
            float t = (float)i / steps;
            float currentX = Mathf.Lerp(spawnX, targetX, t);
            block.transform.position = new Vector3(currentX, blockY, conveyorZ);
            block.transform.rotation = Quaternion.identity;
            yield return new WaitForSeconds(updateInterval);
        }

        Debug.Log($"[Conveyor] ✅ {block.name} at pickup zone");
        isAnimating = false;
        yield return new WaitForSeconds(0.5f);
    }

    /// <summary>Reset block to spawn position.</summary>
    public void ResetBlock(GameObject block, float spawnX)
    {
        block.transform.position = new Vector3(spawnX, blockY, conveyorZ);
        block.transform.rotation = Quaternion.identity;

        Rigidbody rb = block.GetComponent<Rigidbody>();
        if (rb != null)
        {
            rb.isKinematic = true;
            rb.linearVelocity = Vector3.zero;
            rb.angularVelocity = Vector3.zero;
        }
    }
}
