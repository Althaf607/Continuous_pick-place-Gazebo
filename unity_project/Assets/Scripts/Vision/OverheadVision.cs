using UnityEngine;

/// <summary>
/// Camera-based red block detection in Unity.
/// Mirrors the OpenCV vision pipeline from pick_and_place_node.py.
/// 
/// Uses a RenderTexture from an overhead camera and scans for red pixels
/// to detect block positions — same concept as the HSV detection in OpenCV.
/// </summary>
public class OverheadVision : MonoBehaviour
{
    [Header("═══ Camera Settings ═══")]
    [Tooltip("The overhead camera looking down at the conveyor")]
    public Camera overheadCamera;

    [Tooltip("Resolution of the render texture")]
    public int textureWidth = 640;
    public int textureHeight = 480;

    [Header("═══ Detection Settings ═══")]
    [Tooltip("Minimum red channel value for detection (0-1)")]
    public float redThreshold = 0.6f;

    [Tooltip("Maximum green/blue channel values (0-1)")]
    public float nonRedThreshold = 0.3f;

    [Tooltip("Minimum number of red pixels to count as a detection")]
    public int minPixelCount = 50;

    [Header("═══ World Mapping ═══")]
    [Tooltip("Camera world position")]
    public Vector3 cameraWorldPos = new Vector3(0f, 1.5f, 0.5f);

    [Tooltip("Belt surface height in world")]
    public float beltSurfaceZ = 0.75f;

    [Tooltip("Robot base position in world")]
    public Vector3 robotBasePos = new Vector3(0f, 0.5f, 0f);

    [Header("═══ Pickup Zone ═══")]
    [Tooltip("X tolerance for pickup zone detection")]
    public float pickupXTolerance = 0.08f;

    [Tooltip("Target X for pickup (in base_link frame)")]
    public float pickupX = 0.0f;

    // Internal
    private RenderTexture renderTexture;
    private Texture2D readbackTexture;

    void Start()
    {
        if (overheadCamera != null)
        {
            renderTexture = new RenderTexture(textureWidth, textureHeight, 24);
            overheadCamera.targetTexture = renderTexture;
            readbackTexture = new Texture2D(textureWidth, textureHeight, TextureFormat.RGB24, false);
        }
    }

    /// <summary>
    /// Detect red blocks in the camera view.
    /// Mirrors _detect_red_blocks() from Python.
    /// Returns the centroid in base_link coordinates, or null if no detection.
    /// </summary>
    public Vector3? DetectBlockInPickupZone()
    {
        if (overheadCamera == null || renderTexture == null)
            return null;

        // Render the camera
        overheadCamera.Render();

        // Read pixels from render texture
        RenderTexture.active = renderTexture;
        readbackTexture.ReadPixels(new Rect(0, 0, textureWidth, textureHeight), 0, 0);
        readbackTexture.Apply();
        RenderTexture.active = null;

        Color[] pixels = readbackTexture.GetPixels();

        // Find red pixel centroid (mirrors HSV detection + moments calculation)
        float sumX = 0, sumY = 0;
        int redCount = 0;

        for (int y = 0; y < textureHeight; y++)
        {
            for (int x = 0; x < textureWidth; x++)
            {
                Color pixel = pixels[y * textureWidth + x];
                
                // Red detection: high R, low G, low B
                // (simplified version of HSV dual-mask approach)
                if (pixel.r > redThreshold && pixel.g < nonRedThreshold && pixel.b < nonRedThreshold)
                {
                    sumX += x;
                    sumY += y;
                    redCount++;
                }
            }
        }

        if (redCount < minPixelCount)
            return null;

        // Compute centroid (mirrors cv2.moments M['m10']/M['m00'])
        float centroidX = sumX / redCount;
        float centroidY = sumY / redCount;

        // Convert pixel to world coordinates (mirrors _pixel_to_baselink)
        Vector3? worldPos = PixelToBaseLink(centroidX, centroidY);
        
        if (worldPos.HasValue)
        {
            // Check if in pickup zone (mirrors the X tolerance check)
            if (Mathf.Abs(worldPos.Value.x - pickupX) <= pickupXTolerance)
            {
                Debug.Log($"[Vision] 🔍 Detection: pixel=({centroidX:F0},{centroidY:F0}) " +
                          $"count={redCount} → base_link=({worldPos.Value.x:F3}, {worldPos.Value.z:F3})");
                return worldPos;
            }
        }

        return null;
    }

    /// <summary>
    /// Convert pixel coordinates to base_link frame.
    /// Mirrors _pixel_to_world() and _pixel_to_baselink() from Python.
    /// Uses pinhole camera model.
    /// </summary>
    private Vector3? PixelToBaseLink(float px, float py)
    {
        if (overheadCamera == null) return null;

        // Use Unity's camera ray for more accurate conversion
        Ray ray = overheadCamera.ScreenPointToRay(new Vector3(px, textureHeight - py, 0));
        
        // Intersect with belt surface plane (Y = beltSurfaceZ in Unity coords)
        Plane beltPlane = new Plane(Vector3.up, new Vector3(0, beltSurfaceZ, 0));
        
        if (beltPlane.Raycast(ray, out float distance))
        {
            Vector3 worldPoint = ray.GetPoint(distance);
            
            // Convert to base_link frame (subtract robot base position)
            Vector3 baseLinkPos = new Vector3(
                worldPoint.x - robotBasePos.x,
                worldPoint.y - robotBasePos.y,
                worldPoint.z - robotBasePos.z
            );
            
            return baseLinkPos;
        }

        return null;
    }

    void OnDestroy()
    {
        if (renderTexture != null)
        {
            renderTexture.Release();
            Destroy(renderTexture);
        }
        if (readbackTexture != null)
        {
            Destroy(readbackTexture);
        }
    }
}
