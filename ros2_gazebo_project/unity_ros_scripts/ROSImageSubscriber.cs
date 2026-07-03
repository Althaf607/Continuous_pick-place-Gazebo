using UnityEngine;
using RosMessageTypes.Sensor;

/// <summary>
/// Subscribes to the annotated camera image from ROS and displays it
/// in Unity as a UI texture. Shows the same OpenCV-annotated camera feed
/// that the pick_and_place_node.py publishes to /overhead_cam/image_annotated.
/// 
/// Supports both RGB8 and BGR8 encodings from ROS Image messages.
/// 
/// Mirrors: pick_and_place_node.py _display_camera_cb() output
/// </summary>
public class ROSImageSubscriber : MonoBehaviour
{
    [Header("═══ Display Settings ═══")]
    [Tooltip("Width of the camera display in pixels")]
    public int displayWidth = 320;

    [Tooltip("Height of the camera display in pixels")]
    public int displayHeight = 240;

    [Tooltip("Position on screen (from bottom-right corner)")]
    public Vector2 screenOffset = new Vector2(10, 10);

    [Tooltip("Show the camera feed overlay")]
    public bool showOverlay = true;

    // Internal
    private Texture2D cameraTexture;
    private bool hasImage = false;
    private int frameCount = 0;
    private string lastEncoding = "";

    public bool HasImage => hasImage;
    public int FrameCount => frameCount;

    /// <summary>
    /// Called by ROSConnectionManager when an Image message arrives.
    /// Converts ROS Image (raw bytes) → Unity Texture2D.
    /// </summary>
    public void UpdateImage(ImageMsg msg)
    {
        if (msg.data == null || msg.data.Length == 0) return;

        int width = (int)msg.width;
        int height = (int)msg.height;
        lastEncoding = msg.encoding;

        // Create or resize texture if needed
        if (cameraTexture == null || cameraTexture.width != width || cameraTexture.height != height)
        {
            cameraTexture = new Texture2D(width, height, TextureFormat.RGB24, false);
        }

        // Convert raw bytes to Color array
        Color32[] colors = new Color32[width * height];

        if (msg.encoding == "rgb8")
        {
            for (int i = 0; i < colors.Length && i * 3 + 2 < msg.data.Length; i++)
            {
                // ROS images are top-to-bottom, Unity textures are bottom-to-top
                int rosRow = i / width;
                int col = i % width;
                int unityRow = height - 1 - rosRow;
                int unityIdx = unityRow * width + col;

                colors[unityIdx] = new Color32(
                    msg.data[i * 3],     // R
                    msg.data[i * 3 + 1], // G
                    msg.data[i * 3 + 2], // B
                    255
                );
            }
        }
        else if (msg.encoding == "bgr8")
        {
            for (int i = 0; i < colors.Length && i * 3 + 2 < msg.data.Length; i++)
            {
                int rosRow = i / width;
                int col = i % width;
                int unityRow = height - 1 - rosRow;
                int unityIdx = unityRow * width + col;

                colors[unityIdx] = new Color32(
                    msg.data[i * 3 + 2], // R (from BGR)
                    msg.data[i * 3 + 1], // G
                    msg.data[i * 3],     // B (from BGR)
                    255
                );
            }
        }
        else
        {
            Debug.LogWarning($"[ROS Image] Unsupported encoding: {msg.encoding}");
            return;
        }

        cameraTexture.SetPixels32(colors);
        cameraTexture.Apply();
        hasImage = true;
        frameCount++;
    }

    void OnGUI()
    {
        if (!showOverlay || !hasImage || cameraTexture == null) return;

        // Draw camera feed in bottom-right corner
        float x = Screen.width - displayWidth - screenOffset.x;
        float y = Screen.height - displayHeight - screenOffset.y;

        // Background box
        GUI.Box(new Rect(x - 2, y - 22, displayWidth + 4, displayHeight + 26), "");

        // Title
        GUIStyle titleStyle = new GUIStyle(GUI.skin.label);
        titleStyle.fontSize = 11;
        titleStyle.fontStyle = FontStyle.Bold;
        titleStyle.normal.textColor = Color.cyan;
        GUI.Label(new Rect(x, y - 20, displayWidth, 18),
                  $"📷 ROS Camera ({lastEncoding}) [F:{frameCount}]", titleStyle);

        // Camera image
        GUI.DrawTexture(new Rect(x, y, displayWidth, displayHeight), cameraTexture);
    }
}
