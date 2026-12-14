using UnityEngine;
#if UNITY_EDITOR_WIN || (UNITY_STANDALONE_WIN && !UNITY_EDITOR)
using ROS2;
using System.Collections;
using UnityEngine.Rendering.HighDefinition;
using Image = sensor_msgs.msg.Image;
#endif

public class BoatSensor : MonoBehaviour
{
#if UNITY_EDITOR_WIN || (UNITY_STANDALONE_WIN && !UNITY_EDITOR)
    Camera eye;
    HDAdditionalCameraData hd;
    RenderTexture color;
    Texture2D rgb, depth;
    RenderTexture depthRegion;
    ROS2Node node;
    Publisher<Image> rgbTopic, depthTopic;
    BoatTrial trial;
    int width, height;
    const float Interval = 0.2f;

    public void Initialize(Camera mount, ROS2Node ros, int imageWidth, int imageHeight, float horizontalFov)
    {
        width = imageWidth;
        height = imageHeight;
        node = ros;
        trial = GetComponent<BoatTrial>();
        rgbTopic = ros.CreatePublisher<Image>("/rgb");
        depthTopic = ros.CreatePublisher<Image>("/depth");
        var go = new GameObject("Front RGB-D sensor");
        go.transform.SetParent(transform, false);
        go.transform.SetPositionAndRotation(mount.transform.position, mount.transform.rotation);
        eye = go.AddComponent<Camera>();
        eye.CopyFrom(mount);
        eye.aspect = (float)width / height;
        eye.usePhysicalProperties = false;
        eye.fieldOfView = Camera.HorizontalToVerticalFieldOfView(horizontalFov, eye.aspect);
        eye.allowDynamicResolution = false;
        if (!go.TryGetComponent(out hd)) hd = go.AddComponent<HDAdditionalCameraData>();
        hd.allowDynamicResolution = false;
        hd.requestGraphicsBuffer += RequestDepth;
        color = new RenderTexture(width, height, 24, RenderTextureFormat.ARGB32);
        eye.targetTexture = color;
        depthRegion = new RenderTexture(width, height, 0, RenderTextureFormat.RFloat);
        depthRegion.Create();
        rgb = new Texture2D(width, height, TextureFormat.RGB24, false);
        depth = new Texture2D(width, height, TextureFormat.RFloat, false, true);
        StartCoroutine(Capture());
    }

    static void RequestDepth(ref HDAdditionalCameraData.BufferAccess access)
    {
        access.RequestAccess(HDAdditionalCameraData.BufferAccessType.Depth);
    }

    void Read(RenderTexture source, Texture2D destination)
    {
        RenderTexture.active = source;
        destination.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
    }

    IEnumerator Capture()
    {
        var end = new WaitForEndOfFrame();
        var delay = new WaitForSeconds(Interval);
        while (true)
        {
            eye.enabled = true;
            yield return end;
            var buffer = hd.GetGraphicsBuffer(HDAdditionalCameraData.BufferAccessType.Depth);
            if (buffer != null && buffer.rt != null)
            {
                var old = RenderTexture.active;
                try
                {
                    Read(color, rgb);
                    // HDRP copies the camera viewport into the native (0,0) corner of a pooled history.
                    Graphics.CopyTexture(buffer.rt, 0, 0, 0, 0, width, height, depthRegion, 0, 0, 0, 0);
                    Read(depthRegion, depth);
                }
                finally { RenderTexture.active = old; }
                Publish();
            }
            eye.enabled = false;
            yield return delay;
        }
    }

    void Publish()
    {
        var stamp = new builtin_interfaces.msg.Time();
        node.clock.UpdateROSClockTime(stamp);
        var colors = rgb.GetRawTextureData<byte>();
        var depths = depth.GetRawTextureData<float>();
        var rgbBytes = new byte[width * height * 3];
        var mmBytes = new byte[width * height * 2];
        float near = eye.nearClipPlane, far = eye.farClipPlane;
        bool reversed = SystemInfo.usesReversedZBuffer;
        float inverseNear = 1f / near, inverseSpan = 1f / far - inverseNear;
        for (int y = 0; y < height; y++)
        {
            int src = (height - 1 - y) * width;
            int dst = y * width;
            Unity.Collections.NativeArray<byte>.Copy(colors, src * 3, rgbBytes, dst * 3, width * 3);
            for (int x = 0; x < width; x++)
            {
                float z = depths[src + x];
                if (reversed) z = 1f - z;
                float metres = 1f / (inverseNear + z * inverseSpan);
                int mm = z < 1f && metres < 65.535f ? Mathf.RoundToInt(metres * 1000f) : 0;
                mmBytes[(dst + x) * 2] = (byte)mm;
                mmBytes[(dst + x) * 2 + 1] = (byte)(mm >> 8);
            }
        }
        rgbTopic.Publish(Frame("rgb8", rgbBytes, 3, stamp));
        depthTopic.Publish(Frame("16UC1", mmBytes, 2, stamp));
        if (trial) trial.RecordTruth(eye, stamp.Sec, stamp.Nanosec);
    }

    Image Frame(string encoding, byte[] bytes, uint stride, builtin_interfaces.msg.Time stamp)
    {
        var msg = new Image { Width = (uint)width, Height = (uint)height, Encoding = encoding,
                              Step = (uint)width * stride, Data = bytes };
        msg.Header.Frame_id = "front_camera_optical";
        msg.Header.Stamp.Sec = stamp.Sec;
        msg.Header.Stamp.Nanosec = stamp.Nanosec;
        return msg;
    }

    void OnDestroy()
    {
        if (hd) hd.requestGraphicsBuffer -= RequestDepth;
        if (eye) { eye.targetTexture = null; Destroy(eye.gameObject); }
        if (color) { color.Release(); Destroy(color); }
        if (depthRegion) { depthRegion.Release(); Destroy(depthRegion); }
        if (rgb) Destroy(rgb);
        if (depth) Destroy(depth);
    }
#endif
}
