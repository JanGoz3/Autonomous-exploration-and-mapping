using UnityEngine;
using System;
using Unity.Collections;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.BuiltinInterfaces;


public class ZedStereoPublisher : Ros2SensorBase
{
    [Header("Timing (Hz)")]
    public float publishRate = 10f;
    protected override float PublishRateHz => publishRate;

    [Header("Render textures and cameras")]
    public RenderTexture lCamTexture;
    public RenderTexture rCamTexture;
    public Camera lCam, rCam;

    [Header("ROS Topic")]
    public string tLRectColor = "/zed/zed_node/left/image_rect_color";
    public string tLCamInfo = "/zed/zed_node/left/camera_info";
    public string tRRectColor = "/zed/zed_node/right/image_rect_color";
    public string tRCamInfo = "/zed/zed_node/right/camera_info";

    [Header("Additional settings")]
    public float fov = 70f;
    private double stereoBaseline = 0.12;
    private string leftFrameId, rightFrameId;
    private ImageMsg leftCameraImg, rightCameraImg;
    private CameraInfoMsg leftCameraInfo, rightCameraInfo;
    private int width, height;
    private Texture2D lReadTex, rReadTex;
    private byte[] lRgbBuffer, rRgbBuffer;

    protected override void Start()
    {
        if (!lCamTexture || !rCamTexture || !lCam || !rCam)
        {
            Debug.LogError("[ZedCamera] Missing camera texture assignment or camera objects.");
            enabled = false;
            return;
        }
        if (lCamTexture.width != rCamTexture.width || lCamTexture.height != rCamTexture.height)
        {
            Debug.LogError("[ZedCamera] Missmatch between camera textures dimensions.");
            enabled = false;
            return;
        }
        if (publishRate <= 0f)
        {
            Debug.LogError("[ZedCamera] Publish rate must be greater than zero.");
            enabled = false;
            return;
        }

        leftFrameId = "zed_left_camera_optical_frame";
        rightFrameId = "zed_right_camera_optical_frame"; 
        base.Start();

        lCam.fieldOfView = fov;
        rCam.fieldOfView = fov;
        lCam.targetTexture = lCamTexture;
        rCam.targetTexture = rCamTexture;
        lCam.enabled = false;
        rCam.enabled = false;

        width = lCamTexture.width;
        height = lCamTexture.height;

        lReadTex = new Texture2D(width, height, TextureFormat.RGB24, false);
        rReadTex = new Texture2D(width, height, TextureFormat.RGB24, false);
        lRgbBuffer = new byte[width * height * 3];
        rRgbBuffer = new byte[width * height * 3];

        leftCameraImg = BuildImageMsg(leftFrameId, lRgbBuffer);
        rightCameraImg = BuildImageMsg(rightFrameId, rRgbBuffer);

        double vFovRad = fov * Math.PI / 180.0;
        double fy = (height * 0.5) / Math.Tan(vFovRad * 0.5);
        double fx = fy;
        double cx = width * 0.5;
        double cy = height * 0.5;

        leftCameraInfo = BuildCameraInfoMsg(leftFrameId, fx, fy, cx, cy, 0.0);
        rightCameraInfo = BuildCameraInfoMsg(rightFrameId, fx, fy, cx, cy, -fx * stereoBaseline);
    }

    protected override void RegisterPublishers()
    {
        ros.RegisterPublisher<ImageMsg>(tLRectColor);
        ros.RegisterPublisher<ImageMsg>(tRRectColor);
        ros.RegisterPublisher<CameraInfoMsg>(tLCamInfo);
        ros.RegisterPublisher<CameraInfoMsg>(tRCamInfo);
    }

    protected override void Publish()
    {
        TimeMsg stamp = GetCurrentRosTime();

        CaptureRgb(lCam, lCamTexture, lReadTex, lRgbBuffer);
        CaptureRgb(rCam, rCamTexture, rReadTex, rRgbBuffer);

        leftCameraImg.header.stamp = stamp;
        rightCameraImg.header.stamp = stamp;
        leftCameraInfo.header.stamp = stamp;
        rightCameraInfo.header.stamp = stamp;

        ros.Publish(tLRectColor, leftCameraImg);
        ros.Publish(tLCamInfo, leftCameraInfo);
        ros.Publish(tRRectColor, rightCameraImg);
        ros.Publish(tRCamInfo, rightCameraInfo);
    }

    private void CaptureRgb(Camera cam, RenderTexture rt, Texture2D readTex, byte[] outRgb)
    {
        cam.Render();

        RenderTexture prev = RenderTexture.active;
        try
        {
            RenderTexture.active = rt;
            readTex.ReadPixels(new Rect(0, 0, width, height), 0, 0, false);
        }
        finally
        {
            RenderTexture.active = prev;
        }
        NativeArray<byte> raw = readTex.GetRawTextureData<byte>();
        int rowBytes = width * 3;
        for (int y = 0; y < height; y++)
        {
            int srcOffset = y * rowBytes;
            int dstOffset = (height - 1 - y) * rowBytes;
            NativeArray<byte>.Copy(raw, srcOffset, outRgb, dstOffset, rowBytes);
        }
    }

    private ImageMsg BuildImageMsg(string frameId, byte[] buffer)
    {
        return new ImageMsg
        {
            header = new HeaderMsg { frame_id = frameId },
            height = (uint)height,
            width = (uint)width,
            encoding = "rgb8",
            is_bigendian = 0,
            step = (uint)(width * 3),
            data = buffer
        };
    }

    private CameraInfoMsg BuildCameraInfoMsg(
        string frameId, double fx, double fy, double cx, double cy, double tx)
    {
        return new CameraInfoMsg
        {
            header = new HeaderMsg { frame_id = frameId },
            height = (uint)height,
            width = (uint)width,
            distortion_model = "plumb_bob",
            d = new double[] { 0.0, 0.0, 0.0, 0.0, 0.0 },
            k = new double[]
            {
                fx,  0.0, cx,
                0.0, fy,  cy,
                0.0, 0.0, 1.0
            },
            r = new double[]
            {
                1.0, 0.0, 0.0,
                0.0, 1.0, 0.0,
                0.0, 0.0, 1.0
            },
            p = new double[]
            {
                fx,  0.0, cx, tx,
                0.0, fy,  cy, 0.0,
                0.0, 0.0, 1.0, 0.0
            },
            binning_x = 0,
            binning_y = 0,
            roi = new RegionOfInterestMsg()
        };
    }
    private void OnDestroy()
    {
        if (lReadTex != null) Destroy(lReadTex);
        if (rReadTex != null) Destroy(rReadTex);
    }
}
