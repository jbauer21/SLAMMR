using UnityEngine;
using OpenCVForUnity.CoreModule;
using OpenCVForUnity.Features2dModule;

[DefaultExecutionOrder(-10)]
public class SLAMMR_VisionCore : MonoBehaviour
{
    [Header("Data Source")]
    [Tooltip("The script pulling frames from the Quest cameras.")]
    public SLAMMR_PassthroughStream visionStream;

    [Header("Feature Detection")]
    [Tooltip("When false (ArUco mode), skip ORB extract — the grayscale frame is still published for marker detection.")]
    public bool extractOrbFeatures = false;

    [Tooltip("Max ORB features to detect per frame when extractOrbFeatures is enabled.")]
    public int orbFeatureCount = 1500;

    // OpenCV Unmanaged Objects (ORB path)
    public ORB orbDetector;
    public MatOfKeyPoint currentKeypoints;
    public Mat currentDescriptors;

    // Camera pose + grayscale frame for the EXACT package just consumed.
    // ImageTracker must use these (not visionStream.latestData) so pose and pixels match.
    public Pose currentCameraPose;
    public Mat currentGrayscaleFrame;
    public float currentFrameTimestamp;

    // Frame gate: ImageTracker only solves when this is true, then clears it.
    public bool hasNewFrame;
    public int processedFrameId { get; private set; }
    private float nextLogTime;

    void Start()
    {
        if (visionStream == null)
            visionStream = GetComponent<SLAMMR_PassthroughStream>();

        if (visionStream == null)
        {
            Debug.LogError("[SLAMMR] VisionCore cannot find the PassthroughStream!");
            return;
        }

        EnsureOrbInitialized();
    }

    private void EnsureOrbInitialized()
    {
        if (!extractOrbFeatures || orbDetector != null) return;
        orbDetector = ORB.create(Mathf.Max(500, orbFeatureCount));
        if (currentKeypoints == null) currentKeypoints = new MatOfKeyPoint();
        if (currentDescriptors == null) currentDescriptors = new Mat();
    }

    void Update()
    {
        if (visionStream != null && visionStream.hasNewData)
        {
            ProcessFrame(visionStream.latestData);
            visionStream.hasNewData = false;
        }
    }

    private void ProcessFrame(SLAMMR_PassthroughStream.VisionDataPackage frameData)
    {
        if (frameData.grayscaleFrame == null || frameData.grayscaleFrame.IsDisposed) return;

        currentGrayscaleFrame = frameData.grayscaleFrame;
        currentCameraPose = frameData.cameraPose;
        currentFrameTimestamp = frameData.timestamp;
        processedFrameId++;
        hasNewFrame = true;

        if (extractOrbFeatures)
        {
            EnsureOrbInitialized();
            using (Mat emptyMask = new Mat())
            {
                orbDetector.detectAndCompute(frameData.grayscaleFrame, emptyMask, currentKeypoints, currentDescriptors);
            }
            if (Time.time >= nextLogTime)
            {
                Debug.Log($"[SLAMMR_VisionCore] Frame {processedFrameId}: {currentKeypoints.rows()} ORB features.");
                nextLogTime = Time.time + 1f;
            }
        }
    }

    void OnDestroy()
    {
        if (orbDetector != null) orbDetector.Dispose();
        if (currentKeypoints != null) currentKeypoints.Dispose();
        if (currentDescriptors != null) currentDescriptors.Dispose();
    }
}
