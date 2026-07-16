using UnityEngine;
using UnityEngine.Android;
using System.Collections;
using Unity.Collections;
using Unity.Collections.LowLevel.Unsafe;
using OpenCVForUnity.CoreModule;
using OpenCVForUnity.ImgprocModule;
using Meta.XR; 

public class SLAMMR_PassthroughStream : MonoBehaviour
{
    [Header("Meta XR Camera API")]
    [Tooltip("The Meta Passthrough Camera Access component.")]
    public PassthroughCameraAccess cameraAccess;

    [Header("Stream Settings")]
    [Range(5, 30)]
    [Tooltip("Target FPS for OpenCV processing. 15 is the sweet spot for Quest 3.")]
    public int processingFPS = 15;

    [Tooltip("Vertically flip the live frame so its row-origin matches the reference image " +
             "(which is built with texture2DToMat flip=true, i.e. top-left origin). If the anchor " +
             "appears mirrored vertically / sits above the marker, toggle this. Pick the setting that " +
             "minimizes the reprojection error logged by SLAMMR_ImageTracker.")]
    public bool flipFrameVertical = true;

    // A structured package to pass the exact frame and its physical pose to the vision core
    public struct VisionDataPackage
    {
        public Mat grayscaleFrame;
        public Pose cameraPose;
        public float timestamp;
    }

    public VisionDataPackage latestData;
    public bool hasNewData = false;

    private Coroutine streamCoroutine;

    void Start()
    {
        // 1. Request the specific Horizon OS permission
        if (!Permission.HasUserAuthorizedPermission("horizonos.permission.HEADSET_CAMERA"))
        {
            Permission.RequestUserPermission("horizonos.permission.HEADSET_CAMERA");
        }

        if (cameraAccess == null)
        {
            cameraAccess = FindFirstObjectByType<PassthroughCameraAccess>();
        }

        if (cameraAccess != null)
        {
            streamCoroutine = StartCoroutine(ProcessCameraStream());
        }
        else
        {
            Debug.LogError("[SLAMMR] PassthroughCameraAccess component missing from scene!");
        }
    }

    private IEnumerator ProcessCameraStream()
    {
        // Throttle the loop to save CPU
        WaitForSeconds wait = new WaitForSeconds(1f / processingFPS);

        while (true)
        {
            yield return wait;

            if (!cameraAccess.IsPlaying) continue;

            // 1. Get raw pixel array from Meta XR
            NativeArray<Color32> pixels = cameraAccess.GetColors();
            if (!pixels.IsCreated || pixels.Length == 0) continue;

            // 2. Get the exact Pose (position/rotation) of the physical camera lens
            Pose camPose = cameraAccess.GetCameraPose();
            Vector2Int res = cameraAccess.CurrentResolution;

            // 3. Call the extracted method to safely handle the unsafe pointer conversion
            Mat rgbaMat = WrapNativeArrayToMat(pixels, res.x, res.y);

            // 4. Convert to Grayscale for ORB feature detection
            Mat grayMat = new Mat(res.y, res.x, CvType.CV_8UC1);
            Imgproc.cvtColor(rgbaMat, grayMat, Imgproc.COLOR_RGBA2GRAY);

            // Normalize the row-origin to match the reference image. texture2DToMat builds references
            // with flip=true (top-left origin); the raw passthrough buffer may be delivered bottom-up.
            // A vertical mismatch mirrors every correspondence -> Y offset + unstable pose, so we flip
            // here to keep the live frame and the reference in the same coordinate convention.
            if (flipFrameVertical)
            {
                Core.flip(grayMat, grayMat, 0);
            }

            // Dispose the temporary wrapper (this does NOT delete Meta's NativeArray)
            rgbaMat.Dispose();

            // 5. Clean up the previous frame to prevent memory leaks, then cache the new one
            if (latestData.grayscaleFrame != null && !latestData.grayscaleFrame.IsDisposed)
            {
                latestData.grayscaleFrame.Dispose();
            }

            latestData = new VisionDataPackage
            {
                grayscaleFrame = grayMat,
                cameraPose = camPose,
                timestamp = Time.time
            };

            hasNewData = true;
        }
    }

    // Extracted standard method to keep the unsafe code out of the IEnumerator
    private Mat WrapNativeArrayToMat(NativeArray<Color32> pixels, int width, int height)
    {
        unsafe
        {
            void* ptr = NativeArrayUnsafeUtility.GetUnsafeReadOnlyPtr(pixels);
            // Color32 is exactly CV_8UC4 (8-bit unsigned, 4 channels: RGBA)
            return new Mat(height, width, CvType.CV_8UC4, (System.IntPtr)ptr);
        }
    }

    private void OnDestroy()
    {
        if (latestData.grayscaleFrame != null && !latestData.grayscaleFrame.IsDisposed)
        {
            latestData.grayscaleFrame.Dispose();
        }
    }
}