using UnityEngine;
using System.Collections.Generic;
using OpenCVForUnity.CoreModule;
using OpenCVForUnity.Features2dModule;

public class SLAMMR_ReferenceManager : MonoBehaviour
{
    [System.Serializable]
    public class AnchorPairing
    {
        public string imageName;
        public Texture2D trackingTexture;
        public GameObject trackedAnchor;

        [Tooltip("Physical width of the printed marker in meters. Required for correct real-world scale.")]
        public float physicalWidthMeters = 0.1f;
        [Tooltip("Physical height of the printed marker in meters. Required for correct real-world scale.")]
        public float physicalHeightMeters = 0.1f;
    }

    public class RuntimeTrackable
    {
        public string targetName;
        public Texture2D texture;
        public GameObject trackedAnchor;
        public Mat descriptors = new Mat();
        public MatOfKeyPoint keypoints = new MatOfKeyPoint();
        public float physicalWidthMeters = 0.1f;
        public float physicalHeightMeters = 0.1f;
        public bool isCurrentlyTracking = false;

        // Temporal pose state (used by SLAMMR_ImageTracker for stabilization)
        public bool hasValidPose = false;
        public double[] lastRvec = new double[3];
        public double[] lastTvec = new double[3];
        public Vector3 smoothedPosition;
        public Quaternion smoothedRotation = Quaternion.identity;
        public int consecutiveRejects = 0;
    }

    [Header("Native ARKit / XR Library Source")]
    public UnityEngine.XR.ARSubsystems.XRReferenceImageLibrary nativeImageLibrary;

    [Header("3D Object Alignment Mapping")]
    public List<AnchorPairing> anchorPairings = new List<AnchorPairing>();

    [HideInInspector]
    public List<RuntimeTrackable> runtimeDatabase = new List<RuntimeTrackable>();

    /// <summary>
    /// Register anchor pairings without ORB extraction (ArUco / corner-based tracking).
    /// </summary>
    public void InitializeAnchorsOnly()
    {
        runtimeDatabase.Clear();

        foreach (var pairing in anchorPairings)
        {
            if (pairing.trackedAnchor == null)
            {
                Debug.LogWarning($"[SLAMMR_ReferenceManager] Skipping pairing '{pairing.imageName}' — trackedAnchor is unassigned.");
                continue;
            }

            RuntimeTrackable newTrackable = new RuntimeTrackable
            {
                targetName = string.IsNullOrEmpty(pairing.imageName) ? pairing.trackedAnchor.name : pairing.imageName,
                texture = pairing.trackingTexture,
                trackedAnchor = pairing.trackedAnchor,
                physicalWidthMeters = pairing.physicalWidthMeters,
                physicalHeightMeters = pairing.physicalHeightMeters
            };

            newTrackable.trackedAnchor.SetActive(false);
            runtimeDatabase.Add(newTrackable);
            Debug.Log($"[SLAMMR_ReferenceManager] Registered ArUco/anchor target: {newTrackable.targetName} " +
                      $"({newTrackable.physicalWidthMeters:F3}m x {newTrackable.physicalHeightMeters:F3}m)");
        }
    }

    /// <summary>
    /// Legacy ORB reference-image database (used only when ArUco mode is off).
    /// </summary>
    public void InitializeDatabase(ORB orbDetector)
    {
        runtimeDatabase.Clear();

        if (orbDetector == null)
        {
            Debug.LogError("[SLAMMR_ReferenceManager] ORB detector passed is null!");
            return;
        }

        foreach (var pairing in anchorPairings)
        {
            if (pairing.trackingTexture == null || pairing.trackedAnchor == null)
            {
                Debug.LogWarning($"[SLAMMR_ReferenceManager] Skipping pairing '{pairing.imageName}' due to unassigned texture/anchor references.");
                continue;
            }

            RuntimeTrackable newTrackable = new RuntimeTrackable
            {
                targetName = pairing.imageName,
                texture = pairing.trackingTexture,
                trackedAnchor = pairing.trackedAnchor,
                physicalWidthMeters = pairing.physicalWidthMeters,
                physicalHeightMeters = pairing.physicalHeightMeters
            };

            try
            {
                using (Mat imgMat = new Mat(newTrackable.texture.height, newTrackable.texture.width, CvType.CV_8UC4))
                {
                    OpenCVForUnity.UnityUtils.Utils.texture2DToMat(newTrackable.texture, imgMat);

                    using (Mat grayMat = new Mat())
                    {
                        OpenCVForUnity.ImgprocModule.Imgproc.cvtColor(imgMat, grayMat, OpenCVForUnity.ImgprocModule.Imgproc.COLOR_RGBA2GRAY);
                        orbDetector.detectAndCompute(grayMat, new Mat(), newTrackable.keypoints, newTrackable.descriptors);
                    }
                }

                if (newTrackable.descriptors.empty())
                {
                    Debug.LogError($"[SLAMMR_ReferenceManager] No features detected on image: {newTrackable.targetName}. Try an image with higher contrast edge variations.");
                }
                else
                {
                    runtimeDatabase.Add(newTrackable);
                    newTrackable.trackedAnchor.SetActive(false);
                    Debug.Log($"[SLAMMR_ReferenceManager] Successfully cached target: {newTrackable.targetName} with {newTrackable.keypoints.rows()} reference features.");
                }
            }
            catch (System.Exception ex)
            {
                Debug.LogError($"[SLAMMR_ReferenceManager] OpenCV extraction failure on target {newTrackable.targetName}: {ex.Message}");
            }
        }
    }

    private void OnDestroy()
    {
        foreach (var target in runtimeDatabase)
        {
            if (target.descriptors != null) target.descriptors.Dispose();
            if (target.keypoints != null) target.keypoints.Dispose();
        }
    }
}
