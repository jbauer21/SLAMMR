using UnityEngine;
using UnityEngine.Events;
using OpenCVForUnity.CoreModule;
using OpenCVForUnity.Features2dModule;
using OpenCVForUnity.Calib3dModule;
using OpenCVForUnity.ObjdetectModule;
using OpenCVForUnity.UnityIntegration;
using System.Collections.Generic;
using System.IO;
using System.Text;
using UnityEngine.Networking;

[DefaultExecutionOrder(10)]
public class SLAMMR_ImageTracker : MonoBehaviour
{
    public enum ArUcoDictionaryId
    {
        DICT_4X4_50 = Objdetect.DICT_4X4_50,
        DICT_4X4_100 = Objdetect.DICT_4X4_100,
        DICT_4X4_250 = Objdetect.DICT_4X4_250,
        DICT_4X4_1000 = Objdetect.DICT_4X4_1000,
        DICT_5X5_50 = Objdetect.DICT_5X5_50,
        DICT_5X5_100 = Objdetect.DICT_5X5_100,
        DICT_5X5_250 = Objdetect.DICT_5X5_250,
        DICT_5X5_1000 = Objdetect.DICT_5X5_1000,
        DICT_6X6_50 = Objdetect.DICT_6X6_50,
        DICT_6X6_100 = Objdetect.DICT_6X6_100,
        DICT_6X6_250 = Objdetect.DICT_6X6_250,
        DICT_6X6_1000 = Objdetect.DICT_6X6_1000,
        DICT_7X7_50 = Objdetect.DICT_7X7_50,
        DICT_7X7_100 = Objdetect.DICT_7X7_100,
        DICT_7X7_250 = Objdetect.DICT_7X7_250,
        DICT_7X7_1000 = Objdetect.DICT_7X7_1000,
        DICT_ARUCO_ORIGINAL = Objdetect.DICT_ARUCO_ORIGINAL,
    }

    [Header("Core Pipeline References")]
    [SerializeField] private SLAMMR_VisionCore core;
    public SLAMMR_ReferenceManager referenceManager;

    [Header("Tracking Mode")]
    [Tooltip("Use OpenCV ArUco detectMarkers for SLAMMRUCO / fiducial targets. Disable only for general image targets (ORB).")]
    public bool useArUcoTracking = true;

    [Tooltip("ArUco dictionary matching the printed marker. SLAMMRUCO is DICT_4X4_50.")]
    public ArUcoDictionaryId arucoDictionary = ArUcoDictionaryId.DICT_4X4_50;

    [Tooltip("Expected ArUco marker ID. -1 accepts any ID detected in the dictionary.")]
    public int expectedMarkerId = -1;

    [Header("ORB Settings (legacy, when useArUcoTracking is false)")]
    [Range(10, 100)] public float matchThreshold = 64f;
    public int minimumGoodMatches = 15;

    [Header("Pose Stabilization")]
    [Tooltip("Max mean reprojection error (pixels) for an accepted pose.")]
    public float maxReprojectionError = 5f;
    [Tooltip("Minimum inliers required to accept an ORB pose (ArUco uses 4 corners).")]
    public int minInliers = 6;
    [Tooltip("Reject a new pose if its world position jumps more than this (meters) from the previous smoothed pose.")]
    public float maxPositionJumpMeters = 0.4f;
    [Tooltip("After this many consecutive rejected frames, the target re-locks.")]
    public int rejectsBeforeRelock = 10;
    public float positionSmoothing = 8f;
    public float rotationSmoothing = 8f;

    [Header("Global Pipeline Events")]
    public UnityEvent OnAnyTargetFound;
    public UnityEvent OnAnyTargetLost;

    [Header("Debug Visualization")]
    public bool showDebugVisual = true;
    public bool spawnBootTestMarker = false;
    private bool bootTestSpawned = false;

    private const string DEBUG_VISUAL_NAME = "SLAMMR_DebugVisual";
    private readonly Dictionary<SLAMMR_ReferenceManager.RuntimeTrackable, TextMesh> debugLabels =
        new Dictionary<SLAMMR_ReferenceManager.RuntimeTrackable, TextMesh>();

    private Mat camMatrix;
    private MatOfDouble distCoeffs;
    private DescriptorMatcher matcher;
    private ArucoDetector arucoDetector;
    private OpenCVForUnity.ObjdetectModule.Dictionary arucoDict;
    private Mat arucoIds;
    private List<Mat> arucoCorners;
    private List<Mat> arucoRejected;

    private bool isDatabaseInitialized = false;
    private bool camMatrixInitialized = false;
    private int lastConsumedFrameId = -1;

    private float nextLogTime = 0f;
    private float nextPoseLogTime = 0f;
    private const float LOG_INTERVAL = 1.0f;

    void Start()
    {
        if (core == null) core = GetComponent<SLAMMR_VisionCore>();
        if (referenceManager == null) referenceManager = GetComponent<SLAMMR_ReferenceManager>();

        if (core == null || referenceManager == null)
        {
            SLAMMR_Logger.LogError("Core CV pipeline components are missing from this GameObject!");
            enabled = false;
            return;
        }

        // Keep VisionCore aligned with tracking mode (skip ORB when using ArUco).
        core.extractOrbFeatures = !useArUcoTracking;

        if (useArUcoTracking)
        {
            InitializeArucoDetector();
            SLAMMR_Logger.LogDebug($"ArUco tracking enabled (dict={arucoDictionary}, expectedId={expectedMarkerId}).");
            // #region agent log
            AgentDebugLog.Write("A", "SLAMMR_ImageTracker.Start", "tracker_boot",
                $"{{\"useArUco\":true,\"dict\":{(int)arucoDictionary},\"expectedId\":{expectedMarkerId}}}");
            // #endregion
        }
        else
        {
            matcher = new BFMatcher(Core.NORM_HAMMING, true);
            SLAMMR_Logger.LogDebug("ORB image tracking enabled.");
            // #region agent log
            AgentDebugLog.Write("A", "SLAMMR_ImageTracker.Start", "tracker_boot",
                "{\"useArUco\":false}");
            // #endregion
        }
    }

    private void InitializeArucoDetector()
    {
        arucoDict = Objdetect.getPredefinedDictionary((int)arucoDictionary);
        DetectorParameters detectorParams = new DetectorParameters();
        detectorParams.set_minDistanceToBorder(3);
        detectorParams.set_useAruco3Detection(true);
        detectorParams.set_cornerRefinementMethod(Objdetect.CORNER_REFINE_SUBPIX);
        detectorParams.set_minSideLengthCanonicalImg(16);
        detectorParams.set_errorCorrectionRate(0.8);
        RefineParameters refineParameters = new RefineParameters(10f, 3f, true);
        arucoDetector = new ArucoDetector(arucoDict, detectorParams, refineParameters);

        arucoIds = new Mat();
        arucoCorners = new List<Mat>();
        arucoRejected = new List<Mat>();
    }

    private bool InitializeCameraIntrinsics()
    {
        if (core.visionStream == null || core.visionStream.cameraAccess == null)
        {
            SLAMMR_Logger.LogError("Camera Intrinsic setup failed: visionStream or cameraAccess is null!");
            return false;
        }

        var cameraAccess = core.visionStream.cameraAccess;
        int width = cameraAccess.CurrentResolution.x;
        int height = cameraAccess.CurrentResolution.y;

        if (width <= 0 || height <= 0)
            return false;

        double fx, fy, cx, cy;
        string cropLog = "n/a";

        var intrinsics = cameraAccess.Intrinsics;
        if (intrinsics.SensorResolution.x > 0 && intrinsics.SensorResolution.y > 0 &&
            intrinsics.FocalLength.x > 0 && intrinsics.FocalLength.y > 0)
        {
            // Mirror Meta PassthroughCameraAccess.CalcSensorCropRegion: center-crop with uniform scale.
            Vector2 sensorResolution = (Vector2)intrinsics.SensorResolution;
            Vector2 currentResolution = new Vector2(width, height);
            Vector2 scaleFactor = currentResolution / sensorResolution;
            scaleFactor /= Mathf.Max(scaleFactor.x, scaleFactor.y);
            UnityEngine.Rect crop = new UnityEngine.Rect(
                sensorResolution.x * (1f - scaleFactor.x) * 0.5f,
                sensorResolution.y * (1f - scaleFactor.y) * 0.5f,
                sensorResolution.x * scaleFactor.x,
                sensorResolution.y * scaleFactor.y);

            double scaleX = width / (double)crop.width;
            double scaleY = height / (double)crop.height;

            fx = intrinsics.FocalLength.x * scaleX;
            fy = intrinsics.FocalLength.y * scaleY;
            // Meta sensor / viewport Y origin is bottom-left (Unity). Convert principal point into
            // the current image's bottom-left pixel space first.
            cx = (intrinsics.PrincipalPoint.x - crop.x) * scaleX;
            cy = (intrinsics.PrincipalPoint.y - crop.y) * scaleY;

            cropLog = $"crop=({crop.x:F1},{crop.y:F1},{crop.width:F1}x{crop.height:F1}) scale=({scaleX:F4},{scaleY:F4})";

            // Live frames are flipped to OpenCV top-left origin when flipFrameVertical is set.
            // Principal point cy must follow the same flip.
            if (core.visionStream.flipFrameVertical)
            {
                cy = (height - 1) - cy;
                cropLog += " cyFlipped=true";
            }

            SLAMMR_Logger.LogDebug($"Using Meta crop intrinsics: fx={fx:F1}, fy={fy:F1}, cx={cx:F1}, cy={cy:F1} | {width}x{height} | {cropLog}");
            // #region agent log
            AgentDebugLog.Write("B,E", "SLAMMR_ImageTracker.InitializeCameraIntrinsics", "intrinsics_ready",
                $"{{\"fx\":{fx:F2},\"fy\":{fy:F2},\"cx\":{cx:F2},\"cy\":{cy:F2},\"w\":{width},\"h\":{height},\"flipV\":{(core.visionStream.flipFrameVertical ? "true" : "false")},\"sensor\":[{intrinsics.SensorResolution.x},{intrinsics.SensorResolution.y}],\"pp\":[{intrinsics.PrincipalPoint.x:F1},{intrinsics.PrincipalPoint.y:F1}],\"focal\":[{intrinsics.FocalLength.x:F1},{intrinsics.FocalLength.y:F1}]}}");
            // #endregion
        }
        else
        {
            fx = fy = width / (2.0 * Mathf.Tan(96f * 0.5f * Mathf.Deg2Rad));
            cx = width / 2.0;
            cy = height / 2.0;
            SLAMMR_Logger.LogWarning($"Sensor intrinsics unavailable; falling back to FOV estimate: focal={fx:F1}");
            // #region agent log
            AgentDebugLog.Write("B", "SLAMMR_ImageTracker.InitializeCameraIntrinsics", "intrinsics_fallback_fov",
                $"{{\"fx\":{fx:F2},\"fy\":{fy:F2},\"cx\":{cx:F2},\"cy\":{cy:F2}}}");
            // #endregion
        }

        if (camMatrix != null) camMatrix.Dispose();
        camMatrix = new Mat(3, 3, CvType.CV_64FC1);
        camMatrix.put(0, 0, fx, 0, cx,
                            0, fy, cy,
                            0, 0, 1);

        if (distCoeffs != null) distCoeffs.Dispose();
        distCoeffs = new MatOfDouble(0, 0, 0, 0);
        SLAMMR_Logger.LogDebug($"Camera Intrinsics Configured: {width}x{height}");
        return true;
    }

    void Update()
    {
        bool haveCameraPose = core != null && core.visionStream != null &&
                              core.visionStream.cameraAccess != null && core.visionStream.cameraAccess.IsPlaying;
        if (spawnBootTestMarker && !bootTestSpawned && (Camera.main != null || haveCameraPose))
        {
            SpawnBootTestMarker();
            bootTestSpawned = true;
        }

        if (!isDatabaseInitialized)
        {
            if (useArUcoTracking)
            {
                referenceManager.InitializeAnchorsOnly();
                isDatabaseInitialized = true;
                SLAMMR_Logger.LogDebug("ArUco anchor database initialized (no ORB).");
            }
            else if (core.orbDetector != null)
            {
                referenceManager.InitializeDatabase(core.orbDetector);
                isDatabaseInitialized = true;
                SLAMMR_Logger.LogDebug("ORB reference database initialized.");
            }
            else
            {
                return;
            }
        }

        if (!camMatrixInitialized)
        {
            var cameraAccess = core.visionStream != null ? core.visionStream.cameraAccess : null;
            if (cameraAccess != null && cameraAccess.IsPlaying && cameraAccess.CurrentResolution.x > 0)
            {
                if (InitializeCameraIntrinsics())
                {
                    camMatrixInitialized = true;
                    SLAMMR_Logger.LogDebug("Camera intrinsics initialized; pose estimation enabled.");
                }
            }
            else
            {
                if (Time.time > nextLogTime)
                {
                    SLAMMR_Logger.LogWarning("Waiting for passthrough camera to start playing before computing intrinsics...");
                    nextLogTime = Time.time + LOG_INTERVAL;
                }
                return;
            }
        }

        // Only solve on a freshly published VisionCore frame (not every Unity Update).
        if (!core.hasNewFrame || core.processedFrameId == lastConsumedFrameId)
            return;

        if (core.currentGrayscaleFrame == null || core.currentGrayscaleFrame.IsDisposed)
            return;

        lastConsumedFrameId = core.processedFrameId;
        core.hasNewFrame = false;

        if (useArUcoTracking)
            TrackArucoTargets();
        else
            TrackOrbTargets();
    }

    // ========================================================================
    // ARUCO PATH
    // ========================================================================
    private void TrackArucoTargets()
    {
        if (arucoDetector == null || referenceManager.runtimeDatabase.Count == 0)
            return;

        // Dispose previous corner mats before detectMarkers fills the lists again.
        DisposeMatList(arucoCorners);
        DisposeMatList(arucoRejected);
        arucoCorners.Clear();
        arucoRejected.Clear();
        if (arucoIds != null) arucoIds.Dispose();
        arucoIds = new Mat();

        arucoDetector.detectMarkers(core.currentGrayscaleFrame, arucoCorners, arucoIds, arucoRejected);

        int detected = arucoIds != null ? (int)arucoIds.total() : 0;
        if (Time.time > nextLogTime)
        {
            SLAMMR_Logger.LogDebug($"ArUco detect -> {detected} marker(s) (need match for {referenceManager.runtimeDatabase.Count} target(s))");
            nextLogTime = Time.time + LOG_INTERVAL;
            // #region agent log
            int firstId = detected > 0 ? ReadMarkerId(0) : -1;
            AgentDebugLog.Write("A", "SLAMMR_ImageTracker.TrackArucoTargets", "aruco_detect",
                $"{{\"detected\":{detected},\"firstId\":{firstId},\"expectedId\":{expectedMarkerId},\"dict\":{(int)arucoDictionary},\"targets\":{referenceManager.runtimeDatabase.Count}}}");
            // #endregion
        }

        // Pair the first matching detection to each runtime target (single UCO in this project).
        SLAMMR_ReferenceManager.RuntimeTrackable target = referenceManager.runtimeDatabase[0];
        int matchedCornerIndex = FindMatchingMarkerIndex(detected);

        if (matchedCornerIndex < 0)
        {
            if (target.isCurrentlyTracking)
            {
                target.isCurrentlyTracking = false;
                ResetTargetTracking(target);
                OnAnyTargetLost?.Invoke();
                SLAMMR_Logger.LogWarning($"ArUco LOST: {target.targetName}");
                // #region agent log
                AgentDebugLog.Write("A", "SLAMMR_ImageTracker.TrackArucoTargets", "aruco_lost",
                    $"{{\"detected\":{detected},\"expectedId\":{expectedMarkerId}}}");
                // #endregion
            }
            return;
        }

        if (!target.isCurrentlyTracking)
        {
            target.isCurrentlyTracking = true;
            SLAMMR_Logger.LogDebug($"ArUco MATCH: {target.targetName} id={ReadMarkerId(matchedCornerIndex)}");
            // #region agent log
            AgentDebugLog.Write("A,C", "SLAMMR_ImageTracker.TrackArucoTargets", "aruco_match",
                $"{{\"id\":{ReadMarkerId(matchedCornerIndex)},\"sideM\":{Mathf.Max(target.physicalWidthMeters, target.physicalHeightMeters):F4},\"name\":\"{target.targetName}\"}}");
            // #endregion
        }

        float side = Mathf.Max(target.physicalWidthMeters, target.physicalHeightMeters);
        // OpenCV ArUco corner order: TL, TR, BR, BL in marker local coords (Y up on marker plane).
        using (MatOfPoint3f objPoints = new MatOfPoint3f(
            new Point3(-side * 0.5f, side * 0.5f, 0),
            new Point3(side * 0.5f, side * 0.5f, 0),
            new Point3(side * 0.5f, -side * 0.5f, 0),
            new Point3(-side * 0.5f, -side * 0.5f, 0)))
        using (Mat corner4x1 = arucoCorners[matchedCornerIndex].reshape(2, 4))
        using (MatOfPoint2f imgPoints = new MatOfPoint2f(corner4x1))
        {
            SolveAndApplyPose(objPoints, imgPoints, target, useSquareIppe: true);
        }
    }

    private int FindMatchingMarkerIndex(int detectedCount)
    {
        if (detectedCount <= 0 || arucoCorners == null || arucoCorners.Count == 0)
            return -1;

        for (int i = 0; i < detectedCount && i < arucoCorners.Count; i++)
        {
            int id = ReadMarkerId(i);
            if (expectedMarkerId < 0 || id == expectedMarkerId)
                return i;
        }
        return -1;
    }

    private int ReadMarkerId(int index)
    {
        if (arucoIds == null || arucoIds.empty() || index < 0 || index >= arucoIds.total())
            return -1;
        return (int)arucoIds.get(index, 0)[0];
    }

    // ========================================================================
    // ORB PATH (legacy)
    // ========================================================================
    private void TrackOrbTargets()
    {
        if (core.currentDescriptors == null || core.currentDescriptors.empty())
        {
            if (Time.time > nextLogTime)
            {
                SLAMMR_Logger.LogWarning("ORB pipeline stalled: currentDescriptors empty.");
                nextLogTime = Time.time + LOG_INTERVAL;
            }
            return;
        }

        foreach (var target in referenceManager.runtimeDatabase)
            MatchAndTrackTargetOrb(target);
    }

    private void MatchAndTrackTargetOrb(SLAMMR_ReferenceManager.RuntimeTrackable target)
    {
        int liveFeatureCount = core.currentKeypoints != null ? core.currentKeypoints.rows() : 0;
        int referenceFeatureCount = target.keypoints != null ? target.keypoints.rows() : 0;

        if (target.descriptors == null || target.descriptors.empty())
            return;

        MatOfDMatch matches = new MatOfDMatch();
        matcher.match(core.currentDescriptors, target.descriptors, matches);
        DMatch[] allMatches = matches.toArray();
        matches.Dispose();

        List<DMatch> goodMatches = new List<DMatch>();
        foreach (DMatch m in allMatches)
        {
            if (m.distance <= matchThreshold) goodMatches.Add(m);
        }

        if (Time.time > nextLogTime)
        {
            SLAMMR_Logger.LogDebug($"ORB Check -> [{target.targetName}] Live: {liveFeatureCount} | Ref: {referenceFeatureCount} | Good: {goodMatches.Count}");
            nextLogTime = Time.time + LOG_INTERVAL;
        }

        if (goodMatches.Count >= minimumGoodMatches)
        {
            if (!target.isCurrentlyTracking)
            {
                target.isCurrentlyTracking = true;
                SLAMMR_Logger.LogDebug($"ORB MATCH: {target.targetName} ({goodMatches.Count})");
            }
            CalculateOrbPose(goodMatches, target);
        }
        else if (target.isCurrentlyTracking)
        {
            target.isCurrentlyTracking = false;
            ResetTargetTracking(target);
            OnAnyTargetLost?.Invoke();
            SLAMMR_Logger.LogWarning($"ORB LOST: {target.targetName}");
        }
    }

    private void CalculateOrbPose(List<DMatch> goodMatches, SLAMMR_ReferenceManager.RuntimeTrackable target)
    {
        if (camMatrix == null || distCoeffs == null) return;
        if (target.texture == null) return;

        var refKeys = target.keypoints.toList();
        var camKeys = core.currentKeypoints.toList();

        List<Point3> objPointsList = new List<Point3>();
        List<Point> imgPointsList = new List<Point>();

        foreach (DMatch m in goodMatches)
        {
            if (m.trainIdx < 0 || m.trainIdx >= refKeys.Count || m.queryIdx < 0 || m.queryIdx >= camKeys.Count)
                continue;

            Point refPt = refKeys[m.trainIdx].pt;
            Point camPt = camKeys[m.queryIdx].pt;

            float x = (float)((refPt.x - target.texture.width / 2.0) / target.texture.width) * target.physicalWidthMeters;
            float y = (float)-((refPt.y - target.texture.height / 2.0) / target.texture.height) * target.physicalHeightMeters;

            objPointsList.Add(new Point3(x, y, 0));
            imgPointsList.Add(camPt);
        }

        if (objPointsList.Count < 4) return;

        using (MatOfPoint3f objPoints = new MatOfPoint3f(objPointsList.ToArray()))
        using (MatOfPoint2f imgPoints = new MatOfPoint2f(imgPointsList.ToArray()))
        {
            SolveAndApplyPose(objPoints, imgPoints, target, useSquareIppe: false);
        }
    }

    // ========================================================================
    // SHARED POSE SOLVE + WORLD APPLY
    // ========================================================================
    private void SolveAndApplyPose(MatOfPoint3f objPoints, MatOfPoint2f imgPoints,
        SLAMMR_ReferenceManager.RuntimeTrackable target, bool useSquareIppe)
    {
        if (camMatrix == null || distCoeffs == null) return;

        bool useGuess = target.hasValidPose;

        void RejectFrame(string reason)
        {
            target.consecutiveRejects++;
            if (Time.time > nextPoseLogTime)
            {
                SLAMMR_Logger.LogWarning($"Reject pose [{target.targetName}]: {reason} (reject #{target.consecutiveRejects})");
                nextPoseLogTime = Time.time + LOG_INTERVAL;
            }
            if (target.consecutiveRejects >= rejectsBeforeRelock)
            {
                target.hasValidPose = false;
                target.consecutiveRejects = 0;
                SLAMMR_Logger.LogWarning($"Re-locking [{target.targetName}] after {rejectsBeforeRelock} consecutive rejects.");
            }
        }

        using (Mat rvec = new Mat(3, 1, CvType.CV_64FC1))
        using (Mat tvec = new Mat(3, 1, CvType.CV_64FC1))
        {
            if (useGuess)
            {
                rvec.put(0, 0, target.lastRvec[0], target.lastRvec[1], target.lastRvec[2]);
                tvec.put(0, 0, target.lastTvec[0], target.lastTvec[1], target.lastTvec[2]);
            }

            bool poseFound;
            try
            {
                if (useGuess)
                {
                    poseFound = Calib3d.solvePnP(objPoints, imgPoints, camMatrix, distCoeffs, rvec, tvec, true, Calib3d.SOLVEPNP_ITERATIVE);
                }
                else if (useSquareIppe)
                {
                    poseFound = Calib3d.solvePnP(objPoints, imgPoints, camMatrix, distCoeffs, rvec, tvec, false, Calib3d.SOLVEPNP_IPPE_SQUARE);
                }
                else
                {
                    poseFound = SolvePlanarLowestError(objPoints, imgPoints, rvec, tvec);
                }
            }
            catch (System.Exception e)
            {
                try
                {
                    poseFound = Calib3d.solvePnP(objPoints, imgPoints, camMatrix, distCoeffs, rvec, tvec, false, Calib3d.SOLVEPNP_IPPE);
                }
                catch (System.Exception e2)
                {
                    if (Time.time > nextPoseLogTime)
                    {
                        SLAMMR_Logger.LogError($"solvePnP threw for [{target.targetName}]: {e.Message} / {e2.Message}");
                        nextPoseLogTime = Time.time + LOG_INTERVAL;
                    }
                    RejectFrame("solver exception");
                    return;
                }
            }

            if (!poseFound)
            {
                RejectFrame("solver returned false");
                return;
            }

            // Reprojection gate
            double meanError = 0.0;
            int counted = 0;
            using (MatOfPoint2f projected = new MatOfPoint2f())
            {
                Calib3d.projectPoints(objPoints, rvec, tvec, camMatrix, distCoeffs, projected);
                Point[] proj = projected.toArray();
                Point[] obs = imgPoints.toArray();
                int n = Mathf.Min(proj.Length, obs.Length);
                for (int i = 0; i < n; i++)
                {
                    double dx = proj[i].x - obs[i].x;
                    double dy = proj[i].y - obs[i].y;
                    meanError += System.Math.Sqrt(dx * dx + dy * dy);
                    counted++;
                }
            }
            if (counted > 0) meanError /= counted;

            if (meanError > maxReprojectionError)
            {
                RejectFrame($"reproj {meanError:F2}px > {maxReprojectionError:F2}px");
                // #region agent log
                AgentDebugLog.Write("B,E", "SLAMMR_ImageTracker.SolveAndApplyPose", "reject_reproj",
                    $"{{\"reproj\":{meanError:F3},\"max\":{maxReprojectionError:F2},\"target\":\"{target.targetName}\"}}");
                // #endregion
                return;
            }

            if (!useSquareIppe && counted < minInliers)
            {
                RejectFrame($"too few points ({counted} < {minInliers})");
                return;
            }

            double[] rData = new double[3];
            double[] tData = new double[3];
            rvec.get(0, 0, rData);
            tvec.get(0, 0, tData);

            OpenCVARUtils.PoseData poseData = OpenCVARUtils.ConvertRvecTvecToPoseData(rData, tData);
            Matrix4x4 localMatrix = OpenCVARUtils.ConvertPoseDataToMatrix(ref poseData, true);
            Vector3 localTranslation = localMatrix.GetColumn(3);
            Quaternion localRotation = localMatrix.rotation;

            if (localTranslation.z <= 0f || localTranslation.magnitude > 20f || float.IsNaN(localTranslation.x))
            {
                RejectFrame($"implausible localPos={localTranslation}");
                // #region agent log
                AgentDebugLog.Write("D", "SLAMMR_ImageTracker.SolveAndApplyPose", "reject_implausible",
                    $"{{\"local\":[{localTranslation.x:F3},{localTranslation.y:F3},{localTranslation.z:F3}],\"tvec\":[{tData[0]:F3},{tData[1]:F3},{tData[2]:F3}]}}");
                // #endregion
                return;
            }

            Pose headsetPose = core.currentCameraPose;
            Vector3 finalWorldPosition = headsetPose.position + (headsetPose.rotation * localTranslation);
            Quaternion finalWorldRotation = headsetPose.rotation * localRotation;

            if (target.hasValidPose && Vector3.Distance(finalWorldPosition, target.smoothedPosition) > maxPositionJumpMeters)
            {
                RejectFrame($"jump {Vector3.Distance(finalWorldPosition, target.smoothedPosition):F2}m > {maxPositionJumpMeters:F2}m");
                // #region agent log
                AgentDebugLog.Write("D", "SLAMMR_ImageTracker.SolveAndApplyPose", "reject_jump",
                    $"{{\"jump\":{Vector3.Distance(finalWorldPosition, target.smoothedPosition):F3},\"world\":[{finalWorldPosition.x:F3},{finalWorldPosition.y:F3},{finalWorldPosition.z:F3}]}}");
                // #endregion
                return;
            }

            target.consecutiveRejects = 0;
            target.lastRvec = rData;
            target.lastTvec = tData;

            bool firstLock = !target.hasValidPose;
            if (firstLock)
            {
                target.hasValidPose = true;
                target.smoothedPosition = finalWorldPosition;
                target.smoothedRotation = finalWorldRotation;
                target.trackedAnchor.SetActive(true);
                EnsureDebugVisual(target);
                OnAnyTargetFound?.Invoke();
                SLAMMR_Logger.LogDebug($"POSE LOCK [{target.targetName}] reproj={meanError:F2}px dist={localTranslation.magnitude:F2}m worldPos={finalWorldPosition}");
                // #region agent log
                AgentDebugLog.Write("B,C,D", "SLAMMR_ImageTracker.SolveAndApplyPose", "pose_lock",
                    $"{{\"reproj\":{meanError:F3},\"dist\":{localTranslation.magnitude:F3},\"local\":[{localTranslation.x:F3},{localTranslation.y:F3},{localTranslation.z:F3}],\"world\":[{finalWorldPosition.x:F3},{finalWorldPosition.y:F3},{finalWorldPosition.z:F3}],\"cam\":[{headsetPose.position.x:F3},{headsetPose.position.y:F3},{headsetPose.position.z:F3}],\"sideM\":{Mathf.Max(target.physicalWidthMeters, target.physicalHeightMeters):F4}}}");
                // #endregion
            }
            else
            {
                target.smoothedPosition = Vector3.Lerp(target.smoothedPosition, finalWorldPosition, Time.deltaTime * positionSmoothing);
                target.smoothedRotation = Quaternion.Slerp(target.smoothedRotation, finalWorldRotation, Time.deltaTime * rotationSmoothing);
                if (Time.time > nextPoseLogTime)
                {
                    // #region agent log
                    float delta = Vector3.Distance(finalWorldPosition, target.smoothedPosition);
                    AgentDebugLog.Write("B,D", "SLAMMR_ImageTracker.SolveAndApplyPose", "pose_update",
                        $"{{\"reproj\":{meanError:F3},\"dist\":{localTranslation.magnitude:F3},\"deltaSmooth\":{delta:F4},\"world\":[{finalWorldPosition.x:F3},{finalWorldPosition.y:F3},{finalWorldPosition.z:F3}]}}");
                    // #endregion
                }
            }

            if (Time.time > nextPoseLogTime)
            {
                SLAMMR_Logger.LogDebug($"POSE [{target.targetName}] reproj={meanError:F2}px dist={localTranslation.magnitude:F2}m worldPos={target.smoothedPosition}");
                nextPoseLogTime = Time.time + LOG_INTERVAL;
            }

            UpdateDebugLabel(target, localTranslation.magnitude);
            target.trackedAnchor.transform.position = target.smoothedPosition;
            target.trackedAnchor.transform.rotation = target.smoothedRotation;
        }
    }

    private bool SolvePlanarLowestError(MatOfPoint3f objPoints, MatOfPoint2f imgPoints, Mat rvec, Mat tvec)
    {
        List<Mat> rvecs = new List<Mat>();
        List<Mat> tvecs = new List<Mat>();
        try
        {
            int solutions = Calib3d.solvePnPGeneric(objPoints, imgPoints, camMatrix, distCoeffs,
                                                     rvecs, tvecs, false, Calib3d.SOLVEPNP_IPPE);

            bool found = false;
            double bestError = double.MaxValue;
            double[] bestR = new double[3];
            double[] bestT = new double[3];
            Point[] obs = imgPoints.toArray();

            for (int s = 0; s < solutions && s < rvecs.Count && s < tvecs.Count; s++)
            {
                double err;
                using (MatOfPoint2f projected = new MatOfPoint2f())
                {
                    Calib3d.projectPoints(objPoints, rvecs[s], tvecs[s], camMatrix, distCoeffs, projected);
                    Point[] proj = projected.toArray();
                    int n = Mathf.Min(proj.Length, obs.Length);
                    double sum = 0.0;
                    for (int i = 0; i < n; i++)
                    {
                        double dx = proj[i].x - obs[i].x;
                        double dy = proj[i].y - obs[i].y;
                        sum += System.Math.Sqrt(dx * dx + dy * dy);
                    }
                    err = n > 0 ? sum / n : double.MaxValue;
                }

                if (err < bestError)
                {
                    bestError = err;
                    rvecs[s].get(0, 0, bestR);
                    tvecs[s].get(0, 0, bestT);
                    found = true;
                }
            }

            if (found)
            {
                rvec.put(0, 0, bestR[0], bestR[1], bestR[2]);
                tvec.put(0, 0, bestT[0], bestT[1], bestT[2]);
            }
            return found;
        }
        finally
        {
            foreach (var m in rvecs) m.Dispose();
            foreach (var m in tvecs) m.Dispose();
        }
    }

    private void ResetTargetTracking(SLAMMR_ReferenceManager.RuntimeTrackable target)
    {
        target.hasValidPose = false;
        target.consecutiveRejects = 0;
        if (target.trackedAnchor != null) target.trackedAnchor.SetActive(false);
    }

    private static void DisposeMatList(List<Mat> mats)
    {
        if (mats == null) return;
        foreach (var m in mats)
        {
            if (m != null && !m.IsDisposed) m.Dispose();
        }
    }

    // ========================================================================
    // DEBUG VISUALIZATION
    // ========================================================================
    private void SpawnBootTestMarker()
    {
        Vector3 pos;
        Quaternion rot;
        Camera cam = Camera.main;
        if (cam != null)
        {
            pos = cam.transform.position + cam.transform.forward * 0.5f;
            rot = cam.transform.rotation;
        }
        else
        {
            Pose camPose = core.visionStream.latestData.cameraPose;
            pos = camPose.position + camPose.rotation * (Vector3.forward * 0.5f);
            rot = camPose.rotation;
        }

        GameObject cube = GameObject.CreatePrimitive(PrimitiveType.Cube);
        cube.name = "SLAMMR_BootTestMarker";
        StripCollider(cube);
        cube.transform.position = pos;
        cube.transform.rotation = rot;
        cube.transform.localScale = Vector3.one * 0.1f;
        SetMaterialColor(cube, Color.magenta);
        SLAMMR_Logger.LogDebug("BOOT TEST: spawned magenta cube 0.5m ahead.");
    }

    private void EnsureDebugVisual(SLAMMR_ReferenceManager.RuntimeTrackable target)
    {
        if (!showDebugVisual || target.trackedAnchor == null) return;
        if (target.trackedAnchor.transform.Find(DEBUG_VISUAL_NAME) != null) return;

        float w = Mathf.Max(0.01f, target.physicalWidthMeters);
        float h = Mathf.Max(0.01f, target.physicalHeightMeters);

        GameObject root = new GameObject(DEBUG_VISUAL_NAME);
        root.transform.SetParent(target.trackedAnchor.transform, false);

        GameObject plane = GameObject.CreatePrimitive(PrimitiveType.Cube);
        plane.name = "MarkerPlane";
        StripCollider(plane);
        plane.transform.SetParent(root.transform, false);
        plane.transform.localScale = new Vector3(w, h, 0.005f);
        SetMaterialColor(plane, new Color(0f, 1f, 0.4f, 1f));

        CreateAxis(root.transform, Vector3.right, Color.red, w);
        CreateAxis(root.transform, Vector3.up, Color.green, h);
        CreateAxis(root.transform, Vector3.forward, Color.blue, Mathf.Max(w, h));

        GameObject textGo = new GameObject("DistanceLabel");
        textGo.transform.SetParent(root.transform, false);
        textGo.transform.localPosition = new Vector3(0f, h * 0.5f + 0.03f, 0f);
        textGo.transform.localScale = Vector3.one * 0.005f;
        TextMesh tm = textGo.AddComponent<TextMesh>();
        tm.text = target.targetName;
        tm.anchor = TextAnchor.LowerCenter;
        tm.alignment = TextAlignment.Center;
        tm.fontSize = 64;
        tm.characterSize = 1f;
        tm.color = Color.white;
        try
        {
            Font f = Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
            if (f != null)
            {
                tm.font = f;
                var mr = textGo.GetComponent<MeshRenderer>();
                if (mr != null) mr.sharedMaterial = f.material;
            }
        }
        catch (System.Exception e)
        {
            SLAMMR_Logger.LogWarning($"Debug label font unavailable: {e.Message}");
        }

        debugLabels[target] = tm;
    }

    private void CreateAxis(Transform parent, Vector3 dir, Color color, float length)
    {
        const float thickness = 0.004f;
        GameObject axis = GameObject.CreatePrimitive(PrimitiveType.Cube);
        axis.name = "Axis";
        StripCollider(axis);
        axis.transform.SetParent(parent, false);
        axis.transform.localScale = new Vector3(
            dir == Vector3.right ? length : thickness,
            dir == Vector3.up ? length : thickness,
            dir == Vector3.forward ? length : thickness);
        axis.transform.localPosition = dir * (length * 0.5f);
        SetMaterialColor(axis, color);
    }

    private void UpdateDebugLabel(SLAMMR_ReferenceManager.RuntimeTrackable target, float distanceMeters)
    {
        if (!showDebugVisual) return;
        if (debugLabels.TryGetValue(target, out TextMesh tm) && tm != null)
        {
            tm.text = $"{target.targetName}\n{distanceMeters:F2} m";
            if (Camera.main != null)
            {
                tm.transform.rotation = Quaternion.LookRotation(
                    tm.transform.position - Camera.main.transform.position, Vector3.up);
            }
        }
    }

    private static void StripCollider(GameObject go)
    {
        var col = go.GetComponent<Collider>();
        if (col != null) Destroy(col);
    }

    private static void SetMaterialColor(GameObject go, Color color)
    {
        var rend = go.GetComponent<Renderer>();
        if (rend == null) return;

        Shader shader = Shader.Find("Universal Render Pipeline/Unlit");
        if (shader == null) shader = Shader.Find("Unlit/Color");
        if (shader == null) shader = Shader.Find("Sprites/Default");

        Material mat = new Material(shader);
        if (mat.HasProperty("_BaseColor")) mat.SetColor("_BaseColor", color);
        if (mat.HasProperty("_Color")) mat.SetColor("_Color", color);
        rend.material = mat;
    }

    void OnDestroy()
    {
        if (matcher != null) matcher.Dispose();
        if (camMatrix != null) camMatrix.Dispose();
        if (distCoeffs != null) distCoeffs.Dispose();
        if (arucoDetector != null) arucoDetector.Dispose();
        if (arucoDict != null) arucoDict.Dispose();
        if (arucoIds != null) arucoIds.Dispose();
        DisposeMatList(arucoCorners);
        DisposeMatList(arucoRejected);
    }
}

// #region agent log
public static class AgentDebugLog
{
    private const string SessionId = "5a48a1";
    private const string Endpoint = "http://127.0.0.1:7428/ingest/4b81c376-f1c7-4936-ac44-43a98425e9fa";
    private const string FileName = "debug-5a48a1.log";
#if UNITY_EDITOR
    private static readonly string EditorLogPath = @"C:\Users\Julian\Unity Projects\SLAMMR\debug-5a48a1.log";
#endif
    private static bool wroteBoot;

    public static void Write(string hypothesisId, string location, string message, string dataJsonObject)
    {
        long ts = System.DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        string line = "{\"sessionId\":\"" + SessionId + "\",\"hypothesisId\":\"" + hypothesisId +
            "\",\"location\":\"" + location + "\",\"message\":\"" + message +
            "\",\"data\":" + dataJsonObject + ",\"timestamp\":" + ts + ",\"runId\":\"pre-fix\"}\n";

        // Always mirror to logcat (primary path when HTTP/file pull fails).
        SLAMMR_Logger.LogDebug("DBG " + message + " " + dataJsonObject);

        try
        {
#if UNITY_EDITOR
            File.AppendAllText(EditorLogPath, line);
#else
            string persistent = Path.Combine(Application.persistentDataPath, FileName);
            File.AppendAllText(persistent, line);
            // Public Download copy for easy: adb pull /sdcard/Download/debug-5a48a1.log
            string download = Path.Combine("/sdcard/Download", FileName);
            File.AppendAllText(download, line);
#endif
            if (!wroteBoot)
            {
                wroteBoot = true;
                SLAMMR_Logger.LogDebug("DBG log_paths persistent=" + Application.persistentDataPath + " download=/sdcard/Download/" + FileName);
            }
        }
        catch (System.Exception e)
        {
            SLAMMR_Logger.LogWarning("DBG file_write_failed " + e.Message);
        }

        try
        {
            var req = new UnityWebRequest(Endpoint, UnityWebRequest.kHttpVerbPOST);
            byte[] body = Encoding.UTF8.GetBytes(line.TrimEnd());
            req.uploadHandler = new UploadHandlerRaw(body);
            req.downloadHandler = new DownloadHandlerBuffer();
            req.SetRequestHeader("Content-Type", "application/json");
            req.SetRequestHeader("X-Debug-Session-Id", SessionId);
            req.SendWebRequest();
        }
        catch { /* ignore */ }
    }
}
// #endregion

public static class SLAMMR_Logger
{
    private const string TAG = "SLAMMR_CV";
    private static AndroidJavaClass logClass;

    static SLAMMR_Logger()
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        try
        {
            logClass = new AndroidJavaClass("android.util.Log");
        }
        catch (System.Exception e)
        {
            Debug.LogError($"[SLAMMR_Logger] Failed to link Android Java Log Class: {e.Message}");
        }
#endif
    }

    public static void LogDebug(string message)
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        logClass?.CallStatic<int>("d", TAG, message);
#else
        UnityEngine.Debug.Log($"<color=cyan>[{TAG}]</color> {message}");
#endif
    }

    public static void LogWarning(string message)
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        logClass?.CallStatic<int>("w", TAG, message);
#else
        UnityEngine.Debug.LogWarning($"[{TAG}] {message}");
#endif
    }

    public static void LogError(string message)
    {
#if UNITY_ANDROID && !UNITY_EDITOR
        logClass?.CallStatic<int>("e", TAG, message);
#else
        UnityEngine.Debug.LogError($"[{TAG}] {message}");
#endif
    }
}
