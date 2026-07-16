# SLAMMR Image Tracking

SLAMMR Image Tracking anchors 3D content to a printed fiducial (or legacy image target) on Meta Quest. It is a **custom OpenCV + Meta Passthrough Camera** pipeline — not Unity AR Foundation’s `ARTrackedImageManager`.

**What it does**

1. Reads Meta passthrough camera frames
2. Detects an ArUco marker (default) or matches ORB features (legacy)
3. Solves 6DOF pose with camera intrinsics
4. Places a Unity `trackedAnchor` GameObject in world space

**Default project wiring**

| Piece | Location |
|-------|----------|
| Scene | [`Assets/Scenes/Main.unity`](../Assets/Scenes/Main.unity) |
| Prefab | [`Assets/Prefabs/SLAMMR_Core.prefab`](../Assets/Prefabs/SLAMMR_Core.prefab) |
| Marker texture | [`Assets/Samples/Images/SLAMMRUCO.png`](../Assets/Samples/Images/SLAMMRUCO.png) |
| Tracked content | Scene object `SampleCube` (physical pairing **0.1 m × 0.1 m**) |

> Note: Main also contains a `TrackerAnchor` object. It is **not** the wired `trackedAnchor`; the pairing points at `SampleCube`.

---

## Prerequisites

| Requirement | Detail |
|-------------|--------|
| Hardware | Meta Quest with passthrough camera API support |
| Platform | Android build; Min SDK **32** (Project Settings) |
| Meta packages | `com.meta.xr.sdk.core` / `com.meta.xr.mrutilitykit` **201.0.0** |
| Vision library | OpenCV for Unity under [`Assets/OpenCVForUnity`](../Assets/OpenCVForUnity) |
| XR runtime | OpenXR (`com.unity.xr.openxr`); AR Foundation is installed but **not** used for live detection |
| Scene Building Blocks | `[BuildingBlock] Camera Rig`, `[BuildingBlock] Passthrough`, `[BuildingBlock] Passthrough Camera Access` (Main requests **1280×960**) |
| Permission | Runtime `horizonos.permission.HEADSET_CAMERA` (requested in `SLAMMR_PassthroughStream.Start`); Main also enables `requestPassthroughCameraAccessPermissionOnStartup` |
| Meta config | [`Assets/Oculus/OculusProjectConfig.asset`](../Assets/Oculus/OculusProjectConfig.asset) — passthrough camera access enabled |
| Prefab | `SLAMMR_Core` with all four pipeline components on one GameObject |
| Sample marker | Print **SLAMMRUCO** at the physical size on the pairing (Main: **0.1 m** square); dictionary **DICT_4X4_50** |

### About AR Foundation / XR reference libraries

`com.unity.xr.arfoundation` and assets such as [`Assets/Samples/XR/SLAMMRReferenceImageLibrary.asset`](../Assets/Samples/XR/SLAMMRReferenceImageLibrary.asset) may appear in the project. Runtime tracking does **not** go through `ARTrackedImageManager` / `XRTrackedImage`. Detection and pose come from OpenCV ArUco (or ORB). The `nativeImageLibrary` field on `SLAMMR_ReferenceManager` is optional metadata and is unused by the tracking loop.

---

## New-scene setup checklist

1. Add Meta Building Blocks: **Camera Rig**, **Passthrough**, and **Passthrough Camera Access**.
2. Instantiate [`SLAMMR_Core`](../Assets/Prefabs/SLAMMR_Core.prefab).
3. On `SLAMMR_PassthroughStream`, assign `PassthroughCameraAccess` (or leave null to auto-find the first one in the scene).
4. Wire references if they are not on the same GameObject:
   - `SLAMMR_VisionCore.visionStream` → passthrough stream
   - `SLAMMR_ImageTracker` → `core` + `referenceManager`  
   (When all four scripts sit on `SLAMMR_Core`, `Start` can resolve co-located components automatically.)
5. Create a content GameObject (Main uses `SampleCube`). Add an entry under `SLAMMR_ReferenceManager.anchorPairings`:
   - `imageName` (e.g. `SLAMMRUCO`)
   - `trackedAnchor` → that GameObject
   - `physicalWidthMeters` / `physicalHeightMeters` matching the printed size
   - `trackingTexture` — required for ORB; optional for ArUco (texture must be **Read/Write Enabled** if used for ORB)
6. Leave ArUco mode on (`useArUcoTracking = true`), set dictionary / expected ID to match the printed marker.
7. Build to device and grant headset camera permission when prompted.

---

## Pipeline architecture

Execution order matters so pose and pixels stay matched:

| Component | `DefaultExecutionOrder` |
|-----------|-------------------------|
| `SLAMMR_VisionCore` | **-10** |
| `SLAMMR_PassthroughStream` / `SLAMMR_ReferenceManager` | default (0) |
| `SLAMMR_ImageTracker` | **+10** |

```mermaid
flowchart LR
  PCA[PassthroughCameraAccess] --> PS[SLAMMR_PassthroughStream]
  PS -->|grayscale + cameraPose| VC[SLAMMR_VisionCore]
  RM[SLAMMR_ReferenceManager] --> IT[SLAMMR_ImageTracker]
  VC -->|hasNewFrame + gray + pose| IT
  IT -->|SetActive + transform| Anchor[trackedAnchor]
```

### Frame gate

1. **PassthroughStream** fills `latestData` and sets `hasNewData = true` at `processingFPS`.
2. **VisionCore** consumes once per new package, copies `currentGrayscaleFrame` + `currentCameraPose`, increments `processedFrameId`, and sets `hasNewFrame = true`. It then clears `hasNewData`.
3. **ImageTracker** only runs pose solve when `hasNewFrame` is true **and** `processedFrameId` differs from the last consumed id. It then clears `hasNewFrame`.

Always use VisionCore’s published frame/pose inside the tracker — not `visionStream.latestData` — so the solve uses the same package the core just processed.

---

## Script reference

### `SLAMMR_PassthroughStream`

**File:** [`Assets/Scripts/SLAMMR_PassthroughStream.cs`](../Assets/Scripts/SLAMMR_PassthroughStream.cs)

Pulls frames from Meta’s `PassthroughCameraAccess`, converts them to OpenCV grayscale, and packages each frame with the physical camera lens pose.

| Field | Default | Purpose |
|-------|---------|---------|
| `cameraAccess` | (scene assign / auto-find) | Meta passthrough camera component |
| `processingFPS` | `15` | Target OpenCV processing rate (sweet spot for Quest 3) |
| `flipFrameVertical` | `true` | Flip grayscale so row origin matches OpenCV / reference convention (top-left). If the anchor looks vertically mirrored or sits above the marker, toggle this |

**Behavior**

- On `Start`, requests `horizonos.permission.HEADSET_CAMERA` if not already granted.
- Finds `PassthroughCameraAccess` via serialized reference or `FindFirstObjectByType`.
- Coroutine loop: wait → read `GetColors()` + `GetCameraPose()` → wrap RGBA as `Mat` → convert to gray → optional vertical flip → dispose previous gray Mat → publish `VisionDataPackage` and set `hasNewData`.

**`VisionDataPackage`**

| Member | Meaning |
|--------|---------|
| `grayscaleFrame` | OpenCV `Mat` (CV_8UC1) for this sample |
| `cameraPose` | Pose of the physical camera lens |
| `timestamp` | `Time.time` when packaged |

---

### `SLAMMR_VisionCore`

**File:** [`Assets/Scripts/SLAMMR_VisionCore.cs`](../Assets/Scripts/SLAMMR_VisionCore.cs)

Consumes stream packages and publishes a single “current” frame for the tracker. Optionally runs ORB feature extraction.

| Field | Default | Purpose |
|-------|---------|---------|
| `visionStream` | co-located / assign | Source passthrough stream |
| `extractOrbFeatures` | `false` | When true, detect ORB keypoints/descriptors each frame. ImageTracker sets this to `!useArUcoTracking` on Start |
| `orbFeatureCount` | `1500` | Max ORB features when extraction is enabled |

**Published state (read by ImageTracker)**

| Member | Purpose |
|--------|---------|
| `currentGrayscaleFrame` | Gray Mat for the package just consumed |
| `currentCameraPose` | Matching camera lens pose |
| `currentFrameTimestamp` | Matching timestamp |
| `hasNewFrame` | Gate: true until ImageTracker consumes |
| `processedFrameId` | Monotonic id for that package |
| `orbDetector` / `currentKeypoints` / `currentDescriptors` | ORB path only |

---

### `SLAMMR_ReferenceManager`

**File:** [`Assets/Scripts/SLAMMR_ReferenceManager.cs`](../Assets/Scripts/SLAMMR_ReferenceManager.cs)

Maps designer-authored pairings to a runtime trackable database (physical size + content anchor).

#### Inspector: `AnchorPairing`

| Field | Purpose |
|-------|---------|
| `imageName` | Display / log name (e.g. `SLAMMRUCO`) |
| `trackingTexture` | Reference image for ORB; unused for ArUco feature extract |
| `trackedAnchor` | GameObject activated and posed when tracking locks |
| `physicalWidthMeters` | Printed marker width in meters (required for correct scale) |
| `physicalHeightMeters` | Printed marker height in meters |

#### Other fields

| Field | Purpose |
|-------|---------|
| `nativeImageLibrary` | Optional `XRReferenceImageLibrary` — **not read** by the runtime tracking loop |
| `runtimeDatabase` | Built at runtime (`HideInInspector`); list of `RuntimeTrackable` |

#### Initialization APIs

| Method | When | What it does |
|--------|------|--------------|
| `InitializeAnchorsOnly()` | ArUco mode | Registers pairings without ORB; hides each `trackedAnchor` |
| `InitializeDatabase(ORB)` | ORB mode | Converts each `trackingTexture` to gray, runs `detectAndCompute`, caches descriptors/keypoints |

#### `RuntimeTrackable` (runtime state)

Includes name, texture, anchor, physical size, descriptors/keypoints (ORB), `isCurrentlyTracking`, and temporal pose fields used by ImageTracker: `hasValidPose`, `lastRvec` / `lastTvec`, `smoothedPosition` / `smoothedRotation`, `consecutiveRejects`.

---

### `SLAMMR_ImageTracker`

**File:** [`Assets/Scripts/SLAMMR_ImageTracker.cs`](../Assets/Scripts/SLAMMR_ImageTracker.cs)

Main tracker: initializes detector/matcher, builds camera matrix from Meta intrinsics, detects/matches, solves PnP, gates bad poses, smooths, and drives the anchor.

#### Core references

| Field | Purpose |
|-------|---------|
| `core` | `SLAMMR_VisionCore` |
| `referenceManager` | `SLAMMR_ReferenceManager` |

#### Tracking mode

| Field | Default | Purpose |
|-------|---------|---------|
| `useArUcoTracking` | `true` | ArUco path (recommended). When false, uses legacy ORB |
| `arucoDictionary` | `DICT_4X4_50` | Must match the printed marker dictionary |
| `expectedMarkerId` | `-1` | Specific ArUco ID, or `-1` to accept any ID in the dictionary |

#### ORB settings (legacy; only when `useArUcoTracking` is false)

| Field | Default | Purpose |
|-------|---------|---------|
| `matchThreshold` | `64` | Max Hamming distance for a “good” match |
| `minimumGoodMatches` | `15` | Matches required to start/keep tracking |

#### Pose stabilization

| Field | Default | Purpose |
|-------|---------|---------|
| `maxReprojectionError` | `5` | Max mean reprojection error (pixels) to accept a pose |
| `minInliers` | `6` | Min points for ORB poses (ArUco uses 4 corners) |
| `maxPositionJumpMeters` | `0.4` | Reject world-position jumps larger than this vs smoothed pose |
| `rejectsBeforeRelock` | `10` | Consecutive rejects before clearing lock and re-solving from scratch |
| `positionSmoothing` | `8` | Lerp speed toward new world position |
| `rotationSmoothing` | `8` | Slerp speed toward new world rotation |

#### Events and debug

| Field | Purpose |
|-------|---------|
| `OnAnyTargetFound` | Fired on first successful pose lock |
| `OnAnyTargetLost` | Fired when tracking is lost |
| `showDebugVisual` | Green marker plane, RGB axes, distance label under the anchor |
| `spawnBootTestMarker` | Spawns a magenta 10 cm cube 0.5 m ahead (visibility / camera check) |

#### Intrinsics

When the passthrough camera is playing, ImageTracker builds an OpenCV camera matrix from Meta sensor intrinsics, accounting for center-crop to the current resolution and flipping principal-point `cy` when `flipFrameVertical` is on. If sensor intrinsics are unavailable, it falls back to a ~96° FOV estimate.

#### Pose solve (shared)

1. ArUco: `SOLVEPNP_IPPE_SQUARE` on the four marker corners (object size from physical pairing).
2. ORB: planar PnP (`solvePnPGeneric` / IPPE), picking the lowest-reprojection solution.
3. With an existing lock, refine via iterative PnP using the previous `rvec`/`tvec` as a guess.
4. Reject if reprojection, inlier count, implausible local translation (e.g. behind camera / > 20 m / NaN), or world jump fails.
5. Convert OpenCV pose → Unity via `OpenCVARUtils`, transform by `core.currentCameraPose`, smooth, apply to `trackedAnchor`.

---

### Helpers in `SLAMMR_ImageTracker.cs`

#### `SLAMMR_Logger`

Static logger used across the CV stack.

- **Android device:** `android.util.Log` with tag **`SLAMMR_CV`**
- **Editor / other:** Unity `Debug.Log` / Warning / Error with a `[SLAMMR_CV]` prefix

Filter Logcat with: `adb logcat -s SLAMMR_CV`

#### `AgentDebugLog`

Temporary session instrumentation (JSON lines to a local file / optional HTTP ingest, mirrored to logcat). **Not** part of the product API — ignore for integration; rely on `SLAMMR_Logger` and UnityEvents instead.

---

## Tracking modes

### ArUco (recommended)

Enabled when `useArUcoTracking` is true (Main default).

1. VisionCore publishes grayscale only (ORB extract off).
2. ReferenceManager calls `InitializeAnchorsOnly()`.
3. ImageTracker runs `ArucoDetector.detectMarkers` on the gray frame.
4. The first detection matching `expectedMarkerId` (or any ID if `-1`) is paired to **`runtimeDatabase[0]`** — the current implementation is single-target oriented.
5. Object points are a square of side `max(physicalWidth, physicalHeight)` centered on the marker plane.
6. Pose is solved with `SOLVEPNP_IPPE_SQUARE`, then gated and smoothed.

**Dictionary:** SLAMMRUCO is authored for **DICT_4X4_50**. Keep inspector `arucoDictionary` in sync with the printed marker.

### ORB (legacy)

Set `useArUcoTracking` to false for general image targets (non-fiducial).

1. VisionCore extracts ORB features each frame.
2. ReferenceManager builds descriptor databases from each pairing’s `trackingTexture` (must be readable).
3. ImageTracker BF-matches live descriptors to each target; enough good matches → planar PnP.
4. Prefer high-contrast images with strong edge variation; empty descriptors log an error at init.

---

## Configuring targets

1. Select the `SLAMMR_Core` instance in the scene.
2. On **SLAMMR_ReferenceManager**, edit **Anchor Pairings**:
   - Set `imageName`, `trackedAnchor`, and physical size in **meters**.
   - For ORB, assign `trackingTexture` and ensure **Read/Write Enabled** in the Texture Import settings (the sample PNG already has `isReadable: 1`).
3. Parent any content you want to appear on the marker under the `trackedAnchor` GameObject (or use that object itself as content).
4. Anchors start **inactive** and are activated on first successful pose lock; they deactivate again on loss.

**Physical size must match the printed marker.** Wrong dimensions produce correct-looking detection with wrong depth/scale (content too close/far or wrong size).

---

## Tuning and troubleshooting

| Symptom | What to check |
|---------|----------------|
| Logs: waiting for passthrough / camera not playing | Grant `HEADSET_CAMERA`; confirm Passthrough Camera Access is in the scene and playing; check Oculus project config has passthrough camera enabled |
| No ArUco detections | Lighting, marker flatness, print quality; dictionary / ID mismatch; marker fully in view |
| Anchor vertically mirrored or offset in Y | Toggle `flipFrameVertical` on `SLAMMR_PassthroughStream`; pick the setting that minimizes logged reprojection error |
| Frequent `Reject pose … reproj` | Marker motion blur, extreme angle, wrong flip, or bad intrinsics; raise `maxReprojectionError` only as a last resort |
| `Reject pose … jump` / re-lock after N rejects | Sudden bad solves; check `maxPositionJumpMeters` and `rejectsBeforeRelock`; ensure physical size is correct |
| ORB: empty descriptors / stalled pipeline | Texture not readable; image too bland; raise feature count or use a higher-contrast target |
| Content scale wrong | Remeasure printed marker; update `physicalWidthMeters` / `physicalHeightMeters` |
| Need a camera visibility check | Enable `spawnBootTestMarker` once — magenta cube should appear ~0.5 m ahead |

**Useful log lines (tag `SLAMMR_CV`)**

- `ArUco tracking enabled` / `ORB image tracking enabled`
- `Camera Intrinsics Configured` / Meta crop intrinsics line
- `ArUco MATCH` / `ArUco LOST` / `POSE LOCK` / `POSE …`
- `Reject pose [name]: reproj|jump|implausible|…`

---

## Quick reference

### File map

| Asset | Role |
|-------|------|
| [`Assets/Scripts/SLAMMR_PassthroughStream.cs`](../Assets/Scripts/SLAMMR_PassthroughStream.cs) | Camera capture → grayscale packages |
| [`Assets/Scripts/SLAMMR_VisionCore.cs`](../Assets/Scripts/SLAMMR_VisionCore.cs) | Frame gate + optional ORB |
| [`Assets/Scripts/SLAMMR_ReferenceManager.cs`](../Assets/Scripts/SLAMMR_ReferenceManager.cs) | Target pairings → runtime DB |
| [`Assets/Scripts/SLAMMR_ImageTracker.cs`](../Assets/Scripts/SLAMMR_ImageTracker.cs) | Detect / match / PnP / anchor pose |
| [`Assets/Prefabs/SLAMMR_Core.prefab`](../Assets/Prefabs/SLAMMR_Core.prefab) | All four components bundled |
| [`Assets/Scenes/Main.unity`](../Assets/Scenes/Main.unity) | Reference scene |
| [`Assets/Samples/Images/SLAMMRUCO.png`](../Assets/Samples/Images/SLAMMRUCO.png) | Sample ArUco / reference texture |
| [`Assets/Samples/XR/SLAMMRReferenceImageLibrary.asset`](../Assets/Samples/XR/SLAMMRReferenceImageLibrary.asset) | Optional XR library asset (not used for live OpenCV tracking) |

### Main scene defaults

| Setting | Value |
|---------|-------|
| `useArUcoTracking` | `true` |
| `arucoDictionary` | `DICT_4X4_50` |
| `expectedMarkerId` | `-1` (any) |
| Pairing name | `SLAMMRUCO` |
| Physical size | `0.1` × `0.1` m |
| Tracked anchor | `SampleCube` |
| `processingFPS` | `15` |
| `flipFrameVertical` | `true` |
| `extractOrbFeatures` | `false` |
| `maxReprojectionError` | `5` |
| `showDebugVisual` | `true` |
| Passthrough Camera Access resolution | `1280 × 960` |
