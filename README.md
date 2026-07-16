# SLAMMR

SLAMMR is a Unity 6 mixed-reality project for Meta Quest that anchors 3D content to a printed fiducial using a custom **OpenCV + Meta Passthrough Camera** pipeline (not Unity AR Foundation image tracking). It streams headset camera frames, detects ArUco markers (with a legacy ORB image-target path), solves 6DOF pose with camera intrinsics, and places a tracked Unity object in world space.

The reference scene is [`Assets/Scenes/Main.unity`](Assets/Scenes/Main.unity), with the full stack on the [`SLAMMR_Core`](Assets/Prefabs/SLAMMR_Core.prefab) prefab and sample marker [`SLAMMRUCO`](Assets/Samples/Images/SLAMMRUCO.png). See [Docs/ImageTracking.md](Docs/ImageTracking.md) for setup, wiring, and troubleshooting.

## Requirements

| Requirement | Detail |
|-------------|--------|
| Unity | **6000.3.13f1** (Unity 6) |
| Hardware | Meta Quest with passthrough camera API support |
| Platform | Android build; Min SDK **32** |
| Permission | `horizonos.permission.HEADSET_CAMERA` (requested at runtime) |

## Dependencies

### Unity Package Manager ([Packages/manifest.json](Packages/manifest.json))

| Package | Version | Notes |
|---------|---------|--------|
| `com.meta.xr.sdk.core` | 201.0.0 | Meta XR SDK |
| `com.meta.xr.mrutilitykit` | 201.0.0 | MR Utility Kit / Building Blocks |
| `com.unity.xr.openxr` | 1.17.0 | XR runtime |
| `com.unity.render-pipelines.universal` | 17.3.0 | URP |
| `com.unity.inputsystem` | 1.19.0 | Input System |
| `com.unity.xr.arfoundation` | 6.5.0 | Installed; **not** used for live image tracking |
| `com.unity.ai.navigation` | 2.0.12 | |
| `com.unity.timeline` | 1.8.12 | |
| `com.unity.ugui` | 2.0.0 | |
| `com.unity.mathematics` | 1.3.3 | |
| `com.unity.visualscripting` | 1.9.11 | |
| `com.unity.test-framework` | 1.6.0 | |
| `com.unity.mobile.android-logcat` | 1.4.7 | |

Plus standard Unity built-in modules and IDE support packages (`com.unity.ide.rider`, `com.unity.ide.visualstudio`, `com.unity.collab-proxy`).

### Third-party (Asset Store — not in this repo)

| Asset | Install location | Notes |
|-------|------------------|--------|
| **OpenCV for Unity** (Enox Software) | `Assets/OpenCVForUnity/` | Licensed commercial package required for ArUco/ORB detection and PnP pose. **Not included** in this repository. Import it from the [Unity Asset Store](https://assetstore.unity.com/) into the project after cloning. |

## Getting started

1. Clone this repository.
2. Import **OpenCV for Unity** from the Unity Asset Store so it lands at `Assets/OpenCVForUnity/` (and example StreamingAssets if prompted).
3. Open the project in **Unity 6000.3.13f1**.
4. Open `Assets/Scenes/Main.unity`.
5. Print the **SLAMMRUCO** marker at **0.1 m × 0.1 m** (DICT_4X4_50) to match the sample pairing.
6. Build and run on a Quest headset with passthrough camera access enabled (see [Docs/ImageTracking.md](Docs/ImageTracking.md)).

## Project layout

| Path | Role |
|------|------|
| `Assets/Scripts/` | Passthrough stream, vision core, reference manager, image tracker |
| `Assets/Prefabs/SLAMMR_Core.prefab` | Bundled tracking pipeline |
| `Assets/Scenes/Main.unity` | Reference Quest scene |
| `Assets/Samples/` | Sample marker and XR reference library assets |
| `Docs/ImageTracking.md` | Full pipeline documentation |
