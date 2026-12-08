# Automatic initial camera–LiDAR alignment

Status: approved by the user on 2026-12-07. The user subsequently authorized
focused automated tests during implementation planning.

## Intent

Compute initial camera–LiDAR alignment automatically from camera images and fused
LiDAR intensity. Replace manual correspondence entry with ALIKED feature
extraction and LightGlue matching. Combine the resulting 2D–3D pairs across the
calibration datasets to estimate one shared transform. Keep NID as the existing,
separate refinement action.

The user selected reuse of the existing per-dataset correspondence lists and
requested RANSAC pose estimation. No match review or acceptance step is required.
The target setup has about 3 m between camera and LiDAR, with useful surfaces
roughly 5–40 m away. A floor plane may dominate, with relatively few features.

## Goals and limits

- Run extraction, matching, bad-match rejection, and pose estimation from one
  automatic initial-alignment action.
- Store accepted pairs in `DatasetEntry::correspondences`, using the existing
  camera pixel and LiDAR-frame 3D coordinate format. Keep session compatibility.
- Use all ready calibration datasets, as the current shared alignment action
  does. Report datasets skipped because their input is not ready.
- Make inference an optional C++ build module using ONNX Runtime. Builds with
  this module disabled retain manual initial alignment and NID.
- Keep the UI responsive and support cancellation through the existing worker
  pattern.

Do not add model training, a Python runtime requirement, automatic model
downloads, a second correspondence store, automatic NID execution, or a new
manual review workflow. A failed or cancelled run must not change existing
correspondences or the current transform. Do not silently substitute a different
feature extractor or mismatched matcher weights.

## Current code

`clc_core/src/calibration_service.cpp` has a feature-match stub. Its manual pose
path sets `trust_correspondences=true`, which is unsuitable for learned matches.
The app currently exposes only the manual method in `clc_app/Main.qml`.

`AppController::buildAlignmentInput` already transforms recording clouds from
world coordinates into the LiDAR frame at each image time. It uses the associated
scan pose or its interpolated pose. Non-recording datasets already supply clouds
in their dataset LiDAR frame. Reuse this preparation through a shared helper;
retain dataset IDs so returned pairs cannot be assigned to the wrong dataset.

vlcal provides `generate_lidar_image`, which returns intensity and point-index
images and retains the closest point at each rendered pixel. Its existing
`PoseEstimation` supports rotation-only RANSAC followed by full pose refinement.
The RANSAC flags returned today describe the rotation estimate, not the final
refined pose.

## Approaches

1. **Existing lists with automatic matching and robust pose estimation — selected.**
   Reuse session storage, display, and downstream calibration. Add a distinct
   robust estimation path so automatic matches are not treated as trusted manual
   picks. This is the smallest change that fits the requested workflow.
2. **Separate automatic-match storage.** Preserve manual and automatic sets
   independently and compare them. This adds persistence and UI work that the
   requested automatic workflow does not need.

The user selected approach 1, including replacement of lists for participating
datasets on a successful run.

## Cloud viewpoint and intensity rendering

Render an equirectangular intensity image for each prepared image-time LiDAR
cloud. The virtual viewpoint is that cloud's origin. Never render all recording
datasets from the first scan origin. Trajectory length therefore does not become
an artificial camera–LiDAR separation.

Use the vlcal renderer rather than copying it into the app. Preserve its point
index map. The virtual projection is independent of the physical camera model;
pose estimation uses the configured physical camera model.

Choose a configurable panorama resolution and a fixed, documented orientation.
Track any rotation, resizing, or padding exactly when mapping keypoints back.
Keep the panorama aspect ratio. Use the existing equalized cloud intensities,
scaled to the extractor's documented input range, and replicate intensity across
RGB channels when the extractor requires RGB. Convert camera BGR input to RGB.

Reject matches whose panorama pixel has no valid source point. Do not fill holes
with invented 3D coordinates. Use nearest-pixel lookup with a documented rounding
rule; do not interpolate point indices. Filter invalid coordinates and excluded
camera-mask pixels, and deduplicate repeated pixel/point pairs.

Full panorama rendering remains available. On 2026-12-08 the user selected 24
upright equirectangular views of 140° each, at eight horizontal directions and
three elevations (−45°, 0°, and +45°). All views use the image-time LiDAR origin
and retain the source-point mapping. A persisted “LiDAR mounted upside down”
checkbox selects a 180° rotation about each view direction, without changing
point coordinates or the LiDAR pose. The matching panorama is 1024×512; its
visibility buffer is rendered at 2048×1024 and reduced by retaining the nearest
surviving source point. Alternate seam positions,
local cloud windows, and additional visibility filtering remain possible follow-up work. Full directional coverage
does not guarantee matching success: panorama distortion, missing surfaces,
moving objects, drift, and the camera–LiDAR offset remain relevant.

## ONNX module and models

Add an opt-in Conan option and matching CMake option, default off. Require ONNX
Runtime only when enabled. Keep its headers and link requirements out of the
disabled build. The module owns model sessions, image preparation, inference,
and conversion of outputs to image-coordinate matches. Start with CPU inference
as the portable baseline; additional execution providers are outside this first
version.

Provide explicit local model configuration through the app and persist it as
optional session settings. Cache loaded sessions during a run. Show a clear
disabled reason when the module is absent or configuration is incomplete. Do not
attempt network downloads during configuration, build, or inference.

Use standard ALIKED with LightGlue weights trained for that extractor. Pin the
export sources and model contract: extractor variant, input names and shapes,
data types, RGB normalization, keypoint units, descriptor layout, matcher
normalization, output indices, and scores. Validate these before a run and check
output bounds before using them.

The supplied repositories are references, not proof of model compatibility.
Current fabio-sim/LightGlue-ONNX advertises RaCo-ALIKED, which must not be silently
treated as standard ALIKED. Before product implementation, the plan must identify
a verified compatible standard ALIKED/LightGlue export pair and its CPU runtime
requirements. Inspect export code and model signatures, not just README titles.
An offline export utility or pinned compatible upstream revision may be needed;
PyTorch is acceptable for offline export only. If a compatible pair cannot be
established, report the exact blocker and obtain a model decision before building
the inference integration. Select one supported contract, not arbitrary ONNX
model compatibility.

## Shared pose estimation with RANSAC

Gather candidate matches from all participating datasets after transforming each
3D point into that dataset's image-time LiDAR frame. All observations then share
one camera–LiDAR transform despite different recording world poses.

Use full pose RANSAC: each sampled hypothesis must estimate both rotation and
translation. The 3 m sensor separation with surfaces as close as 5 m makes the
publication's rotation-only initialization unsuitable as the required solver.
Image-time cloud preparation removes trajectory displacement but not this
physical sensor offset. Do not silently fall back to rotation-only RANSAC.

Convert physical camera pixels to unit viewing directions through the configured
camera model. Use an established central-camera absolute-pose solver on these
directions and matched 3D points to generate full pose hypotheses. Evaluate all
valid solutions from each sample. Do not feed distorted or panoramic pixel
coordinates directly to a pinhole-only PnP solver. The builder selects a verified
solver implementation and records any additional dependency in the plan; this
design does not require writing a new minimal pose solver.

Score hypotheses against the actual camera projection, then robustly refine the
winning full transform on its inliers. Expose iteration count and image-pixel
error threshold as advanced settings, together with minimum final inlier count
and fraction. Bound each dataset's candidate contribution to avoid a single
dense pairing overwhelming the shared fit.

Reject repeated or nearly collinear sample points and inspect final image and
3D support. Floor features may contribute, but planar support can leave multiple
plausible solutions or a weak estimate. Do not reject every planar scene outright
or accept an ambiguous solution merely because its inlier count is high. Check
alternative pose solutions, viewing-direction consistency, and support spread;
report ambiguity or weak support when the data cannot select a stable result.
Features at different heights and depths improve support but are not guaranteed
to be present. Do not impose a hard 3 m translation constraint: this is an
approximate setup measurement, not a supplied calibration prior.

After refinement, recompute inliers against the full final transform and the
actual camera projection, including image bounds, visibility rules appropriate
to that model, and horizontal wrap for an equirectangular camera. Do not persist
the old rotation-only inlier flags as the final result. Refit on final inliers
and recheck before accepting. Reject non-finite transforms, insufficient or
degenerate support, or results that fail the configured acceptance limits.

Store only final accepted inliers in the existing correspondence lists. Keep raw
candidate counts, final counts, and residual summaries in run diagnostics, not
in a second persisted match list.

## Application behavior and failure handling

Add an automatic ALIKED + LightGlue choice beside the existing manual method.
The compute action dispatches according to the selected method. Automatic mode
does not require three existing manual pairs. Manual behavior stays available.
Use the existing image/list/3D views to display accepted correspondences.

Snapshot inputs and settings before starting the background job. Disable dataset,
mask, model, and pose edits that would invalidate the snapshot while it runs, as
well as a second compute action. Update progress by dataset and phase. Check
cancellation between inference calls and during RANSAC where supported; document
that a running ONNX call may finish before cancellation takes effect.

Compute everything in temporary result storage. On shared-pose success, apply
the transform and replace lists for all participating datasets together on the
UI thread. A participating dataset with no final inliers gets an empty list;
report that explicitly. Skipped datasets keep their lists, but their old pairs
do not enter this automatic fit. On any fatal input/model error, insufficient
shared support, or cancellation, preserve all prior state.

Report which datasets contributed, their candidate/inlier counts, skipped
datasets, and failure reasons. A pairing with too few matches may contribute
zero points while other pairings support a successful shared fit. Do not claim
that a numerically accepted result proves calibration accuracy.

## Verification and builder decisions

The user authorized focused new automated tests during planning. Cover coordinate
mapping, full pose recovery with a 3 m offset, bad-match rejection, and preserving
state after failure or cancellation. Update existing tests where changed behavior
requires it. Build with the
module enabled and disabled; run relevant existing checks. With supplied models
and representative recording data, verify coordinate mapping, later image-time
viewpoints, shared-pose output, correspondence display/save/load, failure-state
preservation, and cancellation. If models or data are unavailable, state that
runtime quality remains unverified.
Include the approximate 3 m sensor separation, nearby surfaces, and floor-heavy
scenes in the manual validation. Check that pose recovery does not depend on a
near-zero translation assumption.

The builder chooses class/file names, the exact supported export contract after
verification, conservative matching and support defaults, panorama resolution,
resource limits, settings placement within the existing interface, and internal
refactoring. These are engineering proposals, not user-selected details. Record
the chosen values and model provenance in implementation documentation.

## References

- https://arxiv.org/pdf/2302.05094
- https://github.com/fabio-sim/LightGlue-ONNX
- https://github.com/colmap/ALIKED-ONNX
