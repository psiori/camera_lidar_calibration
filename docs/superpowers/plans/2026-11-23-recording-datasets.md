# Recording Datasets Implementation Plan

> **For agentic workers:** Use superpowers:executing-plans to implement this plan. Check off each step as it is completed.

**Goal:** Create linked calibration datasets from stationary images in one recording, with one shared fused cloud.

**Architecture:** Store a shared recording in the session and link each selected image to a scan pose or interpolated pose. Fuse once, keep the resulting cloud in the recording's coordinate system, and transform temporary per-image clouds into the associated LiDAR frames before refinement. Existing datasets keep their current representation and use an identity recording transform.

**Tech stack:** C++17, Qt/QML, glim_cloud_fusion, direct_visual_lidar_calibration, session JSON.

**Spec:** `docs/superpowers/specs/2026-11-21-recording-datasets-design.md`

## Global constraints

- In closest-scan mode an image needs a scan within 1 second. In interpolation mode both surrounding scan timestamps must be within 1 second. Exact timestamp matches use the matching scan pose. Image and scan timestamps are assumed to share a clock.
- Keep one image per selection and one fused cloud per recording. Preserve old sessions and individual datasets.
- Keep scan masks shared by scan dimensions. Changes affecting fusion invalidate the whole recording.
- Do not add tests for new functionality. Update existing tests as required by changed behavior and perform the manual checks below.

## Review focus

- Images without the required nearby scan or surrounding scans are rejected, including after reopening the dialog.
- A failed or cancelled fusion never leaves only part of a group marked ready.
- Reloaded sessions keep recording membership, matched scans, pose data, and shared settings consistent.
- Non-identity scan poses work in viewing, picking, manual alignment, culling, and optimization.
- Changing one image preserves the fused cloud and clears that image's correspondences while retaining the shared image mask.

## File map

- `clc_core/include/clc_core/session.hpp`, `clc_core/src/session.cpp` — recording state and session persistence.
- `clc_core/include/clc_core/dataset_util.hpp`, `clc_core/src/dataset_util.cpp` — timestamp pairing and group validation.
- `clc_core/include/clc_core/calibration_service.hpp`, `clc_core/src/calibration_service.cpp` — validate and pass image and cloud inputs to the optimizer.
- `clc_app/app_controller.hpp`, `clc_app/app_controller.cpp` — recording lifecycle, fusion, cache, viewer, and calibration input.
- `clc_app/Main.qml`, `clc_app/CMakeLists.txt`, new `clc_app/RecordingDialog.qml` — group controls and recording browser.

### Task 1: Recording state and matching

- [ ] Add a session-owned recording record containing a stable ID, source paths, ordered scan paths, common fusion and scan-time settings, cloud path, status, and scan poses. Add optional recording ID, per-image association mode, and matched scan index or surrounding scan indices to `DatasetEntry`; absent values retain old behavior. Keep transforms explicitly named for their source and destination frames.
- [ ] Serialize recordings and links in session JSON. Load old sessions with no recordings unchanged. Reject broken references and mismatched pose counts with a clear error; resolve paths using the existing session conventions.
- [ ] Add a core helper that parses the existing image and PCD filename timestamps, chooses the closest scan or surrounding scans according to the image association mode, and enforces the 1.0 second limit for each required scan. Return scan indices and signed time differences. For an exact timestamp match use that scan directly. Give unreadable timestamps or an empty scan list a useful error.
- [ ] Update affected existing session and dataset validation tests. Run the existing core test target and confirm old session and single-dataset behavior still pass.

### Task 2: Shared fusion lifecycle

- [ ] Route fusion and scan-time settings for a linked dataset through its recording. Keep individual dataset settings on their existing path. Invalidate the recording and every linked dataset when fusion inputs, relevant settings, or shared masks change.
- [ ] Run fusion once for the recording and retain the cloud in the fusion output frame and the scan-start pose for every input scan. For interpolation, linearly interpolate translation and use quaternion SLERP for rotation at the image timestamp. Verify pose count, finite values, and selected scan indices before making the result available. Persist the cloud and poses as one recording result.
- [ ] Replace per-dataset copies in the app's recording cache with shared ownership keyed by recording ID. Loading or switching linked datasets reuses the same cloud. Cancellation, failure, invalid poses, or save failure must not publish a partial result or leave stale ready flags.
- [ ] Update affected existing fusion and session tests. Run the core and app test targets. Manually fuse a recording with two selected stops, change a fusion setting, and confirm both become unready and become ready together after re-fusion.

### Task 3: Shared cloud in alignment and refinement

- [ ] Before refinement, copy the shared cloud for each image and transform it into that image’s LiDAR frame. Pass the resulting clouds to the existing optimizer and release them after refinement.
- [ ] Apply the same transform in the viewer, color projection, depth picking, gizmo and correspondence handling. Store picked points in the selected LiDAR frame so existing manual pose estimation remains valid.
- [ ] Update affected existing optimizer and app tests. Run their existing test targets. Compare projections and estimated calibration for identity and non-identity poses against explicitly transformed reference points, and inspect memory with several linked images.

### Task 4: Recording browser and dataset tabs

- [ ] Add a recording dialog with image and scan folder selection, image stepping, raw nearest-scan preview, the relevant scan timestamps and their differences, a per-image association mode selector, a selection list, and selection removal. Reuse the existing image and point-cloud views where practical; keep preview state separate from the active session viewer.
- [ ] Validate all selections before confirmation. Create the recording and linked entries together. Reopen the dialog with existing selections; reuse the fused result when only selections change. Preserve unchanged entries and their annotations, and clear correspondence data when an image is replaced and retain the shared image mask.
- [ ] Add an import action and edit action in `Main.qml`. Show a chain icon on linked tabs and shade the other members of the active group. Removing a linked entry removes the group together. Keep the current Add dataset action and individual-dataset controls available.
- [ ] Show shared settings and fusion status consistently from every linked tab. Report the selected image's missing or distant scan and group fusion errors in the relevant view.
- [ ] Update affected existing UI tests. Build and run the app. Manually import a recording with different image and scan start times, select two stops, reject selections missing a required scan within one second, verify both association modes and an exact timestamp match, reopen and replace one selection, fuse, switch tabs, save and reload, and remove the group. Add a standalone dataset in the same session and verify its separate settings and calibration remain usable.

### Task 5: End-to-end verification

- [ ] Run `cmake --build build` and `ctest --test-dir build --output-on-failure` using the configured development build. If a build directory is absent, configure using the repository's `BUILD.md` instructions first.
- [ ] Check both available fusion backends, cancellation, a reported fusion failure, and a session with linked and individual datasets. Confirm no partial group becomes ready and previous individual workflows still work.
- [ ] Verify temporary transformed clouds are released after refinement and the recording retains one cached fused cloud.
