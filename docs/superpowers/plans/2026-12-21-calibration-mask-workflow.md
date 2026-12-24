# Calibration Mask Workflow Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Improve calibration masks with scan browsing and rotation, visible range filtering, correct image mask propagation, and usable dataset tabs.

**Architecture:** Keep polygon masks and range limit together in the existing shape keyed `GlobalMaskMeta`. Preview transforms are display-only and do not alter native mask coordinates. Filter each raw scan before fusion, and show that same filter in the mask preview. Confirm image mask propagation explicitly from the editor.

**Tech Stack:** C++20, Qt Quick/QML, clc_core session serialization, CMake.

**Spec:** `docs/superpowers/specs/2026-12-21-calibration-mask-workflow-design.md`

## Global Constraints

- Scan masks and range limits are shared by scan width and height.
- Minimum and maximum range default to off for old and new sessions.
- Image mask confirmation copies only to unmasked calibration datasets with matching image dimensions.
- Rotate preview and scan selection must preserve native scan coordinates for polygon editing.
- Fusion must apply both the range limit and polygon mask to each raw scan.

## Review Focus

- Structured scans with missing or non-finite ranges remain safe when maximum range is active. Add focused core coverage for filtering behavior.
- A mask copied to a differently sized image must be skipped. Add focused propagation coverage.
- Rotation must not change serialized polygon coordinates. Verify with a UI/manual check.
- Changing maximum range must not reuse a fused cloud built with a different value. Verify cache invalidation behavior.
- Old session files without a range field load with filtering off. Add session round-trip coverage.

---

### Task 1: Persist and apply per-shape minimum and maximum range

**Files:**
- Modify `clc_core/include/clc_core/session.hpp`
- Modify `clc_core/src/session.cpp`
- Modify `clc_core/include/clc_core/range_image.hpp`
- Modify `clc_core/src/range_image.cpp`
- Modify `clc_app/app_controller.cpp`
- Update `clc_core/tests/clc_core_tests.cpp` for the new serialized field and filtering behavior

**Interfaces:** Add `double min_range = 0.0` and `double max_range = 0.0` to `GlobalMaskMeta`. Extend `to_lidar_scan_masked` with both arguments. Positive minimum excludes returns closer than the limit. Positive maximum excludes returns farther than the limit. Zero disables that bound.

- [ ] Add core test for points below, equal to, and above both limits, plus zero/off behavior.
- [ ] Add session test for round-trip and missing-field default.
- [ ] Serialize both `min_range` and `max_range` for `global_mask` and each `scan_masks` entry, reading absent values as zero.
- [ ] Apply both range filters to `LidarScan.keep` while preserving existing mask exclusions.
- [ ] Pass the active shape mask limit to every raw scan conversion in calibration and inspection fusion paths.
- [ ] Ensure changing the limit invalidates affected fused cloud caches and recording outputs.
- [ ] Run the focused `clc_core_tests` target.

### Task 2: Browse and rotate the LiDAR mask preview

**Files:**
- Modify `clc_app/app_controller.hpp`
- Modify `clc_app/app_controller.cpp`
- Modify `clc_app/MaskEditorWindow.qml`
- Modify `clc_app/RangeImageItem` only if a display transform property is required

**Interfaces:** Add controller properties for preview scan index/count and preview rotation, plus invokables to set the index and advance rotation by 90 degrees.

- [ ] Select any readable scan in the active dataset and report its index and total.
- [ ] Rebuild the preview from the selected scan and apply both current range filters to the displayed range data.
- [ ] Add scan slider and **Rotate 90°** button to the editor.
- [ ] Rotate image, mask overlay, and polygon interaction as one display transform. Keep mask operations in unrotated scan coordinates.
- [ ] Verify first/last scan selection and polygon placement after four rotations.

### Task 3: Confirm image mask propagation

**Files:**
- Modify `clc_app/app_controller.hpp`
- Modify `clc_app/app_controller.cpp`
- Modify `clc_app/ImageMaskEditorWindow.qml`

**Interfaces:** Add `Q_INVOKABLE void confirmImageMask()` to commit the current active raster and copy it to unmasked calibration datasets with identical image dimensions.

- [ ] Stop copying the mask during individual Keep/Remove actions and mask loading.
- [ ] Add **OK** button that calls `confirmImageMask()` and closes the editor.
- [ ] Copy only to datasets without a mask and with matching dimensions. Preserve existing masks.
- [ ] Verify mismatched images are skipped and current mask edits remain visible before confirmation.

### Task 4: Make calibration dataset tabs fully visible

**Files:**
- Modify `clc_app/Main.qml`

- [ ] Allocate a distinct row beneath calibration dataset buttons for the horizontal scrollbar.
- [ ] Keep readiness icons and dataset buttons at their full implicit height while horizontally scrolling.
- [ ] Verify with enough datasets to require scrolling and at narrow window width.

### Task 5: Build and verify the integrated workflow

**Files:** no additional files

- [ ] Build `clc_app` and `clc_core_tests` using the repository build scripts/configuration.
- [ ] Run focused core tests for range filtering and session compatibility.
- [ ] Manually inspect scan browsing, rotation, minimum and maximum range preview, mask application, and dataset tab scrolling.
- [ ] Confirm session save and reload retain per-shape minimum and maximum range and image masks.
