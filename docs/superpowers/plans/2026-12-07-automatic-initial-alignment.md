# Automatic Initial Alignment Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Automatically populate existing correspondence lists and estimate one shared camera–LiDAR transform using ALIKED, LightGlue, and full pose RANSAC.

**Architecture:** Prepare each cloud in its image-time LiDAR frame, render an intensity panorama with a source-point map, and match it to the camera image. An optional C++ module owns ONNX inference and full pose estimation. Apply final inlier lists and the transform together only after success.

**Tech Stack:** C++17, OpenCV 4, Eigen, Ceres, vlcal, Qt 6/QML, Conan/CMake, optional ONNX Runtime CPU and OpenGV.

**Spec:** `docs/superpowers/specs/2026-12-07-automatic-initial-alignment-design.md`, approved by the user on 2026-12-07.

## Global Constraints

- Optional build module, default off; no inference dependencies in disabled builds.
- Standard ALIKED and matching LightGlue weights; no silent RaCo-ALIKED substitution.
- CPU inference first; no Python runtime dependency, training, or automatic downloads.
- All ready calibration datasets contribute to one shared transform; skipped datasets retain their lists.
- Accepted automatic runs replace participating lists with final inliers. Failure and cancellation preserve all prior state.
- NID remains a separate existing action; manual initial alignment remains available.
- Sensor separation is about 3 m; useful surfaces are roughly 5–40 m away. Full rotation-and-translation RANSAC is required.
- Keep session compatibility; add optional settings only.
- User explicitly requested focused automated tests on 2026-12-07. Use deterministic synthetic inputs for geometry; keep real-model checks separate.
- Do not install dependencies or write product code until execution is selected. This document is a plan, not evidence that model inference works.

## Review Focus

1. A later image in a long trajectory must use its own LiDAR origin and store local-frame points (Task 2).
2. Panorama holes, padding, resizing, and seam pixels must not create wrong 3D pairs (Task 2).
3. A 3 m baseline, large outlier fraction, and floor-heavy matches must not produce a confident wrong pose (Task 4).
4. Missing/mismatched models and malformed outputs must fail without modifying session state (Tasks 1, 3, 5).
5. Cancellation, queued callbacks, and skipped datasets must not partially replace lists or poses (Task 5).

## File responsibilities and boundaries

- `clc_core/include/clc_core/automatic_alignment.hpp`: dependency-free options, inputs, outputs, progress, and cancellation contracts; available in both build modes.
- `clc_core/src/automatic_alignment.cpp`: orchestration and disabled-build result; no ONNX headers.
- `clc_core/src/intensity_projection.hpp/.cpp`: vlcal rendering adapter, preprocessing geometry, and source-index lookup.
- `clc_core/src/onnx_feature_matcher.hpp/.cpp`: private model session owner and validated inference adapter.
- `clc_core/src/full_pose_ransac.hpp/.cpp`: OpenGV hypotheses, physical-camera scoring, robust refinement, and support checks.
- `clc_core/include/clc_core/automatic_alignment_options.hpp`: persisted plain-value settings; included by session and automatic-alignment API without a circular include.
- Existing `calibration_service.hpp/.cpp`: preserve manual/NID APIs; rename `FeatureMatchStub` to the real automatic method once connected.
- Existing `session.hpp/.cpp`: optional automatic-alignment settings; existing correspondence serialization remains intact.
- Existing `app_controller.hpp/.cpp` and `Main.qml`: shared input preparation, method dispatch, settings, worker integration, and atomic UI-thread result application.
- Root and core `CMakeLists.txt`, `conanfile.py`, `scripts/build-app.sh`, `scripts/install-deps.sh`: optional dependency/build wiring.
- `conan/opengv/conanfile.py`: pinned Eigen-only solver package if a suitable existing package is unavailable.
- `tools/automatic_alignment/export_models.py`, `model_contract.json`, `README.md`: offline model preparation and exact supported contract.
- `clc_core/tests/automatic_alignment_tests.cpp`, `automatic_alignment_model_smoke.cpp`, and `clc_app/tests/automatic_alignment_controller_test.cpp`: focused geometry, opt-in real-model, and state-transition checks.
- `BUILD.md`, `docs/UAT-checklist.md`: build instructions and real-data acceptance checks.

No sibling source changes are expected: link the existing vlcal preprocess target for its renderer. Confirm its installed/exported target name before changing the link line. If a sibling package must change, follow BUILD.md's package-version and dependency-SHA rules.

## Task 1: Qualify models and solver dependencies before integration

**Files:** Create `tools/automatic_alignment/{export_models.py,model_contract.json,README.md}` and, if required, `conan/opengv/conanfile.py`; update `scripts/install-deps.sh` only for the solver package.

**Interfaces:** Produces a qualified extractor/matcher pair and `model_contract.json` with source SHAs, weight hashes, export command, runtime version, tensor schema, operator requirements, and numerical comparison results. Later tasks consume this single contract.

- [ ] Inspect and pin the supplied ALIKED-ONNX and LightGlue-ONNX sources plus official `cvg/LightGlue` weights. Start with standard `aliked-n16` and official `aliked_lightglue` weights, both with 128-value descriptors. Do not equate compatible dimensions with compatible learned features.
- [ ] Export separate extractor and matcher graphs through a local offline utility. Inputs are explicit local source/weight paths, with no implicit downloads. Disable adaptive pruning and early stopping for the initial matcher export. Prefer ordinary ONNX operators and float32 CPU execution.
- [ ] Define the adapter contract: extractor RGB float32 `[1,3,H,W]` in `[0,1]`; outputs pixel keypoints `[N,2]`, descriptors `[N,128]`, and scores `[N]`. Matcher consumes two keypoint/descriptor sets and returns index pairs plus confidence. The wrapper must explicitly convert ALIKED's normalized coordinates and LightGlue's keypoint normalization. Settle exact ONNX tensor names and dynamic/static dimensions in the manifest after export, before C++ integration.
- [ ] Run ONNX checker and a CPU ONNX Runtime comparison against the same source models on identical images. Require finite, bounded outputs; compare descriptors/keypoints within documented float tolerances and high-confidence match agreement. Record actual measured results. Check ALIKED deformable-convolution and patch-sampling operators on the target CPU runtime; an export file existing is not sufficient.
- [ ] Exercise different image sizes and zero/few-feature inputs. If the graph requires a fixed feature count, export an explicit valid-feature mask contract; never let padded features become real matches. Prefer dynamic feature counts when supported.
- [ ] Select the exact runtime release from the successful check and record it in the manifest and dependency recipe. Verify macOS arm64 availability. Do not guess a minimum runtime version from the ONNX opset alone.
- [ ] Qualify pinned OpenGV `absolute_pose::p3p_kneip` with `CentralAbsoluteAdapter`. Confirm that returned camera-to-world poses must be inverted for `T_camera_lidar`; retain all returned solutions. Package it without Python, examples, or upstream tests.
- [ ] Gate: if standard ALIKED/LightGlue CPU execution cannot be established, stop before Task 3 and report the failed operator/export requirement. Do not mark the models qualified or change extractor family without a user decision. Geometry work can remain independent.
- [ ] Commit only the export utility, small manifest/documentation, and recipe; keep model binaries out of git.

**Verification:** The documented `python tools/automatic_alignment/export_models.py --help` and its `verify` subcommand must work in the offline export environment. The exact successful invocation, versions, tolerances, and output summary belong in the README. Runtime qualification is intentionally an execution deliverable, not a result claimed by this plan.

## Task 2: Prepare image-time inputs and render source-linked intensity

**Files:** Create automatic alignment options/API and intensity projection files listed above. Modify `app_controller.hpp/.cpp` near `recordingDatasetPose`/`buildAlignmentInput`, `clc_core/CMakeLists.txt`; create `clc_core/tests/automatic_alignment_tests.cpp`.

**Interfaces:**

- `AutomaticAlignmentOptions`: local extractor/matcher/manifest paths; panorama width `2048`, height `1024`; max features `2048`; max candidates per dataset `1000`; camera max side `2048`; matcher score threshold `0.05`; RANSAC iterations `20000`, pixel threshold `5.0`, minimum final inliers `12`, minimum inlier fraction `0.10`, seed `0`. These are tunable engineering starting values, not demonstrated accuracy guarantees.
- `AutomaticAlignmentDataset { std::string id; cv::Mat image; vlcal::FrameCPU::ConstPtr cloud; std::vector<uint8_t> image_mask; }`: cloud points are in image-time LiDAR coordinates, mask is camera-resolution or empty.
- `AutomaticAlignmentInput { camera::GenericCameraBase::ConstPtr camera; std::vector<AutomaticAlignmentDataset> datasets; AutomaticAlignmentOptions options; }`.
- `IntensityProjection { cv::Mat intensity; cv::Mat point_indices; }`; `render_intensity_panorama(const vlcal::FrameCPU::ConstPtr&, int width, int height) -> IntensityProjection`.
- `lookup_projected_point(const IntensityProjection&, const cv::Point2f&, int& index) -> bool`: finite/bounds validation, nearest integer via `floor(value+0.5)`, reject invalid pixel/index. Wrap horizontal coordinates only for the panorama seam; never wrap vertical coordinates.
- App helper `buildPreparedCalibrationDatasets(std::vector<clc::AutomaticAlignmentDataset>&, std::string&) -> bool`: retain source IDs; reuse it from automatic mode and existing NID input preparation.

- [ ] Add failing geometry checks using explicit runtime failures rather than release-disabled `assert`: a farther colliding point must lose to the nearer point; an unrendered pixel returns false; seam lookup uses the correct source index; invalid values never index a matrix.
- [ ] Add a synthetic recording with image-time LiDAR pose translated 20 m from the first scan. Verify prepared coordinates match inverse-pose transformation and IDs stay paired with images when another dataset is skipped.
- [ ] Implement the helper by extracting current input preparation, preserving masks and existing non-recording behavior. Avoid creating a new dependency from NID on enabled inference.
- [ ] Link and call `vlcal::generate_lidar_image` with the existing equirectangular camera model, fixed documented orientation, identity virtual-camera transform, and prepared local cloud. Keep intensity and point map at the same native resolution.
- [ ] Implement separate resize/padding transforms with forward and inverse pixel mapping. Use RGB float input, preserve aspect ratios, and retain original-camera pixels for pose scoring. Use valid source pixels only; do not interpolate point indices or invent depth for holes.
- [ ] Register `automatic_alignment_tests` with CTest. Run `cmake --build build --target automatic_alignment_tests clc_core_tests` and `ctest --test-dir build -R '^(automatic_alignment_tests|clc_core_tests)$' --output-on-failure`; require both pass.
- [ ] Commit preparation/rendering and its focused tests.

## Task 3: Add optional CPU inference and validated feature matching

**Files:** Create ONNX matcher files and orchestration source; modify root/core CMake, root Conan recipe, `scripts/build-app.sh`, `session.hpp/.cpp`, `calibration_service.hpp/.cpp`; create model smoke executable.

**Interfaces:**

- `bool automatic_alignment_available()` is available in both build modes.
- Private `ImageMatch { cv::Point2f camera_pixel; cv::Point2f intensity_pixel; float score; }`.
- Private `OnnxFeatureMatcher(const AutomaticAlignmentOptions&)`; `match(const cv::Mat& camera_rgb, const cv::Mat& intensity_rgb) -> std::vector<ImageMatch>`. Results are mapped back to original input pixels; ONNX handles remain private through an implementation pointer.
- `DatasetMatchResult { std::string id; std::vector<PointCorrespondence> correspondences; size_t candidate_count; size_t inlier_count; }`.
- `AutomaticAlignmentResult { bool ok; bool cancelled; std::string message; Mat4d T_camera_lidar; std::vector<DatasetMatchResult> datasets; }`.
- `AutomaticAlignmentProgress { std::string dataset_id; std::string phase; size_t completed; size_t total; }`; callback and cancellation aliases use `std::function`.
- `compute_automatic_initial_guess(const AutomaticAlignmentInput&, AutomaticAlignmentProgressCallback = {}, AutomaticAlignmentCancellationCheck = {}) -> AutomaticAlignmentResult`.

- [ ] Add failing contract-validation checks for wrong descriptor dimensions, NaN coordinates/scores, wrong index types, out-of-range match indices, zero features, and mask exclusion. Use a fake matcher boundary for model-independent orchestration checks; malformed output validation must not require large real models.
- [ ] Add `build_auto_initial_alignment=False` Conan option and `BUILD_CLC_AUTO_INITIAL_ALIGNMENT=OFF` CMake option. Only enabled builds require qualified ONNX Runtime and OpenGV. Build inference/pose sources as a private object target folded into `clc_core`; disabled builds compile a descriptive unavailable result.
- [ ] Pass `CALIB_AUTO_INITIAL_ALIGNMENT` and optional `CALIB_BUILD_DIR` through `scripts/build-app.sh`, preserving current defaults. Configure separate on/off build directories; avoid toggling a single cache back and forth.
- [ ] Validate file paths, manifest version/variant/hashes, session signatures, tensor dimensions, feature counts, and memory limits before inference. Load models once per run and reuse across datasets. Empty features return zero candidates without invoking an unsupported zero-length matcher graph.
- [ ] Implement output conversion against Task 1's qualified manifest; threshold scores, map to native coordinates, filter camera masks/invalid panorama lookups, deduplicate point/pixel pairs, and cap contributions by descending score with stable tie ordering.
- [ ] Persist optional `automatic_alignment` settings in session YAML and legacy JSON parsing, defaulting when absent. Check positive dimensions, valid thresholds, bounded allocations, and non-negative iteration counts before the run. Resolve relative model paths consistently with other session file references. Never change per-dataset correspondence format.
- [ ] Extend existing session round-trip tests for the new settings and old sessions without them. Build the smoke executable only in enabled mode; require explicit local model paths and manifest. Register it with CTest only when those paths are supplied, without network access.
- [ ] Run existing/core checks and explicit CPU model smoke; require valid matches for the qualification image pair. Record real-model checks as unverified if local models are unavailable.
- [ ] Commit optional inference, configuration, and validation tests.

## Task 4: Estimate shared full pose and final inliers

**Files:** Create full pose RANSAC files; extend orchestration and `automatic_alignment_tests.cpp`.

**Interfaces:** Private `PoseObservation { PointCorrespondence pair; cv::Size image_size; std::string dataset_id; }` and `FullPoseEstimate { bool ok; std::string message; Mat4d T_camera_lidar; std::vector<bool> inliers; }`; `estimate_full_pose_ransac(const camera::GenericCameraBase::ConstPtr&, const std::vector<PoseObservation>&, const AutomaticAlignmentOptions&, AutomaticAlignmentCancellationCheck) -> FullPoseEstimate`. Inlier flags follow observation order. Score against original camera coordinates using each observation's image dimensions, including when pairings have different resolutions.

- [ ] Write failing deterministic recovery checks: 3 m translation, nonzero rotation, points at 5–40 m, at least 50% mismatches, and multiple datasets in their own local frames. Require translation error below `0.10 m`, rotation error below `1 degree`, and rejection of deliberately wrong matches. Cover pinhole with distortion and equirectangular cameras, including a seam-crossing residual.
- [ ] Add failure checks for fewer than 12 final inliers, identical/collinear points, all masked candidates, NaN geometry, cancellation, and ambiguous competing floor-plane solutions. A well-supported unambiguous planar case may succeed; do not ban all coplanar inputs.
- [ ] Generate full hypotheses with OpenGV P3P using unique non-collinear samples and camera-model viewing directions from `vlcal::estimate_direction`. Invert solver output into `T_camera_lidar`. Check positive depth along each matched viewing direction, including rear-facing directions for panoramic cameras; do not require positive camera z for a full-sphere camera.
- [ ] Score every hypothesis with the physical camera projection and 5-pixel default limit. For spherical images, use the shorter wrapped horizontal residual. Select by inlier count, break ties by total bounded residual, and retain distinct close competitors for ambiguity checks.
- [ ] Refine rotation and translation on accepted inliers with Ceres and the configured camera model. Use wrapped residuals for spherical cameras and robust loss for remaining errors. Recompute final inliers, refit, then recheck support. Do not call the old estimator in a way that restarts rotation-only RANSAC.
- [ ] Reject invalid transforms, inadequate support, and distinct near-equal fits. Initial ambiguity rule: pose separation over `0.5 m` or `5 degrees`, support count within `5%`, and median residual within `1 pixel`; report ambiguity instead of selecting arbitrarily. Require inliers in at least 6 cells of an `8x4` camera-image grid. Document these as adjustable initial engineering limits. Spatial rank checks reject nearly collinear support; planar support alone is not failure.
- [ ] Split final inliers back into per-dataset results using retained IDs and candidate offsets. Return all participating IDs, including zero-inlier datasets; return no mutable session references.
- [ ] Run `automatic_alignment_tests` repeatedly with seed 0 and require the same accepted correspondence membership. Record solver failure messages and thresholds in test output. Commit pose estimation and geometry checks.

## Task 5: Connect automatic action and atomic result application

**Files:** Modify `app_controller.hpp/.cpp`, `Main.qml`, `clc_app/CMakeLists.txt`; create `clc_app/tests/automatic_alignment_controller_test.cpp`.

**Interfaces:** Keep existing manual entry point; add `Q_INVOKABLE void computeInitialAlignment()` for method dispatch. Add automatic settings and availability/block-reason properties to the controller. Add `runAutomaticInitialAlignment()` and `applyAutomaticAlignmentResult(const clc::AutomaticAlignmentResult&)` as private helpers. Test the latter through the project's existing `CLC_APP_TESTING` convention.

- [ ] Add failing state checks: success replaces only participating dataset lists and updates both pose fields plus `extrinsic_available`; failed/cancelled runs preserve every list and pose; zero-inlier participating lists clear; skipped lists remain; stale generation tokens/unknown IDs cannot apply results.
- [ ] Add disabled-mode and missing-model checks: automatic action explains its blocked state, manual mode still requires its existing inputs, and automatic mode never requires existing manual pairs.
- [ ] Add the automatic method and model browse fields to the existing initial-alignment panel, with advanced matching/RANSAC settings collapsed by default. Change the compute button to dispatch through `computeInitialAlignment()`; show mode-specific help instead of manual-picking instructions in automatic mode.
- [ ] Snapshot inputs/settings and start a worker with progress and cancellation. Perform heavy cloud loading/transformation on the worker from immutable inputs where possible; do not access mutable session containers from it. Disable edits that invalidate the snapshot and guard setters too. Use queued callbacks with run-generation and cancellation checks.
- [ ] Apply results once on the UI thread after validating all result IDs. Refresh the correspondence table, annotations, viewer RGB, and status. Unlike existing NID live progress, automatic progress must not update the pose before success.
- [ ] Catch worker exceptions and always clear busy state. Support cancellation between ONNX calls, within RANSAC, and during refinement through solver callbacks. Report when an in-flight inference call must finish before cancellation completes.
- [ ] Run `QT_QPA_PLATFORM=offscreen ctest --test-dir build-auto-on -R 'automatic_alignment_controller_test|clc_mask_editor_polygon_test' --output-on-failure`. Repeat controller checks in disabled mode. Commit UI/worker integration and state tests.

## Task 6: Build matrix and real-recording acceptance

**Files:** Update `BUILD.md`, `docs/UAT-checklist.md`, model README; adjust only defects exposed by verification.

**Interfaces:** Produces reproducible build/model instructions and a verification report. No new feature API.

- [ ] Document export dependencies separately from app dependencies; show explicit local model configuration and on/off build commands. Record qualified versions, source/weight hashes, licenses, and offline preparation steps. No raw model binaries in source control.
- [ ] Run `CALIB_BUILD_DIR="$PWD/build-auto-off" CALIB_AUTO_INITIAL_ALIGNMENT=False bash scripts/build-app.sh`, then `cmake --build build-auto-off --target clc_core_tests automatic_alignment_tests` and `ctest --test-dir build-auto-off --output-on-failure`. Confirm no ONNX/OpenGV dependency is requested or loaded.
- [ ] Run the same script with `build-auto-on` and `CALIB_AUTO_INITIAL_ALIGNMENT=True`; build all focused test targets and run CTest. Use the actual dependency/toolchain setup from BUILD.md and record any host limitation rather than reporting an unrun build as passing.
- [ ] Run the opt-in CPU model smoke with Task 1's qualified artifacts and record runtime, keypoint/match counts, and peak memory where available.
- [ ] Use a real recording with early and later images: check native image coordinates, local-frame 3D points in the existing viewer, shared transform plausibility near the measured 3 m separation, and correspondence save/load. Inspect an overlay before and after the separate NID step. Confirm skipped/empty datasets are reported clearly.
- [ ] Exercise floor-heavy scenes, too few cross-modal matches, corrupt/missing models, cancellation during a later pairing, and repeated automatic runs. Verify old state survives failure and successful runs replace lists without accumulating duplicates.
- [ ] Commit documentation and verification fixes. Report which builds/checks passed, which real-data checks ran, and any remaining calibration-quality limitation. Synthetic geometry success does not prove ALIKED–LightGlue cross-modal performance.

## Self-review

- Spec coverage: viewpoints/masks/storage → Tasks 2/5; optional dependencies and exact models → Tasks 1/3; full pose and support → Task 4; worker/state → Task 5; real quality/build matrix → Task 6.
- Model qualification is a hard prerequisite for inference integration. This plan identifies standard ALIKED with its official matcher weights as the candidate pair; it does not claim their ONNX exports have already passed runtime qualification.
- API types and candidate ownership stay in core; ONNX/OpenGV types stay private. Each task records its new interfaces above.
- Tests are authorized; model-independent geometry/state checks run without downloading models. ONNX smoke is an explicit additional check, never silently skipped and reported as passed.
- All work is one feature with ordered dependencies, so separate subsystem plans would duplicate the shared coordinate and state contracts.

## Primary references checked while planning

- [ALIKED source and coordinate conversion](https://github.com/colmap/ALIKED-ONNX/blob/main/nets/aliked.py).
- [Official LightGlue standard ALIKED weights/configuration](https://github.com/cvg/LightGlue/blob/main/lightglue/lightglue.py).
- [ONNX matcher adapter implementation](https://github.com/fabio-sim/LightGlue-ONNX/blob/main/lightglue_dynamo/models/lightglue.py).
- [OpenGV bearing-based solver interface and pose convention](https://laurentkneip.github.io/opengv/page_how_to_use.html).
- [ONNX Runtime version compatibility](https://onnxruntime.ai/docs/reference/compatibility.html).
