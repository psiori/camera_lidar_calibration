# Building on macOS

**Hybrid dependency model:** Conan builds and caches the in-house libraries (`gtsam`, `gtsam_points`, `glim`, `vlcal_align`) plus smaller third-party packages (Eigen, Boost, fmt, spdlog, Ceres, PCL). **Homebrew** provides prebuilt OpenCV, Qt 6, and libomp for the app shell.

Packages are cached in `~/.calib-conan` (override with `CONAN_HOME`).

System requirements: Xcode Command Line Tools, `git`, Python 3 (for Conan), and Homebrew.

## Layout

Clone repositories as siblings under one directory (default `~/source_builds`):

```
~/source_builds/
  gtsam/
  gtsam_points/
  glim/
  direct_visual_lidar_calibration/
  camera_lidar_calibration/
```

All stack repos use branch **`feature/camera-lidar-calibration-libs`** on **psiori** (including `gtsam`, which adds Conan support on that branch).

### Clone (once)

```bash
CALIB_SRC=~/source_builds bash ~/source_builds/camera_lidar_calibration/scripts/clone-repos.sh
```

Or clone `camera_lidar_calibration` first, then run the script from that checkout. Set `GIT_URL_SCHEME=https` for HTTPS URLs.

## Step 0 — Homebrew system dependencies

```bash
bash ~/source_builds/camera_lidar_calibration/scripts/ensure-brew-deps.sh
```

Installs: `opencv@4`, `qt@6`, `libomp`, `ninja`. (Use the `opencv@4` formula, not Homebrew `opencv` 5.)

## Step 1 — Conan dependencies

Builds and caches in-house libraries from local checkouts:

```bash
CALIB_SRC=~/source_builds CONAN_HOME=~/.calib-conan \
  bash ~/source_builds/camera_lidar_calibration/scripts/install-deps.sh
```

Dependency SHAs for `gtsam`, `gtsam_points`, `glim`, and `direct_visual_lidar_calibration` live in `scripts/clone-repos.sh` (update those constants when you bump stack libs).

Dependency order:

1. `gtsam`
2. `gtsam_points`
3. `glim` (includes `glim_cloud_fusion`)
4. `vlcal_align` (`direct_visual_lidar_calibration`)

When you change packaged sources in `glim` or `direct_visual_lidar_calibration`, **bump the Conan `version` in that repo's `conanfile.py`**, then update `scripts/install-deps.sh` (`GLIM_CONAN_VERSION` / `VLCAL_CONAN_VERSION`) and `camera_lidar_calibration/conanfile.py` (`requires(...)`). Run `install-deps.sh` again; Conan treats the new version as a new package and builds it (`--build=missing` on downstream steps). Same version with different sources is what leads to stale cache confusion.

The Conan profile (`conan/profiles/native-macos`) uses `compiler.version=13` for Conan Center binary compatibility. The numeric stack (`gtsam`, `gtsam_points`, `glim`, `vlcal_align`, and `clc_core`) is built from source with `-march=native` enabled by default (`CALIB_MARCH_NATIVE=True`). Set `CALIB_MARCH_NATIVE=False` to disable CPU-specific tuning.

Hybrid Homebrew integration (OpenMP, Qt hints for Conan; OpenCV 4 and Qt for the app) lives only in this repo under `conan/calib_deps.py` and `scripts/build-app.sh`. Conan library packages use Conan Center OpenCV 4.x; `build-app.sh` passes Homebrew `opencv@4` `OpenCV_DIR` / `Qt6_DIR` when configuring the app. If you upgrade `opencv@4`, rerun `install-deps.sh` to refresh `vlcal_align` in the Conan cache when needed.

## Step 2 — app shell

```bash
CALIB_SRC=~/source_builds CONAN_HOME=~/.calib-conan \
  bash ~/source_builds/camera_lidar_calibration/scripts/build-app.sh
```

Run:

```bash
~/source_builds/camera_lidar_calibration/build/clc_app/clc_app
```

### Fusion benchmark CLI (`clc_fusion`)

Same fusion defaults as the app (hardware thread count, 0.5 m max correspondence, nanosecond scan-start timestamps). Built alongside `clc_app` by `build-app.sh`:

```bash
~/source_builds/camera_lidar_calibration/build/tools/clc_fusion/clc_fusion \
  /path/to/pcd_dir \
  --glim-config ~/source_builds/glim/config \
  --output /tmp/fused.pcd
```

Use `--max-scans N` for a quick timing sample. Progress lines report load and per-scan fusion timing.

All `glim_cloud_fusion::FusionParams` fields are overridable on the CLI (`--help` lists them). Load the same values as a saved session with `--params /path/to/session.yaml`. Example tuning closer to DVLC dynamic integration:

```bash
clc_fusion /path/to/pcds --output fused.pcd \
  --ivox-resolution 0.05 --voxel-resolution 0.05 \
  --max-correspondence-dist 0.5
```

Batch fusion defaults to the **CT integrator** backend (`--fusion-backend integrator`) with vlcal-aligned defaults (see `clc_fusion -h`). Use `--fusion-backend slam` for CT-GICP odometry. Integrator flags include `--target-num-points`, `--min-distance` (accumulation range filter), `--integrator-ivox-resolution` (map leaf, default 1.0 m), and `--integrator-ivox-min-points-dist` (map cell spacing, default 0.05 m). Default scan time is nanoseconds + `ScanStart` (rotation-relative timestamps).

With SLAM, the iSAM2 smoother stays off by default (`enable_fixed_lag_smoother=false`); use `--enable-smoother` only if you need live-style pose smoothing.

### App workflow (v1)

1. **Session** — choose a session directory, **Load** / **Save** (`session.json` with calibration + inspection datasets, mask path, extrinsics, fusion/scan-time params).
2. **Calibration tab** — set image, PCD folder, intrinsics; edit global mask; tune fusion + scan time; **Run fusion** (live preview in the 3D viewer).
3. **Initial guess** — drag the pose gizmo and/or add Shift+pick 3D + image correspondences, then **Estimate from correspondences** (3+ pairs).
4. **Run alignment** (NID) — optimizes `T_camera_lidar`; viewer colors update during progress.
5. **Inspection tab** — separate test image/PCD paths; fuse and export colored PCD using the saved extrinsic (no NID by default).

Manual acceptance checks: [docs/UAT-checklist.md](docs/UAT-checklist.md).

### `psiviz` (in-repo Qt Quick / QRhi viewer)

Built automatically when `BUILD_CLC_APP=ON`. Targets:

- `psiviz` — static library + QML module (`PointCloudScene`, trackball camera, depth pick, pose gizmo).
- `psiviz_scene_test` — minimal render smoke test.

Unit tests for `clc_core` (mask, colormap, session I/O, single-scan fusion): `clc_core_tests` via CTest after configure.

Mask editor regression (loads `MaskEditorWindow`, synthetic structured scan, polygon with margin clicks outside the rendered image, asserts outline stays visible after close while `maskPolygonPending` is true):

```bash
cmake --build build --target clc_mask_editor_polygon_test
./build/clc_app/clc_mask_editor_polygon_test
# or: ctest --test-dir build -R clc_mask_editor_polygon_test
```

## Repositories / branches

| Project | psiori repo | Branch |
|---------|-------------|--------|
| gtsam | psiori/gtsam | feature/camera-lidar-calibration-libs |
| gtsam_points | psiori/gtsam_points | feature/camera-lidar-calibration-libs |
| glim | psiori/glim | feature/camera-lidar-calibration-libs |
| direct_visual_lidar_calibration | psiori/direct_visual_lidar_calibration | feature/camera-lidar-calibration-libs |
| camera_lidar_calibration | psiori/camera_lidar_calibration | feature/camera-lidar-calibration-libs |

### Optional automatic initial alignment

Install ONNX Runtime 1.32 or newer with its C++ headers and CMake package. On
macOS, `brew install onnxruntime` provides these. Conan supplies OpenGV and
OpenSSL when the optional feature is enabled. Build a separate tree with:

```bash
CALIB_AUTO_INITIAL_ALIGNMENT=True CALIB_BUILD_DIR="$PWD/build-auto" \
  bash scripts/build-app.sh
```

Under **Initial alignment**, select **Automatic ALIKED + LightGlue** and click
**Download models**. The app saves the models in the user's application data
directory (on macOS, `~/Library/Application Support/camera_lidar_calibration/models/bukuroo-1c577ac`).
You can also select models prepared using [the offline export instructions](tools/automatic_alignment/README.md).
Check **LiDAR mounted upside down** if
appropriate. Compute the initial alignment. The app uses each ready calibration
image and its image-time LiDAR pose. It searches 24 overlapping 140° equirectangular
views and a full panorama, estimates one transform, and replaces participating
correspondence lists only on success. The checkbox rotates each view 180° around
its viewing axis; it does not transform the cloud or change the LiDAR pose.

The 1024×512 matching panorama is formed from a 2048×1024 depth buffer that
suppresses returns behind nearby foreground points. Each coarse pixel retains
the closest surviving 3D point. Run NID separately if further refinement is
needed. The search can take several minutes on CPU; Cancel stops between model
calls and during pose estimation.

The model exporter uses Python through `uv`; the application does not require
Python at runtime. The automatic path remains unavailable when the build option
is off. A successful fit is an initial estimate: inspect the overlay before NID.
