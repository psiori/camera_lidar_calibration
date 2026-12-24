#pragma once

#include <vector>

#include <clc/linalg.hpp>

namespace psiviz {

/// Pinhole frustum drawn in the camera image frame (+X right, +Y down, +Z optical axis).
struct CameraFrustumParams {
  bool valid{false};
  float fx{0.f};
  float fy{0.f};
  float cx{0.f};
  float cy{0.f};
  float image_width{0.f};
  float image_height{0.f};
  /// Extent along +Z from the camera origin in meters.
  float depth_m{1.f};
};

/// Camera frustum at a fixed pose in the point cloud frame.
struct PosedCameraFrustum {
  CameraFrustumParams intrinsics;
  clc::Mat4f cloud_from_camera{clc::Mat4f::identity()};
  bool active{false};
};

/// Non-interactive calibration overlays composited with the point cloud.
struct CalibrationSceneOverlayState {
  bool camera_triad{false};
  bool lidar_triad{false};
  clc::Mat4f lidar_pose{clc::Mat4f::identity()};
  CameraFrustumParams frustum{};
  std::vector<PosedCameraFrustum> camera_frustums;
};

}  // namespace psiviz
