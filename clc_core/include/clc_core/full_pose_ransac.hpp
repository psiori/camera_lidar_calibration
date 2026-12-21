#pragma once
#include <camera/generic_camera_base.hpp>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <functional>
#include <string>
#include <vector>
namespace clc {
struct PoseObservation {
  Eigen::Vector2d pixel;
  Eigen::Vector3d point;
  cv::Size image_size;
};
struct FullPoseEstimate {
  bool ok = false;
  bool cancelled = false;
  std::string message;
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  std::vector<bool> inliers;
  int inlier_count = 0;
};
FullPoseEstimate estimate_full_pose_ransac(const camera::GenericCameraBase::ConstPtr& camera,
                                           const std::vector<PoseObservation>& observations, int iterations,
                                           double pixel_threshold, int min_inliers, double min_fraction,
                                           const std::function<bool()>& cancelled,
                                           bool equirectangular = false);
}  // namespace clc
