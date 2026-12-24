#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <clc/linalg.hpp>
#include <camera/generic_camera_base.hpp>
#include <opencv2/core.hpp>

namespace clc {

/// One BGR image and its camera, prepared for projection from shared cloud coordinates.
/// The image shares storage with image_bgr. Its pixels and camera must be safe for concurrent reads.
class PreparedProjectionImage {
 public:
  PreparedProjectionImage(camera::GenericCameraBase::ConstPtr camera, const cv::Mat& image_bgr, const Mat4d& T_camera_cloud);

  /// Returns true if the image covers point, and writes the sampled BGR pixel in that case.
  bool sampleBgr(const Vec3d& point, cv::Vec3b& pixel) const;

 private:
  camera::GenericCameraBase::ConstPtr camera_;
  cv::Mat image_;
  Mat4d T_camera_cloud_;
  double min_nz_;
};

/// Projects the half-open point range [first, last) using the first covering image in the batch.
/// Initialize rgb_out (three floats per point) and assigned (one byte per point) to zero before
/// the first batch. Keep both buffers between batches and pass the batches in rank order.
/// The buffers use full-cloud indices. Points outside the range or already assigned retain their values.
void projectRankedCameraRgb(const std::vector<Vec3d>& points, size_t first, size_t last, const std::vector<PreparedProjectionImage>& images,
                            std::vector<float>& rgb_out, std::vector<std::uint8_t>& assigned);

/// Qt-free camera–lidar color projection (vlcal PointsColorUpdater logic).
class PointColorModel {
 public:
  void setCamera(camera::GenericCameraBase::ConstPtr camera);
  void setImage(const cv::Mat& image_bgr);
  void setPoints(const std::vector<Vec3d>& points, const std::vector<double>& intensities);

  /// Per-point camera RGB in [0, 1] (black when not visible in the image). Blend with intensity colormap on the GPU.
  void projectCameraRgb(const Mat4d& T_camera_lidar, std::vector<float>& rgb_out) const;

  bool ready() const { return camera_ && !image_.empty() && !points_.empty(); }
  size_t pointCount() const { return points_.size(); }

 private:
  camera::GenericCameraBase::ConstPtr camera_;
  cv::Mat image_;
  std::vector<Vec3d> points_;
  std::vector<double> intensities_;
  double min_nz_ = 0.0;
};

}  // namespace clc
