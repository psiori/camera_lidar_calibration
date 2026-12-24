// point_color_model.cpp — clc_core session, I/O, fusion, or calibration logic.

#include <clc_core/point_color_model.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "eigen_adapters.hpp"
#include <vlcal/common/estimate_fov.hpp>

namespace clc {
namespace {

double minViewCosine(const camera::GenericCameraBase::ConstPtr& camera, const cv::Mat& image) {
  if (!camera || image.empty()) {
    return 0.0;
  }
  return std::cos(vlcal::estimate_camera_fov(camera, {image.cols, image.rows}) + 0.5 * M_PI / 180.0);
}

bool sampleImageBgr(const camera::GenericCameraBase& camera, const cv::Mat& image, double min_nz, const Vec3d& point_camera, cv::Vec3b& pixel) {
  const Eigen::Vector3d point = detail::toEigen(point_camera);
  const double norm = std::sqrt(point.squaredNorm());
  if (norm > 1e-12 && point.z() / norm < min_nz) {
    return false;
  }

  const Eigen::Vector2d projected = camera.project(point);
  if (!(projected.x() >= 0. && projected.x() < image.cols && projected.y() >= 0. && projected.y() < image.rows)) {
    return false;
  }

  pixel = image.at<cv::Vec3b>(static_cast<int>(projected.y()), static_cast<int>(projected.x()));
  return true;
}

void writeCameraRgb(const cv::Vec3b& pixel, float* rgb) {
  rgb[0] = pixel[2] / 255.f;
  rgb[1] = pixel[1] / 255.f;
  rgb[2] = pixel[0] / 255.f;
}

}  // namespace

PreparedProjectionImage::PreparedProjectionImage(camera::GenericCameraBase::ConstPtr camera, const cv::Mat& image_bgr, const Mat4d& T_camera_cloud)
    : camera_(std::move(camera)), image_(image_bgr), T_camera_cloud_(T_camera_cloud), min_nz_(minViewCosine(camera_, image_)) {}

bool PreparedProjectionImage::sampleBgr(const Vec3d& point, cv::Vec3b& pixel) const {
  return camera_ && !image_.empty() && sampleImageBgr(*camera_, image_, min_nz_, transformPoint(T_camera_cloud_, point), pixel);
}

void projectRankedCameraRgb(const std::vector<Vec3d>& points, size_t first, size_t last, const std::vector<PreparedProjectionImage>& images,
                            std::vector<float>& rgb_out, std::vector<std::uint8_t>& assigned) {
  if (first > last || last > points.size() || last > assigned.size() || last > rgb_out.size() / 3) {
    throw std::invalid_argument("Invalid point range or output buffer sizes for camera projection");
  }
  if (first == last || images.empty()) {
    return;
  }

  constexpr size_t max_workers = 8;
  constexpr size_t points_per_worker = 4096;
  const size_t count = last - first;
  const size_t workers = std::min(max_workers, (count - 1) / points_per_worker + 1);
  const size_t chunk_size = count / workers;
  const size_t remainder = count % workers;
  const auto point_index = [=](size_t chunk) { return first + chunk * chunk_size + std::min(chunk, remainder); };

  // The factory cameras read their parameters and use a local projection object on every call.
  // Workers share those cameras and images, and each point index belongs to just one chunk.
  cv::parallel_for_(cv::Range(0, static_cast<int>(workers)), [&](const cv::Range& chunks) {
    const size_t end = point_index(chunks.end);
    for (size_t i = point_index(chunks.start); i < end; ++i) {
      if (assigned[i]) {
        continue;
      }

      for (const auto& image : images) {
        cv::Vec3b pixel;
        if (image.sampleBgr(points[i], pixel)) {
          writeCameraRgb(pixel, rgb_out.data() + i * 3);
          assigned[i] = 1;
          break;
        }
      }
    }
  }, static_cast<double>(workers));
}

void PointColorModel::setCamera(camera::GenericCameraBase::ConstPtr camera) {
  camera_ = std::move(camera);
  min_nz_ = 0.0;
}

void PointColorModel::setImage(const cv::Mat& image_bgr) {
  image_ = image_bgr;
  if (camera_ && !image_.empty()) {
    min_nz_ = minViewCosine(camera_, image_);
  }
}

void PointColorModel::setPoints(const std::vector<Vec3d>& points, const std::vector<double>& intensities) {
  points_ = points;
  intensities_ = intensities;
}

void PointColorModel::projectCameraRgb(const Mat4d& T_camera_lidar, std::vector<float>& rgb_out) const {
  const size_t n = points_.size();
  rgb_out.resize(n * 3);
  if (!camera_ || image_.empty() || n == 0) {
    std::fill(rgb_out.begin(), rgb_out.end(), 0.f);
    return;
  }

  for (size_t i = 0; i < n; ++i) {
    cv::Vec3b pixel;
    float* const rgb = rgb_out.data() + i * 3;
    if (sampleImageBgr(*camera_, image_, min_nz_, transformPoint(T_camera_lidar, points_[i]), pixel)) {
      writeCameraRgb(pixel, rgb);
    } else {
      std::fill_n(rgb, 3, 0.f);
    }
  }
}

}  // namespace clc
