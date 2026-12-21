#include <clc_core/intensity_projection.hpp>
#include <camera/create_camera.hpp>
#include <vlcal/preprocess/generate_lidar_image.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace clc {
IntensityProjection render_intensity_panorama(const vlcal::FrameCPU::ConstPtr& cloud, int width, int height) {
  if (!cloud || !cloud->intensities || width <= 0 || height <= 0) {
    throw std::invalid_argument("valid cloud, intensities and panorama dimensions required");
  }
  for (int i = 0; i < cloud->size(); ++i) {
    if (!cloud->points[i].allFinite() || !std::isfinite(cloud->intensities[i]))
      throw std::invalid_argument("cloud contains non-finite data");
  }
  auto camera = camera::create_camera("equirectangular", {double(width), double(height)}, {});
  auto images = vlcal::generate_lidar_image(camera, {width, height}, Eigen::Isometry3d::Identity(), cloud);
  // vlcal estimates the field of view numerically and can exclude directions
  // near the rear seam. Render a second view rotated about the same origin,
  // then map its surviving points back into the original panorama.
  Eigen::Isometry3d rotated = Eigen::Isometry3d::Identity();
  rotated.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitY()).toRotationMatrix();
  auto rear = vlcal::generate_lidar_image(camera, {width, height}, rotated, cloud);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      int i = rear.second.at<int>(y, x);
      if (i < 0) continue;
      const auto point = cloud->points[i].head<3>();
      const auto uv = camera->project(point);
      if (!uv.allFinite()) continue;
      int u = static_cast<int>(uv.x());
      int v = static_cast<int>(uv.y());
      if (u == width) u = 0;
      if (u < 0 || u >= width || v < 0 || v >= height) continue;
      int existing = images.second.at<int>(v, u);
      if (existing >= 0 && cloud->points[existing].head<3>().squaredNorm() <= point.squaredNorm()) continue;
      images.second.at<int>(v, u) = i;
      images.first.at<double>(v, u) = cloud->intensities[i];
    }
  }
  // A sparse foreground surface may leave gaps between samples. Compare each
  // return with the nearest return in adjacent angular pixels as well as its
  // own pixel. Keep a depth tolerance to avoid erasing sloped surfaces.
  const cv::Mat source_indices = images.second.clone();
  // Match the angular footprint of one pixel at the standard 2048×1024 size.
  const int radius_x = width / 2048;
  const int radius_y = height / 1024;
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const int current = source_indices.at<int>(y, x);
      if (current < 0) continue;
      double closest = cloud->points[current].head<3>().norm();
      for (int dy = -radius_y; dy <= radius_y; ++dy) {
        const int ny = y + dy;
        if (ny < 0 || ny >= height) continue;
        for (int dx = -radius_x; dx <= radius_x; ++dx) {
          const int nx = (x + dx + width) % width;
          const int neighbor = source_indices.at<int>(ny, nx);
          if (neighbor >= 0) closest = std::min(closest, cloud->points[neighbor].head<3>().norm());
        }
      }
      const double depth = cloud->points[current].head<3>().norm();
      if (depth > closest + 0.1 + 0.02 * closest) {
        images.second.at<int>(y, x) = -1;
        images.first.at<double>(y, x) = 0.0;
      }
    }
  }
  return {images.first, images.second};
}

IntensityProjection coarsen_intensity_panorama(const IntensityProjection& source,
                                               const vlcal::FrameCPU::ConstPtr& cloud, int factor) {
  if (!cloud || factor < 1 || source.point_indices.empty() || source.point_indices.type() != CV_32SC1 ||
      source.intensity.type() != CV_64FC1 || source.intensity.size() != source.point_indices.size() ||
      source.point_indices.cols % factor || source.point_indices.rows % factor)
    throw std::invalid_argument("invalid intensity panorama for coarsening");
  const int width = source.point_indices.cols / factor, height = source.point_indices.rows / factor;
  IntensityProjection result{cv::Mat::zeros(height, width, CV_64FC1),
                             cv::Mat(height, width, CV_32SC1, cv::Scalar(-1))};
  for (int y = 0; y < height; ++y)
    for (int x = 0; x < width; ++x) {
      double nearest = std::numeric_limits<double>::infinity();
      for (int dy = 0; dy < factor; ++dy)
        for (int dx = 0; dx < factor; ++dx) {
          const int sy = y * factor + dy, sx = x * factor + dx;
          const int index = source.point_indices.at<int>(sy, sx);
          if (index < 0) continue;
          if (index >= cloud->size()) throw std::invalid_argument("invalid panorama point index");
          const double depth = cloud->points[index].head<3>().squaredNorm();
          if (depth < nearest) {
            nearest = depth;
            result.point_indices.at<int>(y, x) = index;
            result.intensity.at<double>(y, x) = source.intensity.at<double>(sy, sx);
          }
        }
    }
  return result;
}

bool lookup_projected_point(const IntensityProjection& projection, const cv::Point2f& pixel, int& index) {
  index = -1;
  const auto& map = projection.point_indices;
  if (map.empty() || map.type() != CV_32SC1 || !std::isfinite(pixel.x) || !std::isfinite(pixel.y) ||
      pixel.y < -0.5 || pixel.y >= map.rows - 0.5 || pixel.x < -0.5 || pixel.x >= map.cols + 0.5)
    return false;
  int x = static_cast<int>(std::floor(pixel.x + 0.5));
  int y = static_cast<int>(std::floor(pixel.y + 0.5));
  x = (x + map.cols) % map.cols;
  index = map.at<int>(y, x);
  return index >= 0;
}
}  // namespace clc
