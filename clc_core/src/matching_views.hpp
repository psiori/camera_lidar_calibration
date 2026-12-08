#pragma once
#include <Eigen/Geometry>
#include <array>
#include <algorithm>
#include <cmath>
namespace clc {
struct MatchingView {
  double yaw;
  double elevation;
};
inline std::array<MatchingView, 24> matching_views() {
  std::array<MatchingView, 24> result{};
  for (int p = -1; p <= 1; ++p)
    for (int y = 0; y < 8; ++y) result[(p + 1) * 8 + y] = {y * M_PI / 4, p * M_PI / 4};
  return result;
}
inline Eigen::Vector3d matching_view_ray(double yaw, double elevation, double longitude, double latitude,
                                         bool upside_down = false) {
  const Eigen::Vector3d forward(std::cos(elevation) * std::cos(yaw), std::cos(elevation) * std::sin(yaw),
                                std::sin(elevation));
  Eigen::Vector3d right(std::sin(yaw), -std::cos(yaw), 0);
  if (upside_down) right = -right;
  const Eigen::Vector3d down = forward.cross(right);
  return std::cos(latitude) * (std::cos(longitude) * forward + std::sin(longitude) * right) +
         std::sin(latitude) * down;
}
inline Eigen::Vector2d matching_panorama_pixel(const Eigen::Vector3d& ray, int width, int height) {
  const double longitude = std::atan2(ray.x(), ray.z());
  const double latitude = std::asin(std::clamp(ray.y(), -1.0, 1.0));
  return {(0.5 + longitude / (2 * M_PI)) * width,
          std::clamp((0.5 + latitude / M_PI) * height, 0.0, double(height - 1))};
}
}  // namespace clc
