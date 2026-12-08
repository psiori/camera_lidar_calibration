#include "../src/matching_views.hpp"
#include <cmath>
#include <iostream>
int main() {
  const auto views = clc::matching_views();
  if (views.size() != 24) {
    std::cerr << "expected 24 views\n";
    return 1;
  }
  for (int p = 0; p < 3; ++p)
    for (int y = 0; y < 8; ++y) {
      const auto& v = views[p * 8 + y];
      if (std::abs(v.yaw - y * M_PI / 4) > 1e-12 || std::abs(v.elevation - (p - 1) * M_PI / 4) > 1e-12)
        return 1;
    }
  auto forward = clc::matching_view_ray(0, 0, 0, 0);
  auto right = clc::matching_view_ray(0, 0, 70 * M_PI / 180, 0);
  auto up = clc::matching_view_ray(0, 0, 0, -70 * M_PI / 180);
  if ((forward - Eigen::Vector3d::UnitX()).norm() > 1e-12 ||
      std::abs(std::acos(forward.dot(right)) - 70 * M_PI / 180) > 1e-12 || up.z() <= 0)
    return 1;
  auto rotated_center = clc::matching_view_ray(0, 0, 0, 0, true);
  auto rotated_corner = clc::matching_view_ray(0.7, 0.4, 0.2, -0.3, true);
  auto opposite_corner = clc::matching_view_ray(0.7, 0.4, -0.2, 0.3, false);
  if ((rotated_center - forward).norm() > 1e-12 || (rotated_corner - opposite_corner).norm() > 1e-12) {
    std::cerr << "180-degree view rotation is wrong\n";
    return 1;
  }
  auto seam_left = clc::matching_panorama_pixel(Eigen::Vector3d(-1e-8, 0, -1), 2048, 1024);
  auto seam_right = clc::matching_panorama_pixel(Eigen::Vector3d(1e-8, 0, -1), 2048, 1024);
  auto north = clc::matching_panorama_pixel(Eigen::Vector3d(0, -1, 0), 2048, 1024);
  auto south = clc::matching_panorama_pixel(Eigen::Vector3d(0, 1, 0), 2048, 1024);
  if (!(seam_left.x() < 1 && seam_right.x() > 2047 && north.y() == 0 && south.y() == 1023)) {
    std::cerr << "invalid panorama seam or pole mapping\n";
    return 1;
  }
  return 0;
}
