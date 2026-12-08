#include <clc_core/intensity_projection.hpp>
#include <Eigen/Core>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

int main() {
  std::vector<Eigen::Vector4d> pts{{0, 0, 2, 1}, {0, 0, 4, 1}, {-0.00000001, 0, -2, 1}};
  auto cloud = std::make_shared<vlcal::FrameCPU>(pts);
  cloud->add_intensities(std::vector<double>{0.2, 0.8, 0.5});
  auto projection = clc::render_intensity_panorama(cloud, 360, 180);
  int index = -1;
  if (!clc::lookup_projected_point(projection, {180, 90}, index) || index != 0) {
    std::cerr << "nearest point missing\n";
    return 1;
  }
  if (!clc::lookup_projected_point(projection, {0, 90}, index) || index != 2) {
    std::cerr << "rear point missing\n";
    return 1;
  }
  if (clc::lookup_projected_point(projection, {20, 20}, index) ||
      clc::lookup_projected_point(projection, {NAN, 0}, index)) {
    std::cerr << "invalid point accepted\n";
    return 1;
  }
  std::vector<Eigen::Vector4d> bad_pts{{NAN, 0, 1, 1}};
  auto bad = std::make_shared<vlcal::FrameCPU>(bad_pts);
  bad->add_intensities(std::vector<double>{0.5});
  bool rejected = false;
  try {
    clc::render_intensity_panorama(bad, 360, 180);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  if (!rejected) {
    std::cerr << "non-finite point accepted\n";
    return 1;
  }
  return 0;
}
