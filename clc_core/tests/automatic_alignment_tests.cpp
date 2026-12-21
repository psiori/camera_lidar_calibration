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
  std::vector<Eigen::Vector4d> occlusion_points{{0, 0, 2, 1}, {0.08, 0, 4, 1}, {2, 0, 4, 1}};
  auto occlusion_cloud = std::make_shared<vlcal::FrameCPU>(occlusion_points);
  occlusion_cloud->add_intensities(std::vector<double>{0.2, 0.8, 0.5});
  auto lowres = clc::render_intensity_panorama(occlusion_cloud, 360, 180);
  if (!clc::lookup_projected_point(lowres, {181, 90}, index) || index != 1) {
    std::cerr << "coarse angular pixels caused excess culling\n";
    return 1;
  }
  std::vector<Eigen::Vector4d> standard_points{{0, 0, 2, 1}, {0.013, 0, 4, 1}, {2, 0, 4, 1}};
  auto standard_cloud = std::make_shared<vlcal::FrameCPU>(standard_points);
  standard_cloud->add_intensities(std::vector<double>{0.2, 0.8, 0.5});
  auto occlusion = clc::render_intensity_panorama(standard_cloud, 2048, 1024);
  if (clc::lookup_projected_point(occlusion, {1025, 512}, index)) {
    std::cerr << "neighboring background point was not culled\n";
    return 1;
  }
  if (!clc::lookup_projected_point(occlusion, {1175, 512}, index) || index != 2) {
    std::cerr << "separate background point was removed\n";
    return 1;
  }
  std::vector<Eigen::Vector4d> highres_points{{0, 0, 2, 1}, {0.014, 0, 4, 1}};
  auto highres_cloud = std::make_shared<vlcal::FrameCPU>(highres_points);
  highres_cloud->add_intensities(std::vector<double>{0.2, 0.8});
  auto highres = clc::render_intensity_panorama(highres_cloud, 4096, 2048);
  if (clc::lookup_projected_point(highres, {2050, 1024}, index)) {
    std::cerr << "hidden point survived at high angular resolution\n";
    return 1;
  }
  clc::IntensityProjection fine;
  fine.intensity = cv::Mat::zeros(2, 2, CV_64FC1);
  fine.point_indices = cv::Mat(2, 2, CV_32SC1, cv::Scalar(-1));
  fine.point_indices.at<int>(0, 0) = 1;
  fine.intensity.at<double>(0, 0) = 0.8;
  fine.point_indices.at<int>(1, 1) = 0;
  fine.intensity.at<double>(1, 1) = 0.2;
  auto coarse = clc::coarsen_intensity_panorama(fine, occlusion_cloud, 2);
  if (coarse.point_indices.at<int>(0, 0) != 0 || std::abs(coarse.intensity.at<double>(0, 0) - 0.2) > 1e-12) {
    std::cerr << "coarse depth buffer did not keep the nearest point\n";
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
