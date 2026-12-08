#include <clc_core/full_pose_ransac.hpp>
#include <camera/create_camera.hpp>
#include <cmath>
#include <iostream>

int main() {
  auto camera = camera::create_camera("plumb_bob", {800, 800, 640, 480}, {0, 0, 0, 0, 0});
  std::vector<clc::PoseObservation> obs;
  for (int i = 0; i < 80; ++i) {
    Eigen::Vector3d p((i % 10 - 5) * 0.7, (i / 10 - 4) * 0.6, 8.0 + (i % 7));
    Eigen::Vector3d q = p + Eigen::Vector3d(3, 0, 0);
    auto uv = camera->project(q);
    if (i % 2 == 0) uv = Eigen::Vector2d(100 + (i * 137) % 1000, 60 + (i * 97) % 800);
    obs.push_back({uv, p, {1280, 960}});
  }
  auto r = clc::estimate_full_pose_ransac(camera, obs, 8000, 5.0, 12, 0.10, []() { return false; });
  if (!r.ok || (r.transform.translation() - Eigen::Vector3d(3, 0, 0)).norm() > 0.1 || r.inlier_count < 35) {
    std::cerr << "failed full pose with three metre offset: " << r.message << "\n";
    return 1;
  }
  auto cancelled = clc::estimate_full_pose_ransac(camera, obs, 100, 5.0, 12, 0.10, []() { return true; });
  if (cancelled.ok || !cancelled.cancelled) {
    std::cerr << "cancellation failed\n";
    return 1;
  }
  int cancel_checks = 0;
  auto cancelled_during_refinement = clc::estimate_full_pose_ransac(camera, obs, 8000, 5.0, 12, 0.10,
                                                                    [&]() { return ++cancel_checks > 8000; });
  if (cancelled_during_refinement.ok || !cancelled_during_refinement.cancelled || cancel_checks < 8002) {
    std::cerr << "refinement cancellation failed\n";
    return 1;
  }
  std::vector<clc::PoseObservation> ambiguous;
  for (int i = 0; i < 80; ++i) {
    Eigen::Vector3d p((i % 10 - 5) * 0.7, (i / 10 - 4) * 0.6, 8.0 + (i % 7));
    Eigen::Vector3d shift = (i < 40 ? Eigen::Vector3d(1, 0, 0) : Eigen::Vector3d(-1, 0, 0));
    ambiguous.push_back({camera->project(p + shift), p, {1280, 960}});
  }
  auto ambiguous_result =
      clc::estimate_full_pose_ransac(camera, ambiguous, 12000, 5.0, 12, 0.1, []() { return false; });
  if (ambiguous_result.ok) {
    std::cerr << "ambiguous poses accepted\n";
    return 1;
  }
  auto invalid = obs;
  invalid[0].pixel.x() = -1;
  if (clc::estimate_full_pose_ransac(camera, invalid, 100, 5.0, 12, 0.1, []() { return false; }).ok) {
    std::cerr << "out of bounds accepted\n";
    return 1;
  }
  auto line = obs;
  for (int i = 0; i < 80; ++i) line[i].point = Eigen::Vector3d(i * .1, 0, 10);
  if (clc::estimate_full_pose_ransac(camera, line, 100, 5.0, 12, 0.1, []() { return false; }).ok) {
    std::cerr << "collinear data accepted\n";
    return 1;
  }
  std::vector<clc::PoseObservation> concentrated;
  for (int i = 0; i < 30; ++i) {
    Eigen::Vector3d p((i % 5) * 0.01, (i / 5) * 0.01, 10.0 + (i % 3) * 0.1);
    concentrated.push_back({camera->project(p + Eigen::Vector3d(1, 0, 0)), p, {1280, 960}});
  }
  auto concentrated_result =
      clc::estimate_full_pose_ransac(camera, concentrated, 5000, 5.0, 12, 0.1, []() { return false; });
  if (concentrated_result.ok || concentrated_result.message != "weak image support") {
    std::cerr << "concentrated support not identified: " << concentrated_result.message << "\n";
    return 1;
  }
  auto sphere = camera::create_camera("equirectangular", {1024, 512}, {});
  std::vector<clc::PoseObservation> spherical;
  Eigen::Vector3d shift(0.3, -0.2, 0.5);
  for (int i = 0; i < 80; ++i) {
    double lon = (i % 10 - 5) * 0.45 + 2.8;
    double lat = (i / 10 - 4) * 0.15;
    Eigen::Vector3d ray(std::sin(lon) * std::cos(lat), std::sin(lat), std::cos(lon) * std::cos(lat));
    Eigen::Vector3d p = ray * (8.0 + i % 7) - shift;
    auto uv = sphere->project(p + shift);
    if (i % 4 == 0) uv.x() = std::fmod(uv.x() + 1024.0 + 1.5, 1024.0);
    spherical.push_back({uv, p, {1024, 512}});
  }
  auto sr =
      clc::estimate_full_pose_ransac(sphere, spherical, 4000, 5.0, 12, 0.1, []() { return false; }, true);
  if (!sr.ok || (sr.transform.translation() - shift).norm() > 0.12) {
    std::cerr << "spherical pose failed: " << sr.message << "\n";
    return 1;
  }
  return 0;
}
