#include <clc_core/automatic_alignment.hpp>
#include <clc_core/fusion_service.hpp>
#include <clc_core/nid_cloud_prep.hpp>
#include <clc_core/pcd_io.hpp>
#include <camera/create_camera.hpp>
#include <opencv2/imgcodecs.hpp>
#include <iostream>
int main(int argc, char** argv) {
  if (argc != 3 && !(argc == 4 && std::string(argv[3]) == "--upside-down")) {
    std::cerr << "usage: smoke session.yaml model-directory [--upside-down]\n";
    return 2;
  }
  clc::SessionData session;
  std::string error;
  if (!clc::load_session(argv[1], session, error)) {
    std::cerr << error << '\n';
    return 1;
  }
  clc::AutomaticAlignmentInput input;
  input.camera = camera::create_camera(session.camera.model, session.camera.intrinsics,
                                       session.camera.distortion_coeffs);
  input.options.extractor_path = std::string(argv[2]) + "/aliked.onnx";
  input.options.matcher_path = std::string(argv[2]) + "/lightglue.onnx";
  input.options.manifest_path = std::string(argv[2]) + "/model_contract.json";
  input.options.equirectangular_camera = session.camera.model == "equirectangular";
  input.options.lidar_mounted_upside_down = argc == 4 || session.lidar_mounted_upside_down;
  for (const auto& ds : session.calibration_datasets) {
    auto it = std::find_if(session.recordings.begin(), session.recordings.end(),
                           [&](const auto& r) { return r.id == ds.recording_id; });
    if (it == session.recordings.end() || ds.scan_before >= it->scan_poses.size()) {
      std::cerr << "unsupported dataset pose\n";
      return 1;
    }
    glim_cloud_fusion::DensePointCloud cloud;
    if (!clc::load_fused_dense_pcd(it->fused_cloud_path, cloud, error)) {
      std::cerr << error << '\n';
      return 1;
    }
    clc::transform_dense_cloud_from_world(cloud, it->scan_poses[ds.scan_before]);
    auto image = cv::imread(ds.image_path);
    std::vector<uint8_t> mask;
    if (!ds.image_mask.path.empty()) {
      auto m = cv::imread(ds.image_mask.path, cv::IMREAD_GRAYSCALE);
      if (!m.empty()) mask.assign(m.data, m.data + m.total());
    }
    input.datasets.push_back({ds.id, image, clc::dense_cloud_to_nid_frame(cloud), std::move(mask)});
  }
  auto result = clc::compute_automatic_initial_guess(
      input, [](const auto& s) { std::cout << s << std::endl; }, []() { return false; });
  std::cout << "ok=" << result.ok << " message=" << result.message << '\n';
  auto gt = session.T_camera_lidar;
  for (const auto& d : result.datasets) {
    int reference_inliers = 0;
    for (const auto& c : d.correspondences) {
      clc::Vec3d point = clc::transformPoint(gt, {c.x, c.y, c.z});
      if (point.z <= 0) continue;
      auto pixel = input.camera->project(Eigen::Vector3d(point.x, point.y, point.z));
      if ((pixel - Eigen::Vector2d(c.u, c.v)).norm() < 10.0) ++reference_inliers;
    }
    std::cout << d.id << " candidates=" << d.candidate_count << " inliers=" << d.inlier_count
              << " within 10px of reference=" << reference_inliers << '\n';
  }
  if (!result.ok) return 1;
  double trans = 0, rot = 0;
  for (int r = 0; r < 3; ++r) {
    trans += std::pow(result.T_camera_lidar(r, 3) - gt(r, 3), 2);
    for (int c = 0; c < 3; ++c) rot += std::pow(result.T_camera_lidar(r, c) - gt(r, c), 2);
  }
  std::cout << "translation error m=" << std::sqrt(trans) << " rotation matrix error=" << std::sqrt(rot)
            << '\n';
  return std::sqrt(trans) < 0.3 && std::sqrt(rot) < 0.1 ? 0 : 1;
}
