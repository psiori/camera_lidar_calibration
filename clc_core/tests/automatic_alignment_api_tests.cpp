#include <clc_core/automatic_alignment.hpp>
#include <camera/create_camera.hpp>
#include <iostream>
#include <filesystem>
#include <fstream>
int main() {
  clc::AutomaticAlignmentInput input;
  input.camera = camera::create_camera("plumb_bob", {800, 800, 640, 480}, {0, 0, 0, 0, 0});
  auto result = clc::compute_automatic_initial_guess(input, {}, {});
  if (result.ok || result.message.empty()) {
    std::cerr << "missing input accepted\n";
    return 1;
  }
  if (clc::automatic_alignment_available()) {
    clc::AutomaticAlignmentDataset d;
    d.id = "a";
    d.image = cv::Mat::zeros(2, 2, CV_8UC3);
    d.cloud = std::make_shared<vlcal::FrameCPU>();
    input.datasets.push_back(d);
    input.options.manifest_path = "/this/model/does/not/exist.json";
    auto missing = clc::compute_automatic_initial_guess(input, {}, {});
    if (missing.ok || missing.message.find("manifest") == std::string::npos) {
      std::cerr << "missing manifest not rejected\n";
      return 1;
    }
    auto dir = std::filesystem::temp_directory_path();
    auto manifest = dir / "clc_auto_invalid_manifest.json",
         extractor = dir / "clc_auto_invalid_extractor.onnx", matcher = dir / "clc_auto_invalid_matcher.onnx";
    {
      std::ofstream f(manifest);
      f << R"({"version":1,"variant":"aliked-n16-lightglue","extractor_sha256":"incorrect","matcher_sha256":"incorrect"})";
    }
    {
      std::ofstream f(extractor);
      f << "invalid";
    }
    {
      std::ofstream f(matcher);
      f << "invalid";
    }
    input.options.manifest_path = manifest.string();
    input.options.extractor_path = extractor.string();
    input.options.matcher_path = matcher.string();
    auto mismatch = clc::compute_automatic_initial_guess(input, {}, {});
    std::filesystem::remove(manifest);
    std::filesystem::remove(extractor);
    std::filesystem::remove(matcher);
    if (mismatch.ok || mismatch.message.find("checksum") == std::string::npos) {
      std::cerr << "wrong model checksum accepted\n";
      return 1;
    }
  }
  clc::SessionData session;
  if (session.lidar_mounted_upside_down) {
    std::cerr << "upside-down should default to false\n";
    return 1;
  }
  clc::DatasetEntry a;
  a.id = "a";
  a.correspondences.push_back({1, 2, 3, 4, 5});
  clc::DatasetEntry b;
  b.id = "b";
  b.correspondences.push_back({4, 5, 6, 7, 8});
  session.calibration_datasets = {a, b};
  clc::AutomaticAlignmentResult failure;
  failure.message = "failed";
  std::string error;
  if (clc::apply_automatic_alignment_result(session, failure, error) ||
      session.calibration_datasets[0].correspondences.size() != 1) {
    std::cerr << "failure changed state\n";
    return 1;
  }
  clc::AutomaticAlignmentResult success;
  success.ok = true;
  success.datasets.push_back({"a", {}, 0, 0});
  if (!clc::apply_automatic_alignment_result(session, success, error) ||
      !session.calibration_datasets[0].correspondences.empty() ||
      session.calibration_datasets[1].correspondences.size() != 1 || !session.extrinsic_available) {
    std::cerr << "success update incorrect\n";
    return 1;
  }
  auto path = std::filesystem::temp_directory_path() / "clc_auto_alignment_session_test.yaml";
  session.automatic_model_directory = "/models/test";
  session.lidar_mounted_upside_down = true;
  session.automatic_ransac_iterations = 3210;
  session.automatic_pixel_threshold = 7.5;
  session.automatic_min_inliers = 15;
  session.automatic_min_fraction = 0.15;
  session.scan_time.scan_duration = 0.1;
  for (auto& d : session.calibration_datasets) d.fusion_params.scan_time.scan_duration = 0.1;
  if (!clc::save_session(path.string(), session)) {
    std::cerr << "session save failed\n";
    return 1;
  }
  clc::SessionData loaded;
  if (!clc::load_session(path.string(), loaded, error) ||
      (!loaded.lidar_mounted_upside_down || loaded.automatic_model_directory != "/models/test" ||
       loaded.automatic_ransac_iterations != 3210 || loaded.automatic_pixel_threshold != 7.5 ||
       loaded.automatic_min_inliers != 15 || loaded.automatic_min_fraction != 0.15)) {
    std::cerr << "session load failed: " << error << "\n";
    return 1;
  }
  std::filesystem::remove(path);
  return 0;
}
