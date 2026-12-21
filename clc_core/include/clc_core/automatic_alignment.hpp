#pragma once
#include <clc_core/session.hpp>
#include <camera/generic_camera_base.hpp>
#include <vlcal/common/frame_cpu.hpp>
#include <opencv2/core.hpp>
#include <functional>
#include <string>
#include <vector>
namespace clc {
struct AutomaticAlignmentOptions {
  std::string extractor_path, matcher_path, manifest_path;
  int panorama_width = 1024, panorama_height = 512, iterations = 20000, min_inliers = 12;
  double pixel_threshold = 5.0, min_fraction = 0.1, score_threshold = 0.05;
  bool equirectangular_camera = false;
  bool lidar_mounted_upside_down = false;
};
struct AutomaticAlignmentDataset {
  std::string id;
  cv::Mat image;
  vlcal::FrameCPU::ConstPtr cloud;
  std::vector<uint8_t> image_mask;
};
struct AutomaticAlignmentInput {
  camera::GenericCameraBase::ConstPtr camera;
  std::vector<AutomaticAlignmentDataset> datasets;
  AutomaticAlignmentOptions options;
};
struct DatasetMatchResult {
  std::string id;
  std::vector<PointCorrespondence> correspondences;
  size_t candidate_count = 0, inlier_count = 0;
};
struct AutomaticAlignmentResult {
  bool ok = false, cancelled = false;
  std::string message;
  Mat4d T_camera_lidar = Mat4d::identity();
  std::vector<DatasetMatchResult> datasets;
};
using AutomaticAlignmentProgressCallback = std::function<void(const std::string&)>;
using AutomaticAlignmentCancellationCheck = std::function<bool()>;
bool automatic_alignment_available();
bool apply_automatic_alignment_result(SessionData& session, const AutomaticAlignmentResult& result,
                                      std::string& error);
AutomaticAlignmentResult compute_automatic_initial_guess(const AutomaticAlignmentInput& input,
                                                         AutomaticAlignmentProgressCallback progress = {},
                                                         AutomaticAlignmentCancellationCheck cancelled = {});
}  // namespace clc
