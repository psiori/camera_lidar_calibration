#include <clc_core/automatic_alignment.hpp>
#include <algorithm>
#include <cmath>
#include <set>
namespace clc {
#ifdef CLC_AUTO_INITIAL_ALIGNMENT
AutomaticAlignmentResult compute_automatic_initial_guess_enabled(const AutomaticAlignmentInput&,
                                                                 AutomaticAlignmentProgressCallback,
                                                                 AutomaticAlignmentCancellationCheck);
#endif
bool apply_automatic_alignment_result(SessionData& session, const AutomaticAlignmentResult& result,
                                      std::string& error) {
  error.clear();
  if (!result.ok || result.cancelled || result.datasets.empty()) {
    error = "automatic alignment failed or was cancelled";
    return false;
  }
  for (double value : result.T_camera_lidar.m)
    if (!std::isfinite(value)) {
      error = "invalid alignment transform";
      return false;
    }
  std::set<std::string> ids;
  std::vector<DatasetEntry*> targets;
  for (const auto& item : result.datasets) {
    if (!ids.insert(item.id).second) {
      error = "duplicate dataset result";
      return false;
    }
    auto it = std::find_if(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                           [&](const auto& d) { return d.id == item.id; });
    if (it == session.calibration_datasets.end()) {
      error = "dataset changed during matching";
      return false;
    }
    targets.push_back(&*it);
  }
  for (size_t i = 0; i < targets.size(); ++i)
    targets[i]->correspondences = result.datasets[i].correspondences;
  session.T_camera_lidar_initial = result.T_camera_lidar;
  session.T_camera_lidar = result.T_camera_lidar;
  session.extrinsic_available = true;
  return true;
}
bool automatic_alignment_available() {
#ifdef CLC_AUTO_INITIAL_ALIGNMENT
  return true;
#else
  return false;
#endif
}
AutomaticAlignmentResult compute_automatic_initial_guess(const AutomaticAlignmentInput& input,
                                                         AutomaticAlignmentProgressCallback progress,
                                                         AutomaticAlignmentCancellationCheck cancelled) {
  if (!input.camera || input.datasets.empty()) {
    AutomaticAlignmentResult r;
    r.message = "camera and calibration datasets required";
    return r;
  }
  const auto& o = input.options;
  if (o.panorama_width < 64 || o.panorama_height < 32 || o.panorama_width > 8192 ||
      o.panorama_height > 4096 || o.iterations < 1 || o.iterations > 1000000 ||
      !std::isfinite(o.pixel_threshold) || o.pixel_threshold <= 0 || o.pixel_threshold > 1000 ||
      o.min_inliers < 3 || o.min_inliers > 100000 || !std::isfinite(o.min_fraction) || o.min_fraction < 0 ||
      o.min_fraction > 1 || !std::isfinite(o.score_threshold) || o.score_threshold < 0 ||
      o.score_threshold > 1) {
    AutomaticAlignmentResult r;
    r.message = "invalid automatic alignment settings";
    return r;
  }
#ifdef CLC_AUTO_INITIAL_ALIGNMENT
  return compute_automatic_initial_guess_enabled(input, progress, cancelled);
#else
  (void)progress;
  (void)cancelled;
  AutomaticAlignmentResult r;
  r.message = "automatic initial alignment is not enabled in this build";
  return r;
#endif
}
}  // namespace clc
