// dataset_util.cpp — clc_core session, I/O, fusion, or calibration logic.

#include <clc_core/dataset_util.hpp>

#include <clc_core/pcd_io.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

#include "eigen_adapters.hpp"

namespace clc {

bool associate_image_with_scans(const std::string& image_path,
                                const std::vector<std::string>& scan_paths,
                                PoseAssociationMode mode,
                                ScanAssociation& association,
                                std::string& error) {
  error.clear();
  double image_stamp = 0.0;
  if (!parse_image_filename_stamp(std::filesystem::path(image_path).filename().string(), image_stamp)) {
    error = "cannot parse image timestamp: " + image_path;
    return false;
  }
  std::vector<double> stamps;
  stamps.reserve(scan_paths.size());
  for (const auto& path : scan_paths) {
    double stamp = 0.0;
    if (!parse_pcd_filename_stamp(std::filesystem::path(path).filename().string(), stamp)) {
      error = "cannot parse scan timestamp: " + path;
      return false;
    }
    if (!stamps.empty() && stamp < stamps.back()) {
      error = "scan timestamps are not ordered";
      return false;
    }
    stamps.push_back(stamp);
  }
  if (stamps.empty()) {
    error = "no scans available";
    return false;
  }
  const auto next = std::lower_bound(stamps.begin(), stamps.end(), image_stamp);
  std::size_t before = 0;
  std::size_t after = 0;
  if (next != stamps.end() && *next == image_stamp) {
    before = after = static_cast<std::size_t>(next - stamps.begin());
  } else if (mode == PoseAssociationMode::Interpolate) {
    if (next == stamps.begin() || next == stamps.end()) {
      error = "image requires scans before and after its timestamp";
      return false;
    }
    after = static_cast<std::size_t>(next - stamps.begin());
    before = after - 1;
  } else if (next == stamps.begin()) {
    before = after = 0;
  } else if (next == stamps.end()) {
    before = after = stamps.size() - 1;
  } else {
    const auto upper = static_cast<std::size_t>(next - stamps.begin());
    before = after = image_stamp - stamps[upper - 1] <= stamps[upper] - image_stamp ? upper - 1 : upper;
  }
  if (std::abs(image_stamp - stamps[before]) > 1.0 || std::abs(stamps[after] - image_stamp) > 1.0) {
    error = "required scan is more than one second from the image";
    return false;
  }
  association = {before, after, image_stamp, stamps[before], stamps[after]};
  return true;
}

bool associated_scan_pose(const ScanAssociation& association,
                          const std::vector<Mat4d>& scan_poses,
                          Mat4d& world_from_lidar,
                          std::string& error) {
  error.clear();
  if (association.before >= scan_poses.size() || association.after >= scan_poses.size() ||
      association.before > association.after) {
    error = "scan pose is missing";
    return false;
  }
  const auto valid_pose = [](const Mat4d& pose) {
    return std::all_of(pose.m, pose.m + 16, [](double value) { return std::isfinite(value); });
  };
  if (!valid_pose(scan_poses[association.before]) || !valid_pose(scan_poses[association.after])) {
    error = "scan pose contains invalid values";
    return false;
  }
  if (association.before == association.after) {
    world_from_lidar = scan_poses[association.before];
    return true;
  }
  if (association.after_stamp <= association.before_stamp ||
      association.image_stamp < association.before_stamp || association.image_stamp > association.after_stamp) {
    error = "invalid timestamps for scan pose interpolation";
    return false;
  }
  const double fraction = (association.image_stamp - association.before_stamp) /
                          (association.after_stamp - association.before_stamp);
  const Eigen::Isometry3d before = detail::toIsometry(scan_poses[association.before]);
  const Eigen::Isometry3d after = detail::toIsometry(scan_poses[association.after]);
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = (1.0 - fraction) * before.translation() + fraction * after.translation();
  pose.linear() = Eigen::Quaterniond(before.linear()).slerp(fraction, Eigen::Quaterniond(after.linear())).toRotationMatrix();
  world_from_lidar = detail::fromIsometry(pose);
  return true;
}

std::string dataset_id_from_first_scan(const std::vector<std::string>& sorted_pcd_paths) {
  if (sorted_pcd_paths.empty()) {
    return {};
  }
  return std::filesystem::path(sorted_pcd_paths.front()).stem().string();
}

bool dataset_pickable(const DatasetEntry& dataset) {
  if (dataset.image_path.empty() || dataset.geometry_error) {
    return false;
  }
  return !dataset.pcd_paths.empty() || !dataset.cloud_directory.empty();
}

bool dataset_is_single_scan(const DatasetEntry& dataset) {
  return dataset.pcd_paths.size() == 1;
}

bool session_has_multi_scan_dataset(const SessionData& session) {
  return std::any_of(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                     [](const DatasetEntry& ds) { return ds.pcd_paths.size() > 1; });
}

void session_structured_scan_reference(const SessionData& session, int& width, int& height) {
  width = 0;
  height = 0;
  if (!session_has_multi_scan_dataset(session)) {
    return;
  }
  width = session.reference_scan_width;
  height = session.reference_scan_height;
}

void clear_session_structured_scan_reference_if_no_multi_scan(SessionData& session) {
  if (!session_has_multi_scan_dataset(session)) {
    reset_session_structured_scan_reference(session);
  }
}

void reset_session_structured_scan_reference(SessionData& session) {
  session.reference_scan_width = 0;
  session.reference_scan_height = 0;
  session.global_mask = {};
}

bool session_has_calibration_datasets(const SessionData& session) {
  return std::any_of(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                     [](const DatasetEntry& ds) { return !calibration_dataset_is_placeholder(ds); });
}

bool dataset_fused_cloud_file_present(const DatasetEntry& dataset) {
  if (dataset.fused_cloud_path.empty()) {
    return false;
  }
  return std::filesystem::exists(dataset.fused_cloud_path);
}

void sync_dataset_fusion_status(DatasetEntry& dataset) {
  if (dataset.geometry_error) {
    return;
  }
  if (!dataset.fused_cloud_path.empty()) {
    dataset.fusion_complete = dataset_fused_cloud_file_present(dataset);
    return;
  }
  if (dataset.pcd_paths.size() == 1) {
    dataset.fusion_complete = true;
    return;
  }
  // Multi-scan without a fused artifact: keep fusion_complete from session or in-memory fusion.
}

bool validate_dataset_image_first_scan_time(const DatasetEntry& dataset, std::string& error) {
  error.clear();
  if (dataset.pcd_paths.size() <= 1) {
    return true;
  }
  if (dataset.image_path.empty()) {
    return true;
  }

  double first_scan_stamp = 0.0;
  const auto first_scan_name = std::filesystem::path(dataset.pcd_paths.front()).filename().string();
  if (!parse_pcd_filename_stamp(first_scan_name, first_scan_stamp)) {
    error = "cannot parse UTC timestamp from first scan filename: " + dataset.pcd_paths.front();
    return false;
  }

  double image_stamp = 0.0;
  const auto image_name = std::filesystem::path(dataset.image_path).filename().string();
  if (!parse_image_filename_stamp(image_name, image_stamp)) {
    error =
      "camera image filename does not match UTC timestamp pattern "
      "(YYYY-MM-DDTHH_MM_SS_mmmZ.<png|jpg|…>): " +
      dataset.image_path;
    return false;
  }

  const double delta_seconds = std::abs(image_stamp - first_scan_stamp);
  if (delta_seconds > k_dataset_image_first_scan_max_delta_seconds) {
    const int delta_ms = static_cast<int>(std::lround(delta_seconds * 1000.0));
    error = "camera image timestamp differs from first scan by " + std::to_string(delta_ms) +
            " ms (maximum " +
            std::to_string(static_cast<int>(k_dataset_image_first_scan_max_delta_seconds * 1000.0)) +
            " ms)";
    return false;
  }
  return true;
}

bool dataset_ready(const DatasetEntry& dataset) {
  return dataset_not_ready_reasons(dataset).empty();
}

std::vector<std::string> dataset_not_ready_reasons(const DatasetEntry& dataset) {
  std::vector<std::string> reasons;
  if (dataset.image_path.empty()) {
    reasons.push_back("camera image not set");
  }
  if (dataset.cloud_directory.empty()) {
    reasons.push_back("LiDAR scan path not set");
  }
  if (dataset.geometry_error) {
    reasons.push_back("scan geometry error (fix paths or structured scan dimensions)");
  }
  if (!reasons.empty()) {
    return reasons;
  }
  if (dataset.pcd_paths.empty()) {
    reasons.push_back("no LiDAR scans loaded");
    return reasons;
  }
  if (dataset.pcd_paths.size() == 1) {
    if (dataset.fusion_complete) {
      return {};
    }
    reasons.push_back("single-scan catalog not synced (reload scan path)");
    return reasons;
  }
  if (!dataset.fused_cloud_path.empty()) {
    if (dataset_fused_cloud_file_present(dataset)) {
      return {};
    }
    reasons.push_back("fused cloud file missing: " + dataset.fused_cloud_path);
    return reasons;
  }
  reasons.push_back("multi-scan fusion not complete (run fusion on the Datasets tab)");
  return reasons;
}

bool calibration_dataset_is_placeholder(const DatasetEntry& dataset) {
  return dataset.image_path.empty() && dataset.cloud_directory.empty() && dataset.pcd_paths.empty() &&
         dataset.fused_cloud_path.empty() && dataset.correspondences.empty();
}

void prune_placeholder_calibration_datasets(SessionData& session) {
  const bool has_real = std::any_of(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                                    [](const DatasetEntry& d) { return !calibration_dataset_is_placeholder(d); });
  if (!has_real) {
    return;
  }
  session.calibration_datasets.erase(
    std::remove_if(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                   [](const DatasetEntry& d) { return calibration_dataset_is_placeholder(d); }),
    session.calibration_datasets.end());
}

bool calibration_dataset_id_unique(const SessionData& session, const std::string& id, int skip_index) {
  if (id.empty()) {
    return true;
  }
  for (int i = 0; i < static_cast<int>(session.calibration_datasets.size()); ++i) {
    if (i == skip_index) {
      continue;
    }
    const auto& ds = session.calibration_datasets[static_cast<std::size_t>(i)];
    if (calibration_dataset_is_placeholder(ds)) {
      continue;
    }
    if (ds.id == id) {
      return false;
    }
  }
  return true;
}

void erase_placeholder_calibration_datasets(SessionData& session) {
  session.calibration_datasets.erase(
      std::remove_if(session.calibration_datasets.begin(), session.calibration_datasets.end(),
                     [](const DatasetEntry& d) { return calibration_dataset_is_placeholder(d); }),
      session.calibration_datasets.end());
}

void sync_calibration_dataset_identity(DatasetEntry& dataset) {
  if (calibration_dataset_is_placeholder(dataset)) {
    dataset.id.clear();
    return;
  }
  if (dataset.id.empty() && !dataset.pcd_paths.empty()) {
    dataset.id = dataset_id_from_first_scan(dataset.pcd_paths);
  }
}

}  // namespace clc
