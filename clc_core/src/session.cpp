// session.cpp — clc_core session, I/O, fusion, or calibration logic.

#include <clc_core/session.hpp>

#include <clc_core/dataset_util.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <clc_core/range_image.hpp>

#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>

namespace clc {

namespace {

// Keep one set of session fields and validation rules for both file formats.
void emit_yaml(YAML::Emitter& out, const nlohmann::json& value) {
  if (value.is_object()) {
    out << YAML::BeginMap;
    for (auto it = value.begin(); it != value.end(); ++it) {
      out << YAML::Key << it.key() << YAML::Value;
      emit_yaml(out, it.value());
    }
    out << YAML::EndMap;
  } else if (value.is_array()) {
    out << YAML::BeginSeq;
    for (const auto& item : value) {
      emit_yaml(out, item);
    }
    out << YAML::EndSeq;
  } else if (value.is_string()) {
    out << YAML::DoubleQuoted << value.get_ref<const std::string&>();
  } else if (value.is_null() || (value.is_number_float() && !std::isfinite(value.get<double>()))) {
    out << YAML::Null;
  } else {
    // Keep the shortest decimal spelling that preserves the stored value.
    std::string scalar = value.dump();
    const auto exponent = scalar.find('e');
    if (value.is_number_float() && exponent != std::string::npos && scalar.find('.') == std::string::npos) {
      scalar.insert(exponent, ".0");
    }
    out << scalar;
  }
}

nlohmann::json yaml_to_json(const YAML::Node& node, unsigned depth, std::size_t& remaining_nodes) {
  // Bound the work needed to expand nested or repeated YAML aliases.
  if (depth > 64 || remaining_nodes == 0) {
    throw std::runtime_error("YAML session is too deeply nested or expands to too many values");
  }
  --remaining_nodes;
  if (node.IsMap()) {
    auto result = nlohmann::json::object();
    for (const auto& entry : node) {
      result[entry.first.as<std::string>()] = yaml_to_json(entry.second, depth + 1, remaining_nodes);
    }
    return result;
  }
  if (node.IsSequence()) {
    auto result = nlohmann::json::array();
    for (const auto& item : node) {
      result.push_back(yaml_to_json(item, depth + 1, remaining_nodes));
    }
    return result;
  }
  if (node.IsNull()) return nullptr;
  const auto& scalar = node.Scalar();
  const auto& tag = node.Tag();
  if (tag == "!" || tag == "tag:yaml.org,2002:str") return scalar;
  auto value = nlohmann::json::parse(scalar, nullptr, false);
  if (value.is_boolean() || value.is_number()) return value;
  const double number = node.as<double>(NAN);
  if (std::isfinite(number)) return number;
  return scalar;
}

nlohmann::json read_session_fields(std::istream& input, bool is_json) {
  if (is_json) return nlohmann::json::parse(input);
  const auto docs = YAML::LoadAll(input);
  if (docs.size() != 1) {
    throw std::runtime_error("expected one YAML document");
  }
  std::size_t remaining_nodes = 1'000'000;
  return yaml_to_json(docs.front(), 0, remaining_nodes);
}

/// Writes `T` as a 16-element array: 4×4 matrix flattened in row-major order (row 0, then row 1, …).
void save_pose(nlohmann::json& j, const std::string& key, const Mat4d& T) {
  nlohmann::json row_major = nlohmann::json::array();
  for (int row = 0; row < 4; ++row) {
    for (int col = 0; col < 4; ++col) {
      row_major.push_back(T(row, col));
    }
  }
  j[key] = std::move(row_major);
}

/// Format a transform using the rotation and translation keys used by worldmodel YAML.
nlohmann::json worldmodel_transform(const Mat4d& T) {
  const auto rounded = [](double value) { return std::round(value * 1e7) / 1e7; };
  nlohmann::json rotation;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      rotation["r" + std::to_string(row) + std::to_string(col)] = rounded(T(row, col));
    }
  }
  return {{"rotation", std::move(rotation)},
          {"translation", {{"x", rounded(T(0, 3))}, {"y", rounded(T(1, 3))}, {"z", rounded(T(2, 3))}}}};
}

/// Loads a named transform, a legacy rotation/translation object, or a legacy pose array.
bool load_pose(const nlohmann::json& j, const std::string& key, Mat4d& T) {
  if (!j.contains(key)) {
    return false;
  }
  const auto& entry = j[key];
  const auto& v = entry.contains("transform") ? entry["transform"] : entry;
  if (v.is_object()) {
    if (!v.contains("rotation") || !v["rotation"].is_object() ||
        !v.contains("translation") || !v["translation"].is_object()) return false;
    const auto& rotation = v["rotation"];
    const auto& translation = v["translation"];
    Mat4d parsed = Mat4d::identity();
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        const auto name = "r" + std::to_string(row) + std::to_string(col);
        if (!rotation.contains(name) || !rotation[name].is_number()) return false;
        parsed(row, col) = rotation[name].get<double>();
      }
    }
    const char* axes[] = {"x", "y", "z"};
    for (int row = 0; row < 3; ++row) {
      if (!translation.contains(axes[row]) || !translation[axes[row]].is_number()) return false;
      parsed(row, 3) = translation[axes[row]].get<double>();
    }
    T = parsed;
    return true;
  }
  if (!v.is_array()) {
    return false;
  }
  if (v.size() == 16) {
    T = Mat4d::identity();
    for (int row = 0; row < 4; ++row) {
      for (int col = 0; col < 4; ++col) {
        if (!v[row * 4 + col].is_number()) {
          return false;
        }
        T(row, col) = v[row * 4 + col].get<double>();
      }
    }
    return true;
  }
  if (v.size() == 7) {
    for (std::size_t i = 0; i < 7; ++i) {
      if (!v[i].is_number()) {
        return false;
      }
    }
    T = mat4dFromQuaternionTranslation(v[3], v[4], v[5], v[6], v[0], v[1], v[2]);
    return true;
  }
  return false;
}

nlohmann::json scan_time_to_json(const glim_cloud_fusion::ScanTimeParams& scan_time) {
  nlohmann::json j;
  j["time_unit"] = static_cast<int>(scan_time.time_unit);
  j["time_origin"] = static_cast<int>(scan_time.time_origin);
  j["scan_duration"] = *scan_time.scan_duration;
  return j;
}

nlohmann::json mask_polygon_op_to_json(const MaskPolygonOp& op) {
  nlohmann::json j;
  j["keep_inside"] = op.keep_inside;
  nlohmann::json vertices = nlohmann::json::array();
  for (const Vec2f& v : op.polygon.vertices) {
    vertices.push_back(nlohmann::json::array({v.x, v.y}));
  }
  j["vertices"] = std::move(vertices);
  return j;
}

bool mask_polygon_op_from_json(const nlohmann::json& j, MaskPolygonOp& op, std::string& error) {
  if (!j.is_object()) {
    error = "mask op must be an object";
    return false;
  }
  op.keep_inside = j.value("keep_inside", false);
  if (!j.contains("vertices") || !j["vertices"].is_array()) {
    error = "mask op missing vertices array";
    return false;
  }
  op.polygon.vertices.clear();
  for (const auto& pt : j["vertices"]) {
    if (!pt.is_array() || pt.size() < 2 || !pt[0].is_number() || !pt[1].is_number()) {
      error = "mask op vertex must be [x, y] numbers";
      return false;
    }
    op.polygon.vertices.emplace_back(pt[0].get<float>(), pt[1].get<float>());
  }
  if (op.polygon.vertices.size() < 3) {
    error = "mask op polygon needs at least 3 vertices";
    return false;
  }
  return true;
}

std::string resolve_global_mask_png_path(const GlobalMaskMeta& meta, const std::string& session_directory) {
  if (meta.path.empty()) {
    if (!session_directory.empty()) {
      const std::filesystem::path default_path =
        std::filesystem::path(session_directory) / "global_mask.png";
      if (std::filesystem::exists(default_path)) {
        return default_path.string();
      }
    }
    return {};
  }
  const std::filesystem::path stored(meta.path);
  if (std::filesystem::exists(stored)) {
    return stored.string();
  }
  if (!session_directory.empty()) {
    const std::filesystem::path beside =
      std::filesystem::path(session_directory) / stored.filename();
    if (std::filesystem::exists(beside)) {
      return beside.string();
    }
  }
  return {};
}

bool scan_time_from_json(const nlohmann::json& j, glim_cloud_fusion::ScanTimeParams& scan_time) {
  if (!j.is_object()) {
    return false;
  }
  scan_time.time_unit = static_cast<glim_cloud_fusion::TimeUnit>(
    j.value("time_unit", static_cast<int>(scan_time.time_unit)));
  scan_time.time_origin = static_cast<glim_cloud_fusion::TimeOrigin>(
    j.value("time_origin", static_cast<int>(scan_time.time_origin)));
  if (!j.contains("scan_duration") || !j["scan_duration"].is_number()) {
    return false;
  }
  const double duration = j["scan_duration"].get<double>();
  if (duration <= 0.0 || !std::isfinite(duration)) {
    return false;
  }
  scan_time.scan_duration = duration;
  return true;
}

const char* fusion_backend_to_string(glim_cloud_fusion::FusionBackend backend) {
  return backend == glim_cloud_fusion::FusionBackend::GlimSlam ? "glim_slam" : "ct_integrator";
}

bool fusion_backend_from_string(const std::string& s, glim_cloud_fusion::FusionBackend& backend) {
  if (s == "glim_slam") {
    backend = glim_cloud_fusion::FusionBackend::GlimSlam;
    return true;
  }
  if (s == "ct_integrator") {
    backend = glim_cloud_fusion::FusionBackend::CtIntegrator;
    return true;
  }
  return false;
}

nlohmann::json fusion_params_to_json(const glim_cloud_fusion::FusionParams& params) {
  nlohmann::json j;
  j["backend"] = fusion_backend_to_string(params.backend);
  j["voxel_resolution"] = params.voxel_resolution;
  j["num_threads"] = params.num_threads;
  j["max_correspondence_distance"] = params.max_correspondence_distance;
  j["k_neighbors"] = params.k_neighbors;
  j["ivox_resolution"] = params.ivox_resolution;
  j["ivox_min_points_dist"] = params.ivox_min_points_dist;
  j["ivox_lru_thresh"] = params.ivox_lru_thresh;
  j["location_consistency_inf_scale"] = params.location_consistency_inf_scale;
  j["constant_velocity_inf_scale"] = params.constant_velocity_inf_scale;
  j["lm_max_iterations"] = params.lm_max_iterations;
  j["smoother_lag"] = params.smoother_lag;
  j["use_isam2_dogleg"] = params.use_isam2_dogleg;
  j["isam2_relinearize_skip"] = params.isam2_relinearize_skip;
  j["isam2_relinearize_thresh"] = params.isam2_relinearize_thresh;
  j["compute_covs"] = params.compute_covs;
  j["enable_fixed_lag_smoother"] = params.enable_fixed_lag_smoother;
  j["target_num_points"] = params.target_num_points;
  j["min_distance"] = params.min_distance;
  j["integrator_ivox_resolution"] = params.integrator_ivox_resolution;
  j["integrator_ivox_min_points_dist"] = params.integrator_ivox_min_points_dist;
  j["integrator_ivox_lru_thresh"] = params.integrator_ivox_lru_thresh;
  j["integrator_lm_outer_loops"] = params.integrator_lm_outer_loops;
  j["integrator_debug"] = params.integrator_debug;
  j["scan_time"] = scan_time_to_json(params.scan_time);
  const auto& sm = params.slam_mapping;
  j["slam_mapping"] = {
    {"submap_max_num_keyframes", sm.submap_max_num_keyframes},
    {"keyframe_update_strategy", sm.keyframe_update_strategy},
    {"max_keyframe_overlap", sm.max_keyframe_overlap},
    {"keyframe_update_interval_trans", sm.keyframe_update_interval_trans},
    {"keyframe_update_interval_rot", sm.keyframe_update_interval_rot},
    {"submap_downsample_resolution", sm.submap_downsample_resolution},
    {"global_min_implicit_loop_overlap", sm.global_min_implicit_loop_overlap},
    {"global_max_implicit_loop_distance", sm.global_max_implicit_loop_distance},
    {"enable_odometry_smoother", sm.enable_odometry_smoother},
    {"odometry_smoother_lag_cap", sm.odometry_smoother_lag_cap},
    {"export_full_resolution", sm.export_full_resolution},
  };
  return j;
}

bool fusion_params_from_json(const nlohmann::json& j, glim_cloud_fusion::FusionParams& params) {
  if (!j.is_object()) {
    return false;
  }
  if (!j.contains("backend") || !j["backend"].is_string()) {
    return false;
  }
  if (!fusion_backend_from_string(j["backend"].get<std::string>(), params.backend)) {
    return false;
  }
  params.voxel_resolution = j.value("voxel_resolution", params.voxel_resolution);
  params.num_threads = j.value("num_threads", params.num_threads);
  params.max_correspondence_distance = j.value("max_correspondence_distance", params.max_correspondence_distance);
  params.k_neighbors = j.value("k_neighbors", params.k_neighbors);
  params.ivox_resolution = j.value("ivox_resolution", params.ivox_resolution);
  params.ivox_min_points_dist = j.value("ivox_min_points_dist", params.ivox_min_points_dist);
  params.ivox_lru_thresh = j.value("ivox_lru_thresh", params.ivox_lru_thresh);
  params.location_consistency_inf_scale =
    j.value("location_consistency_inf_scale", params.location_consistency_inf_scale);
  params.constant_velocity_inf_scale = j.value("constant_velocity_inf_scale", params.constant_velocity_inf_scale);
  params.lm_max_iterations = j.value("lm_max_iterations", params.lm_max_iterations);
  params.smoother_lag = j.value("smoother_lag", params.smoother_lag);
  params.use_isam2_dogleg = j.value("use_isam2_dogleg", params.use_isam2_dogleg);
  params.isam2_relinearize_skip = j.value("isam2_relinearize_skip", params.isam2_relinearize_skip);
  params.isam2_relinearize_thresh = j.value("isam2_relinearize_thresh", params.isam2_relinearize_thresh);
  params.compute_covs = j.value("compute_covs", params.compute_covs);
  params.enable_fixed_lag_smoother = j.value("enable_fixed_lag_smoother", params.enable_fixed_lag_smoother);
  if (!j.contains("scan_time") || !scan_time_from_json(j["scan_time"], params.scan_time)) {
    return false;
  }
  params.target_num_points = j.value("target_num_points", params.target_num_points);
  params.min_distance = j.value("min_distance", params.min_distance);
  params.integrator_ivox_resolution = j.value("integrator_ivox_resolution", params.integrator_ivox_resolution);
  params.integrator_ivox_min_points_dist =
    j.value("integrator_ivox_min_points_dist", params.integrator_ivox_min_points_dist);
  params.integrator_ivox_lru_thresh = j.value("integrator_ivox_lru_thresh", params.integrator_ivox_lru_thresh);
  params.integrator_lm_outer_loops = j.value("integrator_lm_outer_loops", params.integrator_lm_outer_loops);
  params.integrator_debug = j.value("integrator_debug", params.integrator_debug);
  if (j.contains("slam_mapping") && j["slam_mapping"].is_object()) {
    const auto& sm = j["slam_mapping"];
    auto& out = params.slam_mapping;
    out.submap_max_num_keyframes = sm.value("submap_max_num_keyframes", out.submap_max_num_keyframes);
    out.keyframe_update_strategy = sm.value("keyframe_update_strategy", out.keyframe_update_strategy);
    out.max_keyframe_overlap = sm.value("max_keyframe_overlap", out.max_keyframe_overlap);
    out.keyframe_update_interval_trans = sm.value("keyframe_update_interval_trans", out.keyframe_update_interval_trans);
    out.keyframe_update_interval_rot = sm.value("keyframe_update_interval_rot", out.keyframe_update_interval_rot);
    out.submap_downsample_resolution = sm.value("submap_downsample_resolution", out.submap_downsample_resolution);
    out.global_min_implicit_loop_overlap = sm.value("global_min_implicit_loop_overlap", out.global_min_implicit_loop_overlap);
    out.global_max_implicit_loop_distance = sm.value("global_max_implicit_loop_distance", out.global_max_implicit_loop_distance);
    out.enable_odometry_smoother = sm.value("enable_odometry_smoother", out.enable_odometry_smoother);
    out.odometry_smoother_lag_cap = sm.value("odometry_smoother_lag_cap", out.odometry_smoother_lag_cap);
    out.export_full_resolution = sm.value("export_full_resolution", out.export_full_resolution);
    out.odometry_target_num_points = sm.value("odometry_target_num_points", out.odometry_target_num_points);
  }
  return true;
}

/// JSON for a calibration dataset (fusion_params required on load).
nlohmann::json dataset_to_json(const DatasetEntry& d) {
  nlohmann::json j;
  j["id"] = d.id;
  j["image_path"] = d.image_path;
  j["cloud_directory"] = d.cloud_directory;
  j["fused_cloud_path"] = d.fused_cloud_path;
  j["pcd_paths"] = d.pcd_paths;
  j["fusion_complete"] = d.fusion_complete;
  j["geometry_error"] = d.geometry_error;
  if (!d.recording_id.empty()) {
    j["recording_id"] = d.recording_id;
    j["interpolate_pose"] = d.interpolate_pose;
    j["scan_before"] = d.scan_before;
    j["scan_after"] = d.scan_after;
  }
  j["fusion_params"] = fusion_params_to_json(d.fusion_params);
  j["correspondences"] = nlohmann::json::array();
  for (const auto& c : d.correspondences) {
    j["correspondences"].push_back({{"uv", {c.u, c.v}}, {"xyz", {c.x, c.y, c.z}}});
  }
  j["image_mask"]["path"] = d.image_mask.path;
  j["image_mask"]["width"] = d.image_mask.width;
  j["image_mask"]["height"] = d.image_mask.height;
  return j;
}

/// JSON for inspection data (image + scans only; no per-dataset fusion settings).
nlohmann::json inspection_dataset_to_json(const DatasetEntry& d) {
  return dataset_to_json(d);
}

void read_dataset_correspondences(const nlohmann::json& j, DatasetEntry& d) {
  if (!j.contains("correspondences") || !j["correspondences"].is_array()) {
    return;
  }
  for (const auto& c : j["correspondences"]) {
    PointCorrespondence corr;
    if (c.contains("uv") && c["uv"].is_array() && c["uv"].size() >= 2) {
      corr.u = c["uv"][0];
      corr.v = c["uv"][1];
    }
    if (c.contains("xyz") && c["xyz"].is_array() && c["xyz"].size() >= 3) {
      corr.x = c["xyz"][0];
      corr.y = c["xyz"][1];
      corr.z = c["xyz"][2];
    }
    d.correspondences.push_back(corr);
  }
}

bool dataset_from_json(const nlohmann::json& j, DatasetEntry& d, std::string& error) {
  error.clear();
  d = DatasetEntry{};
  d.id = j.value("id", "");
  d.image_path = j.value("image_path", "");
  d.cloud_directory = j.value("cloud_directory", "");
  d.fused_cloud_path = j.value("fused_cloud_path", "");
  d.pcd_paths = j.value("pcd_paths", std::vector<std::string>{});
  d.fusion_complete = j.value("fusion_complete", false);
  d.geometry_error = j.value("geometry_error", false);
  d.recording_id = j.value("recording_id", "");
  d.interpolate_pose = j.value("interpolate_pose", false);
  d.scan_before = j.value("scan_before", std::size_t{0});
  d.scan_after = j.value("scan_after", std::size_t{0});

  if (!j.contains("fusion_params") || !fusion_params_from_json(j["fusion_params"], d.fusion_params)) {
    error = "invalid or missing fusion_params";
    return false;
  }

  if (j.contains("scan_time")) {
    if (!scan_time_from_json(j["scan_time"], d.scan_time)) {
      error = "invalid scan_time";
      return false;
    }
    d.fusion_params.scan_time = d.scan_time;
  } else {
    d.scan_time = d.fusion_params.scan_time;
  }
  read_dataset_correspondences(j, d);
  if (j.contains("image_mask") && j["image_mask"].is_object()) {
    d.image_mask.path = j["image_mask"].value("path", "");
    d.image_mask.width = j["image_mask"].value("width", 0);
    d.image_mask.height = j["image_mask"].value("height", 0);
  }
  return true;
}

bool calibration_dataset_from_json(const nlohmann::json& j, DatasetEntry& d, std::string& error) {
  return dataset_from_json(j, d, error);
}

/// Inspection rows only need image + scan paths; ignore legacy fusion_params in JSON.
bool inspection_dataset_from_json(const nlohmann::json& j, DatasetEntry& d, std::string& error, bool has_dataset_settings) {
  if (has_dataset_settings) {
    if (!dataset_from_json(j, d, error)) return false;
    if (j.value("scan_duration_unset", false)) {
      d.scan_time.scan_duration.reset();
      d.fusion_params.scan_time.scan_duration.reset();
    }
    return true;
  }
  error.clear();
  d = DatasetEntry{};
  d.id = j.value("id", "");
  d.image_path = j.value("image_path", "");
  d.cloud_directory = j.value("cloud_directory", "");
  d.fused_cloud_path = j.value("fused_cloud_path", "");
  d.pcd_paths = j.value("pcd_paths", std::vector<std::string>{});
  d.fusion_complete = j.value("fusion_complete", false);
  d.geometry_error = j.value("geometry_error", false);
  apply_default_fusion_params(d.fusion_params);
  apply_default_scan_time_params(d.scan_time);
  apply_default_scan_time_params(d.fusion_params.scan_time);
  read_dataset_correspondences(j, d);
  return true;
}

}  // namespace

int default_fusion_num_threads() {
  const unsigned hw = std::thread::hardware_concurrency();
  return hw > 0 ? static_cast<int>(hw) : 4;
}

void apply_default_fusion_params(glim_cloud_fusion::FusionParams& params) {
  // CT integrator defaults: vlcal `DynamicPointCloudIntegratorParams` + `iVox(1.0, 0.05, 100)`.
  params.backend = glim_cloud_fusion::FusionBackend::CtIntegrator;
  params.voxel_resolution = 0.05;
  params.num_threads = 16;
  params.max_correspondence_distance = 1.0;
  params.k_neighbors = 20;
  params.ivox_resolution = 1.0;
  params.ivox_min_points_dist = 0.1;
  params.ivox_lru_thresh = 200;
  params.location_consistency_inf_scale = 1e-3;
  params.constant_velocity_inf_scale = 1e5;
  params.lm_max_iterations = 10;
  params.smoother_lag = 1.0;
  params.enable_fixed_lag_smoother = false;
  params.target_num_points = 10000;
  params.min_distance = 1.0;
  params.integrator_ivox_resolution = 1.0;
  params.integrator_ivox_min_points_dist = 0.05;
  params.integrator_ivox_lru_thresh = 100;
  params.integrator_lm_outer_loops = 3;
}

void apply_default_calibration_params(vlcal::VisualCameraCalibrationParams& params) {
  params.max_outer_iterations = 10;
  params.max_inner_iterations = 256;
  params.num_threads = 15;
  params.delta_trans_thresh = 0.005;
  params.delta_rot_thresh = 0.01 * M_PI / 180.0;
  params.disable_z_buffer_culling = false;
  params.nid_bins = 16;
  params.registration_type = vlcal::RegistrationType::NID_BFGS;
  params.nelder_mead_init_step = 1e-3;
  params.nelder_mead_convergence_criteria = 1e-8;
}

namespace {

nlohmann::json calibration_params_to_json(const vlcal::VisualCameraCalibrationParams& params) {
  nlohmann::json j;
  j["max_outer_iterations"] = params.max_outer_iterations;
  j["max_inner_iterations"] = params.max_inner_iterations;
  j["num_threads"] = params.num_threads;
  j["delta_trans_thresh"] = params.delta_trans_thresh;
  j["delta_rot_thresh"] = params.delta_rot_thresh;
  j["disable_z_buffer_culling"] = params.disable_z_buffer_culling;
  j["nid_bins"] = params.nid_bins;
  j["registration_type"] =
    (params.registration_type == vlcal::RegistrationType::NID_NELDER_MEAD) ? "nid_nelder_mead" : "nid_bfgs";
  j["nelder_mead_init_step"] = params.nelder_mead_init_step;
  j["nelder_mead_convergence_criteria"] = params.nelder_mead_convergence_criteria;
  return j;
}

void calibration_params_from_json(const nlohmann::json& j, vlcal::VisualCameraCalibrationParams& params) {
  if (!j.is_object()) {
    return;
  }
  params.max_outer_iterations = j.value("max_outer_iterations", params.max_outer_iterations);
  params.max_inner_iterations = j.value("max_inner_iterations", params.max_inner_iterations);
  params.num_threads = j.value("num_threads", params.num_threads);
  params.delta_trans_thresh = j.value("delta_trans_thresh", params.delta_trans_thresh);
  params.delta_rot_thresh = j.value("delta_rot_thresh", params.delta_rot_thresh);
  params.disable_z_buffer_culling = j.value("disable_z_buffer_culling", params.disable_z_buffer_culling);
  params.nid_bins = j.value("nid_bins", params.nid_bins);
  const std::string reg = j.value("registration_type", std::string("nid_bfgs"));
  if (reg == "nid_nelder_mead") {
    params.registration_type = vlcal::RegistrationType::NID_NELDER_MEAD;
  } else {
    params.registration_type = vlcal::RegistrationType::NID_BFGS;
  }
  params.nelder_mead_init_step = j.value("nelder_mead_init_step", params.nelder_mead_init_step);
  params.nelder_mead_convergence_criteria =
    j.value("nelder_mead_convergence_criteria", params.nelder_mead_convergence_criteria);
}

}  // namespace

void apply_default_scan_time_params(glim_cloud_fusion::ScanTimeParams& scan_time) {
  scan_time.time_unit = glim_cloud_fusion::TimeUnit::Nanoseconds;
  scan_time.time_origin = glim_cloud_fusion::TimeOrigin::ScanStart;
  scan_time.scan_duration.reset();
}

bool scan_time_duration_valid(const glim_cloud_fusion::ScanTimeParams& scan_time) {
  return scan_time.scan_duration.has_value() && *scan_time.scan_duration > 0.0 &&
         std::isfinite(*scan_time.scan_duration);
}

void SessionData::ensurePrimaryCalibration() {
  if (calibration_datasets.empty()) {
    calibration_datasets.emplace_back();
  }
}

void SessionData::ensurePrimaryInspection() {
  if (inspection_datasets.empty()) {
    inspection_datasets.emplace_back();
    inspection_datasets.back().fusion_params = fusion_params;
    inspection_datasets.back().scan_time = scan_time;
    inspection_datasets.back().fusion_params.scan_time = scan_time;
  }
}

bool save_session(const std::string& path, const SessionData& session_in) {
  SessionData session = session_in;
  prune_placeholder_calibration_datasets(session);

  if (!scan_time_duration_valid(session.scan_time)) {
    return false;
  }
  for (const auto& d : session.calibration_datasets) {
    if (!scan_time_duration_valid(d.fusion_params.scan_time)) {
      return false;
    }
  }

  nlohmann::json j;
  j["inspection_dataset_settings"] = true;
  j["camera"]["model"] = session.camera.model;
  j["camera"]["intrinsics"] = session.camera.intrinsics;
  j["camera"]["distortion_coeffs"] = session.camera.distortion_coeffs;
  j["intrinsics_path"] = session.intrinsics_path;
  if (session.reference_scan_width > 0 && session.reference_scan_height > 0) {
    j["reference_scan"]["width"] = session.reference_scan_width;
    j["reference_scan"]["height"] = session.reference_scan_height;
  }
  j["global_mask"]["path"] = session.global_mask.path;
  j["global_mask"]["width"] = session.global_mask.width;
  j["global_mask"]["height"] = session.global_mask.height;
  j["global_mask"]["min_range"] = session.global_mask.min_range;
  j["global_mask"]["max_range"] = session.global_mask.max_range;
  j["global_mask"]["keep_inside"] = session.global_mask.keep_inside;
  j["global_mask"]["ops"] = nlohmann::json::array();
  for (const MaskPolygonOp& op : session.global_mask.ops) {
    j["global_mask"]["ops"].push_back(mask_polygon_op_to_json(op));
  }
  j["scan_masks"] = nlohmann::json::array();
  for (const auto& mask : session.scan_masks) {
    nlohmann::json item = {{"path", mask.path}, {"width", mask.width}, {"height", mask.height},
                           {"keep_inside", mask.keep_inside}, {"min_range", mask.min_range},
                           {"max_range", mask.max_range}, {"ops", nlohmann::json::array()}};
    for (const auto& op : mask.ops) item["ops"].push_back(mask_polygon_op_to_json(op));
    j["scan_masks"].push_back(std::move(item));
  }
  j["image_mask"] = {{"path", session.image_mask.path}, {"width", session.image_mask.width},
                     {"height", session.image_mask.height}};
  j["calibration_datasets"] = nlohmann::json::array();
  for (const auto& d : session.calibration_datasets) {
    j["calibration_datasets"].push_back(dataset_to_json(d));
  }
  j["recordings"] = nlohmann::json::array();
  for (auto recording : session.recordings) {
    const bool duration_unset = !scan_time_duration_valid(recording.fusion_params.scan_time);
    if (duration_unset) recording.fusion_params.scan_time.scan_duration = session.scan_time.scan_duration;
    nlohmann::json entry = {
      {"id", recording.id}, {"image_directory", recording.image_directory},
      {"cloud_directory", recording.cloud_directory}, {"pcd_paths", recording.pcd_paths},
      {"fusion_params", fusion_params_to_json(recording.fusion_params)},
      {"fused_cloud_path", recording.fused_cloud_path}, {"fusion_complete", recording.fusion_complete},
      {"scan_poses", nlohmann::json::array()}};
    if (duration_unset) entry["scan_duration_unset"] = true;
    for (const auto& pose : recording.scan_poses) {
      nlohmann::json serialized;
      save_pose(serialized, "pose", pose);
      entry["scan_poses"].push_back(serialized["pose"]);
    }
    j["recordings"].push_back(std::move(entry));
  }
  j["inspection_datasets"] = nlohmann::json::array();
  for (auto d : session.inspection_datasets) {
    const bool duration_unset = !scan_time_duration_valid(d.fusion_params.scan_time);
    if (duration_unset) d.fusion_params.scan_time.scan_duration = session.scan_time.scan_duration;
    auto entry = inspection_dataset_to_json(d);
    if (duration_unset) entry["scan_duration_unset"] = true;
    j["inspection_datasets"].push_back(std::move(entry));
  }
  j["scan_time"] = scan_time_to_json(session.scan_time);
  j["T_camera_lidar"] = {{"frame", "lidar"}, {"parent", "camera"},
                         {"transform", worldmodel_transform(session.T_camera_lidar)}};
  j["T_lidar_camera"] = {{"frame", "camera"}, {"parent", "lidar"},
                         {"transform", worldmodel_transform(inverseRigid(session.T_camera_lidar))}};
  save_pose(j, "T_camera_lidar_initial", session.T_camera_lidar_initial);
  j["extrinsic_available"] = session.extrinsic_available;
  j["automatic_model_directory"] = session.automatic_model_directory;
  j["automatic_alignment"] = {{"ransac_iterations",session.automatic_ransac_iterations}, {"pixel_threshold",session.automatic_pixel_threshold}, {"min_inliers",session.automatic_min_inliers}, {"min_fraction",session.automatic_min_fraction}, {"lidar_mounted_upside_down",session.lidar_mounted_upside_down}};
  j["calibration_params"] = calibration_params_to_json(session.calibration_params);
  YAML::Emitter out;
  emit_yaml(out, j);
  if (!out.good()) return false;
  std::ofstream ofs(path);
  ofs << out.c_str() << '\n';
  ofs.close();
  return static_cast<bool>(ofs);
}

bool load_session(const std::string& path, SessionData& session, std::string& error) {
  error.clear();
  std::ifstream ifs(path);
  if (!ifs) {
    error = "cannot open file: " + path;
    return false;
  }
  const bool is_json = std::filesystem::path(path).extension() == ".json";
  nlohmann::json j;
  try {
    j = read_session_fields(ifs, is_json);
  } catch (const std::exception& e) {
    error = std::string(is_json ? "JSON parse error: " : "YAML parse error: ") + e.what();
    return false;
  }

  SessionData parsed;
  try {
    if (!j.contains("camera") || !j["camera"].is_object()) {
      error = "missing or invalid \"camera\" object";
      return false;
    }
    const auto& cam = j["camera"];
    if (!cam.contains("model") || !cam.contains("intrinsics") || !cam.contains("distortion_coeffs")) {
      error = "camera object missing model, intrinsics, or distortion_coeffs";
      return false;
    }
    parsed.camera.model = cam["model"].get<std::string>();
    parsed.camera.intrinsics = cam["intrinsics"].get<std::vector<double>>();
    parsed.camera.distortion_coeffs = cam["distortion_coeffs"].get<std::vector<double>>();
    parsed.intrinsics_path = j.value("intrinsics_path", "");
    parsed.automatic_model_directory = j.value("automatic_model_directory", "");
    if (j.contains("automatic_alignment")) {
      const auto& a=j.at("automatic_alignment");
      parsed.lidar_mounted_upside_down=a.value("lidar_mounted_upside_down",false);
      parsed.automatic_ransac_iterations=a.value("ransac_iterations",20000);
      parsed.automatic_pixel_threshold=a.value("pixel_threshold",5.0);
      parsed.automatic_min_inliers=a.value("min_inliers",12);
      parsed.automatic_min_fraction=a.value("min_fraction",0.1);
      if(parsed.automatic_ransac_iterations<1 || parsed.automatic_ransac_iterations>1000000 || !std::isfinite(parsed.automatic_pixel_threshold) || parsed.automatic_pixel_threshold<=0 || parsed.automatic_pixel_threshold>1000 || parsed.automatic_min_inliers<3 || parsed.automatic_min_inliers>100000 || !std::isfinite(parsed.automatic_min_fraction) || parsed.automatic_min_fraction<0 || parsed.automatic_min_fraction>1) {error="invalid automatic alignment settings";return false;}
    }
    if (j.contains("reference_scan")) {
      parsed.reference_scan_width = j["reference_scan"].value("width", 0);
      parsed.reference_scan_height = j["reference_scan"].value("height", 0);
    } else {
      parsed.reference_scan_width = 0;
      parsed.reference_scan_height = 0;
    }
    if (j.contains("global_mask")) {
      const auto& gm = j["global_mask"];
      if (!gm.is_object()) {
        error = "global_mask must be an object";
        return false;
      }
      parsed.global_mask.path = gm.value("path", "");
      parsed.global_mask.width = gm.value("width", 0);
      parsed.global_mask.height = gm.value("height", 0);
      parsed.global_mask.min_range = gm.value("min_range", 0.0);
      parsed.global_mask.max_range = gm.value("max_range", 0.0);
      parsed.global_mask.keep_inside = gm.value("keep_inside", false);
      parsed.global_mask.ops.clear();
      if (gm.contains("ops")) {
        if (!gm["ops"].is_array()) {
          error = "global_mask.ops must be an array";
          return false;
        }
        for (std::size_t i = 0; i < gm["ops"].size(); ++i) {
          MaskPolygonOp op;
          std::string op_error;
          if (!mask_polygon_op_from_json(gm["ops"][i], op, op_error)) {
            std::ostringstream oss;
            oss << "global_mask.ops[" << i << "]: " << op_error;
            error = oss.str();
            return false;
          }
          parsed.global_mask.ops.push_back(std::move(op));
        }
      }
    } else {
      parsed.global_mask = {};
    }
    if (j.contains("scan_masks")) {
      if (!j["scan_masks"].is_array()) { error = "scan_masks must be an array"; return false; }
      for (const auto& item : j["scan_masks"]) {
        GlobalMaskMeta mask;
        mask.path = item.value("path", "");
        mask.width = item.value("width", 0);
        mask.height = item.value("height", 0);
        mask.min_range = item.value("min_range", 0.0);
        mask.max_range = item.value("max_range", 0.0);
        mask.keep_inside = item.value("keep_inside", false);
        if (item.contains("ops")) {
          if (!item["ops"].is_array()) { error = "scan mask ops must be an array"; return false; }
          for (const auto& value : item["ops"]) {
            MaskPolygonOp op;
            if (!mask_polygon_op_from_json(value, op, error)) return false;
            mask.ops.push_back(std::move(op));
          }
        }
        parsed.scan_masks.push_back(std::move(mask));
      }
    }
    if (parsed.global_mask.width > 0 && parsed.global_mask.height > 0 &&
        std::none_of(parsed.scan_masks.begin(), parsed.scan_masks.end(), [&](const GlobalMaskMeta& mask) {
          return mask.width == parsed.global_mask.width && mask.height == parsed.global_mask.height;
        })) {
      parsed.scan_masks.push_back(parsed.global_mask);
    }
    if (j.contains("image_mask") && j["image_mask"].is_object()) {
      const auto& mask = j["image_mask"];
      parsed.image_mask.path = mask.value("path", "");
      parsed.image_mask.width = mask.value("width", 0);
      parsed.image_mask.height = mask.value("height", 0);
    }
    if (j.contains("recordings")) {
      if (!j["recordings"].is_array()) {
        error = "recordings must be an array";
        return false;
      }
      for (const auto& entry : j["recordings"]) {
        RecordingEntry recording;
        recording.id = entry.value("id", "");
        recording.image_directory = entry.value("image_directory", "");
        recording.cloud_directory = entry.value("cloud_directory", "");
        recording.pcd_paths = entry.value("pcd_paths", std::vector<std::string>{});
        recording.fused_cloud_path = entry.value("fused_cloud_path", "");
        recording.fusion_complete = entry.value("fusion_complete", false);
        if (recording.id.empty() || !entry.contains("fusion_params") ||
            !fusion_params_from_json(entry["fusion_params"], recording.fusion_params)) {
          error = "invalid recording id or fusion parameters";
          return false;
        }
        if (entry.value("scan_duration_unset", false)) {
          recording.fusion_params.scan_time.scan_duration.reset();
        }
        if (std::any_of(parsed.recordings.begin(), parsed.recordings.end(),
                        [&](const RecordingEntry& other) { return other.id == recording.id; })) {
          error = "duplicate recording id: " + recording.id;
          return false;
        }
        if (entry.contains("scan_poses")) {
          if (!entry["scan_poses"].is_array()) {
            error = "recording scan poses must be an array";
            return false;
          }
          for (const auto& value : entry["scan_poses"]) {
            Mat4d pose;
            if (!load_pose(nlohmann::json{{"pose", value}}, "pose", pose)) {
              error = "invalid recording scan pose";
              return false;
            }
            recording.scan_poses.push_back(pose);
          }
        }
        if ((recording.fusion_complete && recording.pcd_paths.empty()) ||
            ((recording.fusion_complete || !recording.scan_poses.empty()) &&
             recording.scan_poses.size() != recording.pcd_paths.size())) {
          error = "recording scan pose count does not match scans";
          return false;
        }
        parsed.recordings.push_back(std::move(recording));
      }
    }
    parsed.calibration_datasets.clear();
    if (j.contains("calibration_datasets") && j["calibration_datasets"].is_array()) {
      const auto& arr = j["calibration_datasets"];
      for (std::size_t i = 0; i < arr.size(); ++i) {
        DatasetEntry entry;
        std::string ds_error;
        if (!calibration_dataset_from_json(arr[i], entry, ds_error)) {
          std::ostringstream oss;
          oss << "calibration_datasets[" << i << "]: " << ds_error;
          error = oss.str();
          return false;
        }
        if (!entry.recording_id.empty()) {
          const auto recording = std::find_if(parsed.recordings.begin(), parsed.recordings.end(),
              [&](const RecordingEntry& value) { return value.id == entry.recording_id; });
          if (recording == parsed.recordings.end() || entry.scan_before >= recording->pcd_paths.size() ||
              entry.scan_after >= recording->pcd_paths.size() || entry.scan_before > entry.scan_after) {
            error = "invalid recording reference in calibration dataset";
            return false;
          }
        }
        parsed.calibration_datasets.push_back(std::move(entry));
      }
    }
    parsed.inspection_datasets.clear();
    if (j.contains("inspection_datasets") && j["inspection_datasets"].is_array()) {
      const auto& arr = j["inspection_datasets"];
      for (std::size_t i = 0; i < arr.size(); ++i) {
        DatasetEntry entry;
        std::string ds_error;
        if (!inspection_dataset_from_json(arr[i], entry, ds_error, j.value("inspection_dataset_settings", false))) {
          std::ostringstream oss;
          oss << "inspection_datasets[" << i << "]: " << ds_error;
          error = oss.str();
          return false;
        }
        parsed.inspection_datasets.push_back(std::move(entry));
      }
    }
    prune_placeholder_calibration_datasets(parsed);
    apply_default_fusion_params(parsed.fusion_params);
    if (j.contains("fusion_params") && !fusion_params_from_json(j["fusion_params"], parsed.fusion_params)) {
      error = "invalid top-level fusion_params";
      return false;
    }
    if (!j.contains("scan_time")) {
      error = "missing top-level scan_time";
      return false;
    }
    if (!scan_time_from_json(j["scan_time"], parsed.scan_time)) {
      error = "invalid top-level scan_time (need positive finite scan_duration)";
      return false;
    }
    load_pose(j, "T_camera_lidar", parsed.T_camera_lidar);
    load_pose(j, "T_camera_lidar_initial", parsed.T_camera_lidar_initial);
    if (j.contains("extrinsic_available")) {
      parsed.extrinsic_available = j["extrinsic_available"].get<bool>();
    } else {
      parsed.extrinsic_available = !mat4dNearRigidIdentity(parsed.T_camera_lidar) ||
                                     !mat4dNearRigidIdentity(parsed.T_camera_lidar_initial);
    }
    apply_default_calibration_params(parsed.calibration_params);
    if (j.contains("calibration_params")) {
      calibration_params_from_json(j["calibration_params"], parsed.calibration_params);
    }
    parsed.fusion_params.scan_time = parsed.scan_time;
    for (auto& d : parsed.calibration_datasets) {
      d.scan_time = d.fusion_params.scan_time;
      if (d.fusion_params.num_threads <= 0) {
        apply_default_fusion_params(d.fusion_params);
        d.fusion_params.scan_time = d.scan_time;
      }
      if (d.id.empty() && !d.pcd_paths.empty()) {
        d.id = dataset_id_from_first_scan(d.pcd_paths);
      }
      sync_dataset_fusion_status(d);
    }
    for (auto& d : parsed.inspection_datasets) {
      if (!j.value("inspection_dataset_settings", false)) {
        d.fusion_params = parsed.fusion_params;
        d.scan_time = parsed.scan_time;
      }
      if (d.id.empty() && !d.pcd_paths.empty()) {
        d.id = dataset_id_from_first_scan(d.pcd_paths);
      }
      sync_dataset_fusion_status(d);
    }
  } catch (const std::exception& e) {
    error = std::string("session parse error: ") + e.what();
    return false;
  }

  session = std::move(parsed);
  return true;
}

bool rasterize_global_mask(
  const GlobalMaskMeta& meta,
  const std::string& session_directory,
  std::vector<std::uint8_t>& mask,
  std::string& error) {
  error.clear();
  mask.clear();
  if (meta.width <= 0 || meta.height <= 0) {
    error = "global mask dimensions are not set";
    return false;
  }
  const std::string png_path = resolve_global_mask_png_path(meta, session_directory);
  if (!meta.path.empty()) {
    if (png_path.empty()) { error = "scan mask file not found: " + meta.path; return false; }
    if (!load_mask_png(png_path, meta.width, meta.height, mask, error)) return false;
  } else if (!meta.ops.empty()) {
    mask.assign(static_cast<std::size_t>(meta.width * meta.height), 255);
  } else if (!png_path.empty()) {
    return load_mask_png(png_path, meta.width, meta.height, mask, error);
  } else {
    error = "global mask has no polygon ops and no PNG file on disk";
    return false;
  }
  for (const auto& op : meta.ops) {
    const auto inside = rasterize_mask(meta.width, meta.height, {op.polygon}, true);
    for (std::size_t i = 0; i < mask.size(); ++i)
      if (inside[i] != 0) mask[i] = op.keep_inside ? 255 : 0;
  }
  return true;
}

bool fusion_params_from_file(const std::string& path, glim_cloud_fusion::FusionParams& params, std::string& error) {
  try {
    std::ifstream in(path);
    if (!in) {
      error = "cannot open file: " + path;
      return false;
    }
    const auto extension = std::filesystem::path(path).extension();
    const auto j = read_session_fields(in, extension != ".yaml" && extension != ".yml");
    if (j.contains("fusion_params") && j["fusion_params"].is_object() &&
        fusion_params_from_json(j["fusion_params"], params)) {
      return true;
    }
    if (j.contains("calibration_datasets") && j["calibration_datasets"].is_array() &&
        !j["calibration_datasets"].empty() && j["calibration_datasets"][0].contains("fusion_params") &&
        fusion_params_from_json(j["calibration_datasets"][0]["fusion_params"], params)) {
      return true;
    }
    if (j.is_object() && fusion_params_from_json(j, params)) {
      return true;
    }
    error = "no fusion_params object found in " + path;
    return false;
  } catch (const std::exception& e) {
    error = e.what();
    return false;
  }
}

bool fusion_params_from_json_file(const std::string& path, glim_cloud_fusion::FusionParams& params, std::string& error) {
  return fusion_params_from_file(path, params, error);
}

void print_fusion_params(std::ostream& out, const glim_cloud_fusion::FusionParams& params) {
  const auto& st = params.scan_time;
  out << "  backend: " << fusion_backend_to_string(params.backend) << "\n"
      << "  voxel_resolution: " << params.voxel_resolution << "\n"
      << "  num_threads: " << params.num_threads << "\n"
      << "  max_correspondence_distance: " << params.max_correspondence_distance << "\n"
      << "  k_neighbors: " << params.k_neighbors << "\n"
      << "  ivox_resolution: " << params.ivox_resolution << "\n"
      << "  ivox_min_points_dist: " << params.ivox_min_points_dist << "\n"
      << "  ivox_lru_thresh: " << params.ivox_lru_thresh << "\n"
      << "  location_consistency_inf_scale: " << params.location_consistency_inf_scale << "\n"
      << "  constant_velocity_inf_scale: " << params.constant_velocity_inf_scale << "\n"
      << "  lm_max_iterations: " << params.lm_max_iterations << "\n"
      << "  smoother_lag: " << params.smoother_lag << "\n"
      << "  use_isam2_dogleg: " << (params.use_isam2_dogleg ? "true" : "false") << "\n"
      << "  isam2_relinearize_skip: " << params.isam2_relinearize_skip << "\n"
      << "  isam2_relinearize_thresh: " << params.isam2_relinearize_thresh << "\n"
      << "  compute_covs: " << (params.compute_covs ? "true" : "false") << "\n"
      << "  enable_fixed_lag_smoother: " << (params.enable_fixed_lag_smoother ? "true" : "false") << "\n"
      << "  target_num_points: " << params.target_num_points << "\n"
      << "  min_distance: " << params.min_distance << "\n"
      << "  integrator_ivox_resolution: " << params.integrator_ivox_resolution << "\n"
      << "  integrator_ivox_min_points_dist: " << params.integrator_ivox_min_points_dist << "\n"
      << "  integrator_ivox_lru_thresh: " << params.integrator_ivox_lru_thresh << "\n"
      << "  integrator_lm_outer_loops: " << params.integrator_lm_outer_loops << "\n"
      << "  integrator_debug: " << (params.integrator_debug ? "true" : "false") << "\n"
      << "  scan_time.time_unit: " << (st.time_unit == glim_cloud_fusion::TimeUnit::Nanoseconds ? "nanoseconds" : "seconds")
      << "\n"
      << "  scan_time.time_origin: "
      << (st.time_origin == glim_cloud_fusion::TimeOrigin::ScanStart ? "scan_start" : "first_point") << "\n";
  if (st.scan_duration.has_value()) {
    out << "  scan_time.scan_duration: " << *st.scan_duration << "\n";
  } else {
    out << "  scan_time.scan_duration: (required, not set)\n";
  }
  const auto& sm = params.slam_mapping;
  out << "  slam_mapping.submap_max_num_keyframes: " << sm.submap_max_num_keyframes << "\n"
      << "  slam_mapping.keyframe_update_strategy: " << sm.keyframe_update_strategy << "\n"
      << "  slam_mapping.max_keyframe_overlap: " << sm.max_keyframe_overlap << "\n"
      << "  slam_mapping.global_min_implicit_loop_overlap: " << sm.global_min_implicit_loop_overlap << "\n";
}

}  // namespace clc
