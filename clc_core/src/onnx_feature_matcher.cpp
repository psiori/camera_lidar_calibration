#include <clc_core/automatic_alignment.hpp>
#include <clc_core/full_pose_ransac.hpp>
#include <clc_core/intensity_projection.hpp>
#include "eigen_adapters.hpp"
#include "unique_inliers.hpp"
#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>
#include <openssl/evp.h>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <set>
#include <limits>
#include <stdexcept>

namespace clc {
namespace {
std::string sha256(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot open model: " + path);
  EVP_MD_CTX* raw = EVP_MD_CTX_new();
  if (!raw) throw std::runtime_error("cannot initialize model checksum");
  std::unique_ptr<EVP_MD_CTX, decltype(&EVP_MD_CTX_free)> context(raw, EVP_MD_CTX_free);
  if (EVP_DigestInit_ex(raw, EVP_sha256(), nullptr) != 1)
    throw std::runtime_error("cannot initialize model checksum");
  char buffer[65536];
  while (file) {
    file.read(buffer, sizeof buffer);
    if (file.gcount() && EVP_DigestUpdate(raw, buffer, file.gcount()) != 1)
      throw std::runtime_error("cannot checksum model");
  }
  if (!file.eof()) throw std::runtime_error("cannot read model");
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int length = 0;
  if (EVP_DigestFinal_ex(raw, digest, &length) != 1)
    throw std::runtime_error("cannot finalize model checksum");
  std::ostringstream out;
  for (unsigned i = 0; i < length; ++i)
    out << std::hex << std::setfill('0') << std::setw(2) << int(digest[i]);
  return out.str();
}
struct ImageInput {
  std::vector<float> data;
  double sx, sy;
  int ox, oy;
};
ImageInput prepare(const cv::Mat& src, int size) {
  if (src.empty() || (src.channels() != 1 && src.channels() != 3))
    throw std::runtime_error("invalid input image");
  int w = std::max(1, int(std::round(src.cols * std::min(double(size) / src.cols, double(size) / src.rows))));
  int h = std::max(1, int(std::round(src.rows * std::min(double(size) / src.cols, double(size) / src.rows))));
  int ox = (size - w) / 2, oy = (size - h) / 2;
  cv::Mat color;
  if (src.channels() == 1)
    cv::cvtColor(src, color, cv::COLOR_GRAY2RGB);
  else
    cv::cvtColor(src, color, cv::COLOR_BGR2RGB);
  cv::Mat resized;
  cv::resize(color, resized, {w, h}, 0, 0, cv::INTER_AREA);
  ImageInput out;
  out.sx = double(w) / src.cols;
  out.sy = double(h) / src.rows;
  out.ox = ox;
  out.oy = oy;
  out.data.assign(3 * size * size, 0);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const auto pixel = resized.at<cv::Vec3b>(y, x);
      for (int c = 0; c < 3; ++c) out.data[c * size * size + (y + oy) * size + x + ox] = pixel[c] / 255.f;
    }
  return out;
}
struct PanoramaView {
  cv::Mat image, map_x, map_y;
};
PanoramaView perspective_view(const cv::Mat& panorama, int size, double yaw, double elevation, int roll) {
  const Eigen::Vector3d forward(std::cos(elevation) * std::cos(yaw), std::cos(elevation) * std::sin(yaw),
                                std::sin(elevation));
  Eigen::Vector3d right(std::sin(yaw), -std::cos(yaw), 0);
  Eigen::Vector3d down = forward.cross(right);
  const double angle = roll * M_PI / 2;
  const Eigen::Vector3d base_right = right, base_down = down;
  right = base_right * std::cos(angle) + base_down * std::sin(angle);
  down = base_down * std::cos(angle) - base_right * std::sin(angle);
  PanoramaView view;
  view.map_x.create(size, size, CV_32F);
  view.map_y.create(size, size, CV_32F);
  for (int y = 0; y < size; ++y)
    for (int x = 0; x < size; ++x) {
      Eigen::Vector3d ray = forward + right * ((x - (size - 1) * 0.5) / (size * 0.5)) +
                            down * ((y - (size - 1) * 0.5) / (size * 0.5));
      double lon = std::atan2(ray.x(), ray.z());
      double lat = std::asin(std::clamp(ray.y() / ray.norm(), -1.0, 1.0));
      view.map_x.at<float>(y, x) = static_cast<float>((0.5 + lon / (2 * M_PI)) * panorama.cols);
      view.map_y.at<float>(y, x) =
          static_cast<float>(std::clamp((0.5 + lat / M_PI) * panorama.rows, 0.0, double(panorama.rows - 1)));
    }
  cv::remap(panorama, view.image, view.map_x, view.map_y, cv::INTER_LINEAR, cv::BORDER_WRAP);
  return view;
}
struct Features {
  std::vector<float> points, descriptors, scores;
};
Features extract(Ort::Session& session, const ImageInput& image, int size, int count) {
  auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const int64_t dims[] = {1, 3, size, size};
  auto tensor = Ort::Value::CreateTensor<float>(memory, const_cast<float*>(image.data.data()),
                                                image.data.size(), dims, 4);
  const char* inputs[] = {"image"};
  const char* outputs[] = {"keypoints", "descriptors", "scores"};
  auto values = session.Run(Ort::RunOptions{nullptr}, inputs, &tensor, 1, outputs, 3);
  const std::vector<std::vector<int64_t>> shapes = {{count, 2}, {count, 128}, {count}};
  for (int i = 0; i < 3; ++i) {
    auto info = values[i].GetTensorTypeAndShapeInfo();
    if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || info.GetShape() != shapes[i])
      throw std::runtime_error("invalid ALIKED output shape");
  }
  Features f;
  const float* p = values[0].GetTensorData<float>();
  f.points.assign(p, p + count * 2);
  p = values[1].GetTensorData<float>();
  f.descriptors.assign(p, p + count * 128);
  p = values[2].GetTensorData<float>();
  f.scores.assign(p, p + count);
  for (float v : f.points)
    if (!std::isfinite(v) || v < -1.001f || v > 1.001f) throw std::runtime_error("invalid keypoint");
  for (float v : f.descriptors)
    if (!std::isfinite(v)) throw std::runtime_error("non-finite descriptor");
  for (float v : f.scores)
    if (!std::isfinite(v)) throw std::runtime_error("non-finite feature score");
  return f;
}
}  // namespace
AutomaticAlignmentResult compute_automatic_initial_guess_enabled(
    const AutomaticAlignmentInput& input, AutomaticAlignmentProgressCallback progress,
    AutomaticAlignmentCancellationCheck cancelled) {
  AutomaticAlignmentResult result;
  try {
    std::ifstream file(input.options.manifest_path);
    if (!file) throw std::runtime_error("model manifest is missing");
    auto manifest = nlohmann::json::parse(file);
    if (manifest.value("version", 0) != 1 ||
        manifest.value("variant", std::string()) != "aliked-n16-lightglue")
      throw std::runtime_error("unsupported model contract");
    if (sha256(input.options.extractor_path) != manifest.at("extractor_sha256").get<std::string>() ||
        sha256(input.options.matcher_path) != manifest.at("matcher_sha256").get<std::string>())
      throw std::runtime_error("model checksum does not match manifest");
    int size = manifest.at("size"), count = manifest.at("features");
    if (size < 64 || size > 4096 || size % 32 || count < 3 || count > 8192)
      throw std::runtime_error("invalid model dimensions");
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "clc");
    Ort::SessionOptions options;
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    Ort::Session extractor(env, input.options.extractor_path.c_str(), options),
        matcher(env, input.options.matcher_path.c_str(), options);
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    std::vector<PoseObservation> observations;
    std::vector<std::pair<size_t, size_t>> owners;
    std::vector<std::pair<int, int>> identities;
    for (const auto& ds : input.datasets) {
      if (cancelled && cancelled()) {
        result.cancelled = true;
        result.message = "cancelled";
        return result;
      }
      if (progress) progress("Matching " + ds.id);
      if (ds.image.empty() || !ds.cloud ||
          (!ds.image_mask.empty() && ds.image_mask.size() != size_t(ds.image.rows) * ds.image.cols))
        throw std::runtime_error("invalid dataset " + ds.id);
      auto panorama =
          render_intensity_panorama(ds.cloud, input.options.panorama_width, input.options.panorama_height);
      cv::Mat lidar;
      panorama.intensity.convertTo(lidar, CV_8U, 255.0);
      auto camera_image = prepare(ds.image, size);
      auto a = extract(extractor, camera_image, size, count);
      DatasetMatchResult dataset;
      dataset.id = ds.id;
      struct Candidate {
        PointCorrespondence pair;
        int camera_index;
        int point_index;
        float score;
      };
      std::vector<Candidate> candidates;
      auto match_view = [&](const cv::Mat& view, const cv::Mat& mapx, const cv::Mat& mapy) {
        double low = 0, high = 0;
        cv::minMaxLoc(view, &low, &high);
        if (high <= low) return;
        auto lidar_image = prepare(view, size);
        auto b = extract(extractor, lidar_image, size, count);
        std::vector<Candidate> local;
        std::vector<float> kp(4 * count), desc(256 * count);
        for (int i = 0; i < count * 2; ++i) {
          kp[i] = ((a.points[i] + 1) * (size - 1) / 2 - size / 2.0f) / (size / 2.0f);
          kp[2 * count + i] = ((b.points[i] + 1) * (size - 1) / 2 - size / 2.0f) / (size / 2.0f);
        }
        std::copy(a.descriptors.begin(), a.descriptors.end(), desc.begin());
        std::copy(b.descriptors.begin(), b.descriptors.end(), desc.begin() + 128 * count);
        const int64_t kshape[] = {2, count, 2}, dshape[] = {2, count, 128};
        Ort::Value values[] = {Ort::Value::CreateTensor<float>(memory, kp.data(), kp.size(), kshape, 3),
                               Ort::Value::CreateTensor<float>(memory, desc.data(), desc.size(), dshape, 3)};
        const char* ins[] = {"keypoints", "descriptors"};
        const char* outs[] = {"matches", "scores"};
        auto matches = matcher.Run(Ort::RunOptions{nullptr}, ins, values, 2, outs, 2);
        auto m = matches[0].GetTensorTypeAndShapeInfo();
        auto s = matches[1].GetTensorTypeAndShapeInfo();
        auto shape = m.GetShape();
        if (m.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_INT64 ||
            s.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || shape.size() != 2 || shape[1] != 3 ||
            shape[0] < 0 || s.GetElementCount() != size_t(shape[0]))
          throw std::runtime_error("invalid LightGlue output shape");
        const int64_t* indices = matches[0].GetTensorData<int64_t>();
        const float* scores = matches[1].GetTensorData<float>();
        for (int64_t i = 0; i < shape[0]; ++i) {
          int64_t ia = indices[3 * i + 1], ib = indices[3 * i + 2];
          if (indices[3 * i] != 0 || ia < 0 || ib < 0 || ia >= count || ib >= count ||
              !std::isfinite(scores[i]))
            throw std::runtime_error("invalid LightGlue match");
          if (scores[i] < input.options.score_threshold || a.scores[ia] < 0.01f || b.scores[ib] < 0.01f)
            continue;
          auto get = [&](const Features& f, int64_t j, const ImageInput& g) {
            return cv::Point2f(float(((f.points[2 * j] + 1) * (size - 1) / 2 - g.ox) / g.sx),
                               float(((f.points[2 * j + 1] + 1) * (size - 1) / 2 - g.oy) / g.sy));
          };
          auto ca = get(a, ia, camera_image), li = get(b, ib, lidar_image);
          int cx = int(std::floor(ca.x + .5f)), cy = int(std::floor(ca.y + .5f)), point = -1;
          if (!mapx.empty()) {
            int vx = int(std::floor(li.x + .5f)), vy = int(std::floor(li.y + .5f));
            if (vx < 0 || vy < 0 || vx >= mapx.cols || vy >= mapx.rows) continue;
            li = {mapx.at<float>(vy, vx), mapy.at<float>(vy, vx)};
          }
          if (cx < 0 || cy < 0 || cx >= ds.image.cols || cy >= ds.image.rows ||
              (!ds.image_mask.empty() && ds.image_mask[size_t(cy) * ds.image.cols + cx] == 0) ||
              !lookup_projected_point(panorama, li, point) || point >= ds.cloud->size())
            continue;
          auto p = ds.cloud->points[point];
          local.push_back({{ca.x, ca.y, p.x(), p.y(), p.z()}, int(ia), point, scores[i]});
        }
        if (local.size() < 6) {
          candidates.insert(candidates.end(), local.begin(), local.end());
          return;
        }
        std::vector<PoseObservation> local_observations;
        local_observations.reserve(local.size());
        for (const auto& item : local) {
          const auto& c = item.pair;
          local_observations.push_back(
              {Eigen::Vector2d(c.u, c.v), Eigen::Vector3d(c.x, c.y, c.z), ds.image.size()});
        }
        auto fit = estimate_full_pose_ransac(input.camera, local_observations, 1500,
                                             input.options.pixel_threshold * 2, 6, 0.10, cancelled,
                                             input.options.equirectangular_camera);
        if (fit.cancelled) return;
        if (fit.ok)
          for (size_t i = 0; i < local.size(); ++i)
            if (fit.inliers[i]) candidates.push_back(local[i]);
      };
      match_view(lidar, {}, {});
      for (int pitch = -1; pitch <= 1; ++pitch)
        for (int yaw = 0; yaw < 8; ++yaw)
          for (int roll = 0; roll < 4; ++roll) {
            if (progress && roll == 0)
              progress("Matching " + ds.id + " (view " + std::to_string((pitch + 1) * 32 + yaw * 4 + 1) +
                       "/96)");
            if (cancelled && cancelled()) {
              result.cancelled = true;
              result.message = "cancelled";
              return result;
            }
            auto view = perspective_view(lidar, size, yaw * M_PI / 4, pitch * M_PI / 4, roll);
            match_view(view.image, view.map_x, view.map_y);
          }
      std::stable_sort(candidates.begin(), candidates.end(),
                       [](const auto& x, const auto& y) { return x.score > y.score; });
      std::set<std::pair<int, int>> unique;
      for (const auto& candidate : candidates) {
        if (dataset.correspondences.size() >= 1000) break;
        if (!unique.emplace(candidate.camera_index, candidate.point_index).second) continue;
        const auto& c = candidate.pair;
        dataset.correspondences.push_back(c);
        observations.push_back({Eigen::Vector2d(c.u, c.v), Eigen::Vector3d(c.x, c.y, c.z), ds.image.size()});
        owners.emplace_back(result.datasets.size(), dataset.correspondences.size() - 1);
        identities.emplace_back(candidate.camera_index, candidate.point_index);
      }
      dataset.candidate_count = dataset.correspondences.size();
      result.datasets.push_back(std::move(dataset));
    }
    if (progress) progress("Estimating pose");
    auto pose = estimate_full_pose_ransac(input.camera, observations, input.options.iterations,
                                          input.options.pixel_threshold, input.options.min_inliers, 0.0,
                                          cancelled, input.options.equirectangular_camera);
    if (!pose.ok) {
      result.cancelled = pose.cancelled;
      result.message = pose.message;
      return result;
    }
    std::vector<MatchIdentity> keys;
    std::vector<size_t> original_indices;
    for (size_t i = 0; i < observations.size(); ++i) {
      const Eigen::Vector3d transformed = pose.transform * observations[i].point;
      const Eigen::Vector2d uv = input.camera->project(transformed);
      Eigen::Vector2d delta = uv - observations[i].pixel;
      if (input.options.equirectangular_camera && delta.allFinite())
        delta.x() = std::remainder(delta.x(), double(observations[i].image_size.width));
      const double residual = delta.allFinite() ? delta.norm() : std::numeric_limits<double>::infinity();
      keys.push_back({owners[i].first, identities[i].first, identities[i].second, residual});
      original_indices.push_back(i);
    }
    auto unique = select_unique_inliers(keys);
    std::vector<PoseObservation> unique_observations;
    std::vector<size_t> unique_original;
    for (size_t i : unique) {
      unique_original.push_back(original_indices[i]);
      unique_observations.push_back(observations[original_indices[i]]);
    }
    auto final_pose = estimate_full_pose_ransac(input.camera, unique_observations, input.options.iterations,
                                                input.options.pixel_threshold, input.options.min_inliers,
                                                input.options.min_fraction, cancelled,
                                                input.options.equirectangular_camera);
    if (!final_pose.ok) {
      result.cancelled = final_pose.cancelled;
      result.message = final_pose.message;
      return result;
    }
    std::vector<std::vector<PointCorrespondence>> accepted(result.datasets.size());
    for (size_t i = 0; i < unique_original.size(); ++i)
      if (final_pose.inliers[i]) {
        const size_t original = unique_original[i];
        accepted[owners[original].first].push_back(
            result.datasets[owners[original].first].correspondences[owners[original].second]);
      }
    for (size_t i = 0; i < result.datasets.size(); ++i) {
      result.datasets[i].correspondences = std::move(accepted[i]);
      result.datasets[i].inlier_count = result.datasets[i].correspondences.size();
    }
    result.T_camera_lidar = detail::fromIsometry(final_pose.transform);
    result.ok = true;
    result.message = "automatic initial alignment estimated";
  } catch (const std::exception& e) {
    result.message = e.what();
  }
  return result;
}
}  // namespace clc
