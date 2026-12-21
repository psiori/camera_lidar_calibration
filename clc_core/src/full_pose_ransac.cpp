#include <clc_core/full_pose_ransac.hpp>
#include <vlcal/common/estimate_fov.hpp>
#include <opengv/absolute_pose/CentralAbsoluteAdapter.hpp>
#include <opengv/absolute_pose/methods.hpp>
#include <Eigen/Eigenvalues>
#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <set>

namespace clc {
namespace {
struct CancellationCallback : ceres::IterationCallback {
  const std::function<bool()>& cancelled;
  explicit CancellationCallback(const std::function<bool()>& value) : cancelled(value) {}
  ceres::CallbackReturnType operator()(const ceres::IterationSummary&) override {
    return cancelled && cancelled() ? ceres::SOLVER_ABORT : ceres::SOLVER_CONTINUE;
  }
};
struct Residual {
  camera::GenericCameraBase::ConstPtr camera;
  PoseObservation observation;
  bool equirectangular;
  bool operator()(const double* pose, double* out) const {
    double p[3];
    ceres::AngleAxisRotatePoint(pose, observation.point.data(), p);
    Eigen::Vector3d q(p[0] + pose[3], p[1] + pose[4], p[2] + pose[5]);
    const auto uv = camera->project(q);
    out[0] = uv.x() - observation.pixel.x();
    if (equirectangular) out[0] = std::remainder(out[0], static_cast<double>(observation.image_size.width));
    out[1] = uv.y() - observation.pixel.y();
    return std::isfinite(out[0]) && std::isfinite(out[1]);
  }
};
}  // namespace
FullPoseEstimate estimate_full_pose_ransac(const camera::GenericCameraBase::ConstPtr& camera,
                                           const std::vector<PoseObservation>& obs, int iterations,
                                           double threshold, int min_inliers, double min_fraction,
                                           const std::function<bool()>& cancelled, bool equirectangular) {
  FullPoseEstimate result;
  if (!camera || obs.size() < 3 || iterations <= 0 || threshold <= 0) {
    result.message = "invalid pose input";
    return result;
  }
  opengv::bearingVectors_t bearings;
  opengv::points_t points;
  for (const auto& o : obs) {
    if (!o.pixel.allFinite() || !o.point.allFinite()) {
      result.message = "non-finite correspondence";
      return result;
    }
    if (o.image_size.width <= 0 || o.image_size.height <= 0 || o.pixel.x() < 0 ||
        o.pixel.x() >= o.image_size.width || o.pixel.y() < 0 || o.pixel.y() >= o.image_size.height) {
      result.message = "pixel outside image";
      return result;
    }
    Eigen::Vector3d bearing;
    if (equirectangular) {
      double lon = (o.pixel.x() / o.image_size.width - 0.5) * 2 * M_PI;
      double lat = (o.pixel.y() / o.image_size.height - 0.5) * M_PI;
      bearing = Eigen::Vector3d(std::sin(lon) * std::cos(lat), std::sin(lat), std::cos(lon) * std::cos(lat));
    } else
      bearing = vlcal::estimate_direction(camera, o.pixel);
    if (!bearing.allFinite()) {
      result.message = "invalid camera ray";
      return result;
    }
    bearings.push_back(bearing.normalized());
    points.push_back(o.point);
  }
  opengv::absolute_pose::CentralAbsoluteAdapter adapter(bearings, points);
  std::mt19937 rng(0);
  std::uniform_int_distribution<int> pick(0, static_cast<int>(obs.size()) - 1);
  struct Hypothesis {
    Eigen::Isometry3d pose;
    int count;
    double error;
  };
  std::vector<Hypothesis> hypotheses;
  const auto distinct = [](const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
    return (a.translation() - b.translation()).norm() > 0.5 ||
           Eigen::AngleAxisd(a.linear() * b.linear().transpose()).angle() > 5.0 * M_PI / 180.0;
  };
  int best = 0;
  double best_error = std::numeric_limits<double>::infinity();
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  const auto score = [&](const Eigen::Isometry3d& T, std::vector<bool>* flags) {
    int n = 0;
    double cost = 0;
    if (flags) flags->assign(obs.size(), false);
    for (size_t j = 0; j < obs.size(); ++j) {
      Eigen::Vector3d q = T * obs[j].point;
      if (!q.allFinite() || q.dot(bearings[j]) <= 0) continue;
      auto uv = camera->project(q);
      if (!uv.allFinite()) continue;
      if (uv.y() < 0 || uv.y() >= obs[j].image_size.height ||
          (!equirectangular && (uv.x() < 0 || uv.x() >= obs[j].image_size.width)))
        continue;
      Eigen::Vector2d delta = uv - obs[j].pixel;
      if (equirectangular)
        delta.x() = std::remainder(delta.x(), static_cast<double>(obs[j].image_size.width));
      double e = delta.norm();
      if (e < threshold) {
        ++n;
        cost += e;
        if (flags) (*flags)[j] = true;
      }
    }
    return std::make_pair(n, cost);
  };
  for (int iteration = 0; iteration < iterations; ++iteration) {
    if (cancelled && cancelled()) {
      result.cancelled = true;
      result.message = "cancelled";
      return result;
    }
    int a = pick(rng), b = pick(rng), c = pick(rng);
    if (a == b || a == c || b == c) continue;
    if ((points[b] - points[a]).cross(points[c] - points[a]).norm() < 1e-6) continue;
    for (const auto& candidate : opengv::absolute_pose::p3p_kneip(adapter, std::vector<int>{a, b, c})) {
      if (!candidate.allFinite()) continue;
      Eigen::Isometry3d camera_to_lidar = Eigen::Isometry3d::Identity();
      camera_to_lidar.matrix().topRows<3>() = candidate;
      Eigen::Isometry3d T = camera_to_lidar.inverse();
      auto [n, error] = score(T, nullptr);
      if (n > best || (n == best && error < best_error)) {
        best = n;
        best_error = error;
        pose = T;
      }
      if (n >= min_inliers) {
        auto same = std::find_if(hypotheses.begin(), hypotheses.end(),
                                 [&](const auto& h) { return !distinct(h.pose, T); });
        if (same != hypotheses.end()) {
          if (n > same->count || (n == same->count && error < same->error)) *same = {T, n, error};
        } else if (hypotheses.size() < 128)
          hypotheses.push_back({T, n, error});
        else {
          auto worst = std::min_element(hypotheses.begin(), hypotheses.end(),
                                        [](const auto& x, const auto& y) { return x.count < y.count; });
          if (n > worst->count) *worst = {T, n, error};
        }
      }
    }
  }
  if (best < min_inliers || double(best) / obs.size() < min_fraction) {
    result.message = "not enough pose inliers";
    return result;
  }
  std::vector<bool> flags;
  score(pose, &flags);
  Eigen::AngleAxisd angle(pose.linear());
  Eigen::Vector3d aa = angle.axis() * angle.angle();
  double params[6] = {
      aa.x(), aa.y(), aa.z(), pose.translation().x(), pose.translation().y(), pose.translation().z()};
  int count = 0;
  double error = 0;
  for (int pass = 0; pass < 2; ++pass) {
    ceres::Problem problem;
    for (size_t i = 0; i < obs.size(); ++i)
      if (flags[i]) {
        auto* cost = new ceres::NumericDiffCostFunction<Residual, ceres::CENTRAL, 2, 6>(
            new Residual{camera, obs[i], equirectangular});
        problem.AddResidualBlock(cost, new ceres::CauchyLoss(threshold), params);
      }
    CancellationCallback cancellation_callback(cancelled);
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::DENSE_QR;
    options.max_num_iterations = 50;
    options.logging_type = ceres::SILENT;
    options.callbacks.push_back(&cancellation_callback);
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    if (cancelled && cancelled()) {
      result.cancelled = true;
      result.message = "cancelled";
      return result;
    }
    if (!summary.IsSolutionUsable()) {
      result.message = "pose refinement failed";
      return result;
    }
    double matrix[9];
    ceres::AngleAxisToRotationMatrix(params, matrix);
    pose.linear() = Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::ColMajor>>(matrix);
    pose.translation() = Eigen::Vector3d(params[3], params[4], params[5]);
    const auto scored = score(pose, &flags);
    count = scored.first;
    error = scored.second;
    if (!pose.matrix().allFinite() || count < min_inliers || double(count) / obs.size() < min_fraction) {
      result.message = "refined pose has insufficient inliers";
      return result;
    }
  }
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (size_t i = 0; i < obs.size(); ++i)
    if (flags[i]) center += obs[i].point;
  center /= count;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (size_t i = 0; i < obs.size(); ++i)
    if (flags[i]) {
      const Eigen::Vector3d delta = obs[i].point - center;
      covariance += delta * delta.transpose();
    }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigensolver(covariance);
  if (eigensolver.info() != Eigen::Success ||
      eigensolver.eigenvalues()[1] < 1e-6 * eigensolver.eigenvalues()[2]) {
    result.message = "weak 3D support";
    return result;
  }
  if (min_inliers >= 12) {
    std::set<std::pair<int, int>> cells;
    for (size_t i = 0; i < obs.size(); ++i)
      if (flags[i]) {
        int x = std::min(7, int(8 * obs[i].pixel.x() / obs[i].image_size.width));
        int y = std::min(3, int(4 * obs[i].pixel.y() / obs[i].image_size.height));
        cells.emplace(x, y);
      }
    if (cells.size() < 6) {
      result.message = "weak image support";
      return result;
    }
  }
  for (const auto& other : hypotheses) {
    if (distinct(other.pose, pose) && other.count >= std::ceil(count * 0.95) &&
        other.error / other.count <= error / count + 1.0) {
      result.message = "ambiguous pose solutions";
      return result;
    }
  }
  result.ok = true;
  result.transform = pose;
  result.inliers = std::move(flags);
  result.inlier_count = count;
  result.message = "estimated pose";
  return result;
}
}  // namespace clc
