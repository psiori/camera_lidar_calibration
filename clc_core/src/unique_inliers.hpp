#pragma once
#include <algorithm>
#include <cstddef>
#include <numeric>
#include <set>
#include <utility>
#include <vector>
namespace clc {
struct MatchIdentity {
  size_t dataset;
  int camera_keypoint;
  int lidar_point;
  double residual;
};
inline std::vector<size_t> select_unique_inliers(const std::vector<MatchIdentity>& matches) {
  std::vector<size_t> order(matches.size()), selected;
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return matches[a].residual < matches[b].residual; });
  std::set<std::pair<size_t, int>> cameras, points;
  for (size_t i : order) {
    const auto& m = matches[i];
    const auto camera = std::make_pair(m.dataset, m.camera_keypoint),
               point = std::make_pair(m.dataset, m.lidar_point);
    if (cameras.count(camera) || points.count(point)) continue;
    cameras.insert(camera);
    points.insert(point);
    selected.push_back(i);
  }
  return selected;
}
}  // namespace clc
