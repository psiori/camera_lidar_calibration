#include "../src/unique_inliers.hpp"
#include <iostream>
int main() {
  std::vector<clc::MatchIdentity> keys = {{0, 1, 7, 2.0}, {0, 1, 8, 1.0}, {0, 2, 8, 3.0}, {1, 1, 8, 4.0}};
  auto selected = clc::select_unique_inliers(keys);
  if (selected.size() != 2 || selected[0] != 1 || selected[1] != 3) {
    std::cerr << "duplicate observations retained\n";
    return 1;
  }
  return 0;
}
