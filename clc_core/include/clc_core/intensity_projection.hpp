#pragma once

#include <opencv2/core.hpp>
#include <vlcal/common/frame_cpu.hpp>

namespace clc {
struct IntensityProjection {
  cv::Mat intensity;
  cv::Mat point_indices;
};
IntensityProjection render_intensity_panorama(const vlcal::FrameCPU::ConstPtr& cloud, int width, int height);
IntensityProjection coarsen_intensity_panorama(const IntensityProjection& source,
                                               const vlcal::FrameCPU::ConstPtr& cloud, int factor);
bool lookup_projected_point(const IntensityProjection& projection, const cv::Point2f& pixel, int& index);
}  // namespace clc
