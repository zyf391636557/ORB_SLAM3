#ifndef ORB_SLAM3_PCL_OUTLIER_FILTER_H
#define ORB_SLAM3_PCL_OUTLIER_FILTER_H

#include <vector>

struct RgbdPoint
{
    float x, y, z;
    unsigned char r, g, b;
};

// Implemented in a separate C++14 translation unit because distro PCL 1.10
// requires C++14 while the upstream ORB-SLAM3 library is built as C++11.
void FilterPclStatisticalOutliers(const std::vector<RgbdPoint> &input,
                                  std::vector<RgbdPoint> &output,
                                  int meanK, float stddevMultiplier);

#endif
