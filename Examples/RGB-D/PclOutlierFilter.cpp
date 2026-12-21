#include "PclOutlierFilter.h"

#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

void FilterPclStatisticalOutliers(const std::vector<RgbdPoint> &input,
                                  std::vector<RgbdPoint> &output,
                                  int meanK, float stddevMultiplier)
{
    output.clear();
    if(input.size() < static_cast<size_t>(meanK + 1))
    {
        output = input;
        return;
    }

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZRGB>());
    cloud->points.resize(input.size());
    for(size_t i = 0; i < input.size(); ++i)
    {
        cloud->points[i].x = input[i].x;
        cloud->points[i].y = input[i].y;
        cloud->points[i].z = input[i].z;
        cloud->points[i].r = input[i].r;
        cloud->points[i].g = input[i].g;
        cloud->points[i].b = input[i].b;
    }
    cloud->width = static_cast<uint32_t>(input.size());
    cloud->height = 1;
    cloud->is_dense = true;

    pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> filter;
    filter.setInputCloud(cloud);
    filter.setMeanK(meanK);
    filter.setStddevMulThresh(stddevMultiplier);

    // Filter by indices rather than allocating and deallocating a local
    // PointCloud<PointXYZRGB>. This avoids Eigen aligned_allocator ABI mismatches
    // under -march=native when destroying temporary aligned point clouds, and is faster.
    std::vector<int> inliers;
    filter.filter(inliers);

    output.reserve(inliers.size());
    for(int idx : inliers)
        output.push_back(input[idx]);
}
