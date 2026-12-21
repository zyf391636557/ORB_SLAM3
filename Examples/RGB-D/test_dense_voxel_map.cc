#include "DenseVoxelMap.h"

#include <iostream>
#include <cstdio>
#include <fstream>
#include <vector>

int main()
{
    DenseVoxelMap map(0.01f);
    const cv::Mat depth(480, 640, CV_32FC1, cv::Scalar(0));
    cv::Mat meters = depth.clone();
    cv::Mat bgr(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
    meters.at<float>(0, 0) = 0.5f;
    meters.at<float>(2, 2) = 0.0f; // invalid depth must not appear
    bgr.at<cv::Vec3b>(0, 0) = cv::Vec3b(5, 10, 200);
    std::vector<cv::Point2f> rays(320 * 240, cv::Point2f(0, 0));
    map.AddFrame(meters, bgr, rays, Sophus::SE3f(), 4, false, 8, 1.0f);
    if(map.Frames() != 1 || map.Size() != 1)
        return 1;
    const std::string path = "/tmp/orb3-dense-voxel-test.pcd";
    if(!map.Save(path)) return 1;
    std::ifstream in(path, std::ios::binary);
    std::string line;
    bool rgbField = false;
    while(std::getline(in, line) && line != "DATA binary")
        if(line == "FIELDS x y z rgb") rgbField = true;
    if(!rgbField || !in) return 1;
    float xyz[3], rgb;
    in.read(reinterpret_cast<char*>(xyz), sizeof(xyz));
    in.read(reinterpret_cast<char*>(&rgb), sizeof(rgb));
    uint32_t packed;
    std::memcpy(&packed, &rgb, sizeof(packed));
    in.close();
    std::remove(path.c_str());
    if(xyz[0] != 0 || xyz[1] != 0 || xyz[2] != 0.5f || packed != 0x00c80a05)
        return 1;
    std::cout << "Dense voxel PCD XYZRGB test passed" << std::endl;
    return 0;
}