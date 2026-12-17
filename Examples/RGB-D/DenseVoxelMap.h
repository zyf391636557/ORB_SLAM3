#ifndef ORB_SLAM3_DENSE_VOXEL_MAP_H
#define ORB_SLAM3_DENSE_VOXEL_MAP_H

#include <opencv2/core.hpp>
#include <Eigen/Core>
#include <sophus/se3.hpp>

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>

// Approximate RGB-D map in the current SLAM world frame. Voxel centroids and
// colors are averaged from valid, aligned depth/color observations only.
class DenseVoxelMap
{
public:
    explicit DenseVoxelMap(float voxelSize, size_t maxVoxels = 1000000)
        : voxelSize_(voxelSize), maxVoxels_(maxVoxels) {}

    void Clear() { voxels_.clear(); frames_ = 0; warned_ = false; }
    size_t Size() const { return voxels_.size(); }
    size_t Frames() const { return frames_; }

    void AddFrame(const cv::Mat &meters, const cv::Mat &bgr,
                  const std::vector<cv::Point2f> &rays, const Sophus::SE3f &Twc)
    {
        // The rays correspond to 640x480 pixels sampled at stride 2.
        if(meters.size() != cv::Size(640, 480) || meters.type() != CV_32FC1 ||
           bgr.size() != meters.size() || bgr.type() != CV_8UC3 || rays.size() != 320 * 240)
            return;
        size_t index = 0;
        for(int y = 0; y < meters.rows; y += 2)
            for(int x = 0; x < meters.cols; x += 2)
            {
                const cv::Point2f &ray = rays[index++];
                const float z = meters.at<float>(y, x); // already range filtered, in meters
                if(z <= 0 || !std::isfinite(z)) continue;
                const Eigen::Vector3f position = Twc * Eigen::Vector3f(ray.x * z, ray.y * z, z);
                if(!position.allFinite()) continue;
                const double vx = std::floor(double(position.x()) / voxelSize_);
                const double vy = std::floor(double(position.y()) / voxelSize_);
                const double vz = std::floor(double(position.z()) / voxelSize_);
                const double limit = std::numeric_limits<int32_t>::max();
                if(std::abs(vx) > limit || std::abs(vy) > limit || std::abs(vz) > limit) continue;
                const Key key{static_cast<int32_t>(vx), static_cast<int32_t>(vy), static_cast<int32_t>(vz)};
                auto it = voxels_.find(key);
                if(it == voxels_.end())
                {
                    if(voxels_.size() >= maxVoxels_)
                    {
                        if(!warned_)
                        {
                            std::cerr << "Dense voxel limit reached; new voxels skipped." << std::endl;
                            warned_ = true;
                        }
                        continue;
                    }
                    it = voxels_.emplace(key, Accumulator{}).first;
                }
                Accumulator &v = it->second;
                if(v.count == std::numeric_limits<uint32_t>::max()) continue;
                const cv::Vec3b &pixel = bgr.at<cv::Vec3b>(y, x);
                v.x += position.x(); v.y += position.y(); v.z += position.z();
                v.r += pixel[2]; v.g += pixel[1]; v.b += pixel[0];
                ++v.count;
            }
        ++frames_;
    }

    bool Save(const std::string &filename) const
    {
        if(voxels_.empty())
        {
            std::cerr << "No tracked, valid depth points to save; dense PCD not written." << std::endl;
            return false;
        }
        // Write to a temporary file so failed I/O cannot truncate an existing map.
        const std::string temp = filename + ".tmp";
        std::ofstream out(temp, std::ios::binary | std::ios::trunc);
        if(!out) return false;
        out << "# .PCD v0.7 - Point Cloud Data file format\n"
            << "VERSION 0.7\nFIELDS x y z rgb\nSIZE 4 4 4 4\n"
            << "TYPE F F F F\nCOUNT 1 1 1 1\nWIDTH " << voxels_.size()
            << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << voxels_.size()
            << "\nDATA binary\n";
        for(const auto &entry : voxels_)
        {
            const Accumulator &v = entry.second;
            const float coords[3] = {float(v.x / v.count), float(v.y / v.count), float(v.z / v.count)};
            const uint32_t rgb = (uint32_t(v.r / v.count) << 16) |
                                 (uint32_t(v.g / v.count) << 8) | uint32_t(v.b / v.count);
            float packedRgb;
            std::memcpy(&packedRgb, &rgb, sizeof(rgb));
            out.write(reinterpret_cast<const char*>(coords), sizeof(coords));
            out.write(reinterpret_cast<const char*>(&packedRgb), sizeof(packedRgb));
        }
        out.close();
        if(!out)
        {
            std::remove(temp.c_str());
            return false;
        }
        if(std::rename(temp.c_str(), filename.c_str()) != 0)
        {
            std::remove(temp.c_str());
            return false;
        }
        std::cout << "Saved " << voxels_.size() << " colored dense voxels from "
                  << frames_ << " tracked frames to " << filename << std::endl;
        return true;
    }

private:
    struct Key
    {
        int32_t x, y, z;
        bool operator==(const Key &other) const
        { return x == other.x && y == other.y && z == other.z; }
    };
    struct Hash
    {
        size_t operator()(const Key &k) const
        {
            size_t h = std::hash<int32_t>{}(k.x);
            h ^= std::hash<int32_t>{}(k.y) + size_t(0x9e3779b9) + (h << 6) + (h >> 2);
            h ^= std::hash<int32_t>{}(k.z) + size_t(0x9e3779b9) + (h << 6) + (h >> 2);
            return h;
        }
    };
    struct Accumulator
    {
        double x = 0, y = 0, z = 0;
        uint64_t r = 0, g = 0, b = 0;
        uint32_t count = 0;
    };
    float voxelSize_;
    size_t maxVoxels_;
    size_t frames_ = 0;
    bool warned_ = false;
    std::unordered_map<Key, Accumulator, Hash> voxels_;
};

#endif