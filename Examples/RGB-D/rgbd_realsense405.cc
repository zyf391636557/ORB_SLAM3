#include <librealsense2/rs.hpp>

#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "DenseVoxelMap.h"
#include "System.h"

namespace
{
volatile std::sig_atomic_t running = 1;
void Stop(int) { running = 0; }
}

int main(int argc, char **argv)
{
    if(argc < 3)
    {
        std::cerr << "Usage: " << argv[0]
                  << " ORBvoc.bin RealSense405_SDK.yaml [--max-depth meters]"
                  << " [--min-depth meters] [--no-viewer] [--save-pcd dense.pcd]"
                  << " [--voxel-size meters] [--integrate-every frames]"
                  << " [--depth-filter-every frames]"
                  << " [--cloud-stride pixels] [--outlier-mean-k N]"
                  << " [--outlier-stddev S] [--no-depth-filters]"
                  << " [--no-outlier-filter]" << std::endl;
        return 1;
    }
    float minDepth = 0.01f, maxDepth = 1.0f;
    float voxelSize = 0.005f;
    int integrateEvery = 5;
    int filterEvery = 1;
    int depthFilterEvery = 1;
    int cloudStride = 4;
    int outlierMeanK = 8;
    float outlierStddev = 1.0f;
    bool viewer = true;
    bool depthFilters = true;
    bool outlierFilter = true;
    std::string pcd;
    try
    {
        for(int i = 3; i < argc; ++i)
        {
            const std::string flag = argv[i];
            if(flag == "--no-viewer") viewer = false;
            else if(flag == "--max-depth" && i + 1 < argc) maxDepth = std::stof(argv[++i]);
            else if(flag == "--min-depth" && i + 1 < argc) minDepth = std::stof(argv[++i]);
            else if(flag == "--save-pcd" && i + 1 < argc) pcd = argv[++i];
            else if(flag == "--voxel-size" && i + 1 < argc) voxelSize = std::stof(argv[++i]);
            else if(flag == "--integrate-every" && i + 1 < argc) integrateEvery = std::stoi(argv[++i]);
            else if(flag == "--filter-every" && i + 1 < argc) filterEvery = std::stoi(argv[++i]);
            else if(flag == "--depth-filter-every" && i + 1 < argc) depthFilterEvery = std::stoi(argv[++i]);
            else if(flag == "--cloud-stride" && i + 1 < argc) cloudStride = std::stoi(argv[++i]);
            else if(flag == "--outlier-mean-k" && i + 1 < argc) outlierMeanK = std::stoi(argv[++i]);
            else if(flag == "--outlier-stddev" && i + 1 < argc) outlierStddev = std::stof(argv[++i]);
            else if(flag == "--no-depth-filters") depthFilters = false;
            else if(flag == "--no-outlier-filter") outlierFilter = false;
            else throw std::invalid_argument("Unknown or incomplete option: " + flag);
        }
        if(!std::isfinite(minDepth) || !std::isfinite(maxDepth) ||
           minDepth <= 0 || minDepth >= maxDepth || maxDepth > 6.0f ||
           !std::isfinite(voxelSize) || voxelSize < 0.001f || voxelSize > 0.1f ||
           integrateEvery < 1 || integrateEvery > 300 ||
           filterEvery < 1 || filterEvery > 30 || depthFilterEvery < 1 || depthFilterEvery > 30 ||
           cloudStride < 2 || cloudStride > 16 || outlierMeanK < 3 || outlierMeanK > 64 ||
           !std::isfinite(outlierStddev) || outlierStddev < 0.1f || outlierStddev > 3.0f ||
           (!pcd.empty() && pcd[0] == '-'))
            throw std::invalid_argument("Require 0 < min-depth < max-depth <= 6, "
                                        "0.001 <= voxel-size <= 0.1, "
                                        "1 <= integrate-every <= 300, filter intervals 1..30, "
                                        "cloud-stride 2..16, mean-k 3..64, stddev 0.1..3");

        cv::FileStorage settings(argv[2], cv::FileStorage::READ);
        if(!settings.isOpened()) throw std::runtime_error("Cannot open RGB-D camera settings");
        if(static_cast<int>(settings["Camera.width"]) != 640 ||
           static_cast<int>(settings["Camera.height"]) != 480 ||
           static_cast<int>(settings["Camera.RGB"]) != 0 ||
           std::abs(static_cast<double>(settings["RGBD.DepthMapFactor"]) - 1.0) > 1e-6 ||
           static_cast<double>(settings["Camera1.fx"]) <= 0 ||
           static_cast<double>(settings["Camera1.fy"]) <= 0)
            throw std::runtime_error("Expected calibrated SDK BGR 640x480 and meter depth YAML");
        const double calibratedFx = static_cast<double>(settings["Camera1.fx"]);
        const double calibratedFy = static_cast<double>(settings["Camera1.fy"]);
        const double calibratedCx = static_cast<double>(settings["Camera1.cx"]);
        const double calibratedCy = static_cast<double>(settings["Camera1.cy"]);
        const cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) <<
            calibratedFx, 0, calibratedCx, 0, calibratedFy, calibratedCy, 0, 0, 1);
        const cv::Mat distortion = (cv::Mat_<double>(1, 5) <<
            static_cast<double>(settings["Camera1.k1"]),
            static_cast<double>(settings["Camera1.k2"]),
            static_cast<double>(settings["Camera1.p1"]),
            static_cast<double>(settings["Camera1.p2"]),
            static_cast<double>(settings["Camera1.k3"]));
        settings.release();

        rs2::pipeline pipe;
        rs2::config cfg;
        cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        cfg.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);
        rs2::pipeline_profile profile = pipe.start(cfg);
        const rs2_intrinsics colorIntr = profile.get_stream(RS2_STREAM_COLOR)
                .as<rs2::video_stream_profile>().get_intrinsics();
            if(std::abs(calibratedFx - colorIntr.fx) / colorIntr.fx > 0.05 ||
               std::abs(calibratedFy - colorIntr.fy) / colorIntr.fy > 0.05)
                std::cerr << "Warning: calibrated color fx/fy (" << calibratedFx << "/"
                      << calibratedFy << ") differ from SDK factory fx/fy ("
                      << colorIntr.fx << "/" << colorIntr.fy
                      << "). Using the YAML calibration for SLAM and depth projection; "
                      << "check color/depth alignment in your scene." << std::endl;
            // Precompute undistorted rays at 2px spacing; viewer uses every other ray.
            std::vector<cv::Point2f> pixels;
            pixels.reserve(320 * 240);
            for(int y = 0; y < 480; y += 2)
                for(int x = 0; x < 640; x += 2)
                pixels.emplace_back(static_cast<float>(x), static_cast<float>(y));
            std::vector<cv::Point2f> rays;
            cv::undistortPoints(pixels, rays, cameraMatrix, distortion);
        rs2::align align(RS2_STREAM_COLOR);
        // Persistent instances are required by the temporal filter's history.
        rs2::spatial_filter spatial;
        rs2::temporal_filter temporal;
        rs2::hole_filling_filter holeFilling;
        spatial.set_option(RS2_OPTION_FILTER_MAGNITUDE, 2.0f);
        spatial.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.5f);
        spatial.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20.0f);
        spatial.set_option(RS2_OPTION_HOLES_FILL, 0.0f);
        temporal.set_option(RS2_OPTION_FILTER_SMOOTH_ALPHA, 0.4f);
        temporal.set_option(RS2_OPTION_FILTER_SMOOTH_DELTA, 20.0f);
        temporal.set_option(RS2_OPTION_HOLES_FILL, 3.0f);
        holeFilling.set_option(RS2_OPTION_HOLES_FILL, 1.0f);
        std::signal(SIGINT, Stop);
        ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::RGBD, viewer);
            DenseVoxelMap dense(voxelSize);
            unsigned long mapId = slam.GetCurrentMapId();
        std::cout << "RGB-D aligned 640x480; distance filter [" << minDepth << ", "
                  << maxDepth << "] m; Ctrl+C to stop. Viewer: Show Points = sparse, "
                  << "Show Depth Cloud = filtered snapshot."
                        << (depthFilters ? " RealSense depth filters: spatial/temporal/hole-fill every " +
                                                  std::to_string(depthFilterEvery) + " frame(s)."
                                              : " RealSense depth filters: disabled.")
                        << (outlierFilter ? " PCL SOR enabled." : " PCL SOR disabled.")
              << (pcd.empty() ? "" : " Saving PCL-SOR voxel-fused dense PCD on exit.")
              << std::endl;
        const auto start = std::chrono::steady_clock::now();
        size_t frames = 0;
        while(running)
        {
            rs2::frameset aligned = align.process(pipe.wait_for_frames(5000));
            rs2::depth_frame depth = aligned.get_depth_frame();
            rs2::video_frame color = aligned.get_color_frame();
            if(!depth || !color || depth.get_width() != 640 || depth.get_height() != 480 ||
               color.get_width() != 640 || color.get_height() != 480)
                continue;

            if(depthFilters)
            {
                rs2::frame filtered = spatial.process(depth);
                filtered = temporal.process(filtered);
                filtered = holeFilling.process(filtered);
                if(frames % depthFilterEvery == 0)
                    depth = filtered.as<rs2::depth_frame>();
            }

            cv::Mat bgr(cv::Size(640, 480), CV_8UC3, const_cast<void*>(color.get_data()),
                        color.get_stride_in_bytes());
            const float units = depth.get_units();
            if(!std::isfinite(units) || units <= 0)
                throw std::runtime_error("Invalid depth units from RealSense SDK");
            cv::Mat meters(480, 640, CV_32F, cv::Scalar(0));
            size_t valid = 0;
            for(int y = 0; y < 480; ++y)
            {
                const auto *raw = reinterpret_cast<const uint16_t*>(
                    static_cast<const unsigned char*>(depth.get_data()) + y * depth.get_stride_in_bytes());
                float *dst = meters.ptr<float>(y);
                for(int x = 0; x < 640; ++x)
                {
                    const float z = raw[x] * units;
                    if(raw[x] == 0 || !std::isfinite(z) || z < minDepth || z > maxDepth)
                        continue;  // 0 marks invalid; excluded in both tracking and cloud.
                    dst[x] = z;
                    ++valid;
                }
            }
            if(depthFilters)
            {
                cv::Mat filteredMeters;
                // librealsense filters output Z16; convert with the sensor's
                // depth unit and then reapply the user's range gate.
                const cv::Mat filteredZ16(cv::Size(640, 480), CV_16UC1,
                    const_cast<void*>(depth.get_data()), depth.get_stride_in_bytes());
                filteredZ16.convertTo(filteredMeters, CV_32F, units);
                valid = 0;
                for(int y = 0; y < 480; ++y)
                {
                    float *row = filteredMeters.ptr<float>(y);
                    for(int x = 0; x < 640; ++x)
                        if(!std::isfinite(row[x]) || row[x] < minDepth || row[x] > maxDepth)
                            row[x] = 0.0f;
                        else
                            ++valid;
                }
                meters = filteredMeters;
            }
            const double timestamp = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - start).count();
            const Sophus::SE3f Tcw = slam.TrackRGBD(bgr, meters, timestamp);
            const unsigned long currentMapId = slam.GetCurrentMapId();
            if(currentMapId != mapId)
            {
                dense.Clear(); // A SLAM reset/atlas switch invalidates the old world frame.
                mapId = currentMapId;
                std::cerr << "SLAM map changed; discarded dense cloud from previous map." << std::endl;
            }
            if(viewer && frames % 3 == 0)
                slam.UpdateViewerSparseMapPointSnapshot();
            const bool tracked = slam.GetTrackingState() == ORB_SLAM3::Tracking::OK;
            const bool integrate = !pcd.empty() && tracked && frames % integrateEvery == 0;
            if(viewer || integrate)
            {
                std::vector<Eigen::Vector3f> points;
                std::vector<cv::Vec3b> colors;
                if(tracked)
                {
                    const Sophus::SE3f Twc = Tcw.inverse();
                    if(integrate)
                        dense.AddFrame(meters, bgr, rays, Twc, cloudStride,
                                       outlierFilter, outlierMeanK, outlierStddev);
                    if(viewer)
                    {
                        points.reserve(valid / 16);
                        colors.reserve(valid / 16);
                        // A bounded snapshot, not an accumulated dense map.
                        for(int y = 0; y < 480; y += cloudStride)
                            for(int x = 0; x < 640; x += cloudStride)
                        {
                            const cv::Point2f ray = rays[size_t(y / 2) * 320 + x / 2];
                            const float z = meters.at<float>(y, x);
                            if(z == 0) continue;
                            const Eigen::Vector3f cameraPoint(ray.x * z, ray.y * z, z);
                            const Eigen::Vector3f world = Twc * cameraPoint;
                            if(!world.allFinite()) continue;
                            points.push_back(world);
                            colors.push_back(bgr.at<cv::Vec3b>(y, x));
                        }
                    }
                }
                if(viewer) slam.SetDepthPointCloud(points, colors);
            }
            if(++frames % 30 == 0)
                std::cout << "Frame " << frames << ": valid filtered depth " << valid
                          << "/307200; tracking state " << slam.GetTrackingState()
                          << "; dense voxels " << dense.Size() << std::endl;
        }
        pipe.stop();
        slam.Shutdown();
        if(!pcd.empty() && !dense.Save(pcd))
            return 1;
        slam.SaveKeyFrameTrajectoryTUM("RealSense405_RGBD_KeyFrameTrajectory.txt");
        return 0;
    }
    catch(const std::exception &error)
    {
        std::cerr << "RGB-D error: " << error.what() << std::endl;
        return 1;
    }
}