// RealSense 405 彩色流：通过 V4L2 获取 YUYV 640x480@30 图像，单目 SLAM。
// 无需 librealsense；此模式不使用深度，因此没有绝对尺度。
#include <chrono>
#include <csignal>
#include <iostream>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "System.h"

namespace
{
volatile std::sig_atomic_t running = 1;

void Stop(int)
{
    running = 0;
}

const char *const kColorDevice =
    "/dev/v4l/by-id/usb-Intel_R__RealSense_TM__Depth_Camera_405_"
    "Intel_R__RealSense_TM__Depth_Camera_405-video-index4";
}

int main(int argc, char **argv)
{
    if(argc < 3 || argc > 7)
    {
        std::cerr << "Usage: " << argv[0]
                  << " path_to_vocabulary calibrated_color.yaml [color_device]"
                  << " [--no-viewer] [--save-pcd output.pcd]"
                  << std::endl;
        return 1;
    }
    std::string device = kColorDevice;
    std::string pcdFile;
    bool useViewer = true;
    for(int i = 3; i < argc; ++i)
    {
        if(std::string(argv[i]) == "--no-viewer") useViewer = false;
        else if(std::string(argv[i]) == "--save-pcd")
        {
            if(i + 1 == argc)
            {
                std::cerr << "--save-pcd requires a PCD filename" << std::endl;
                return 1;
            }
            pcdFile = argv[++i];
            if(pcdFile.empty() || pcdFile[0] == '-')
            {
                std::cerr << "--save-pcd requires a PCD filename" << std::endl;
                return 1;
            }
        }
        else if(device == kColorDevice) device = argv[i];
        else
        {
            std::cerr << "Unrecognized argument: " << argv[i] << std::endl;
            return 1;
        }
    }
    cv::FileStorage settings(argv[2], cv::FileStorage::READ);
    if(!settings.isOpened())
    {
        std::cerr << "Cannot open calibrated settings: " << argv[2] << std::endl;
        return 1;
    }
    const int width = static_cast<int>(settings["Camera.width"]);
    const int height = static_cast<int>(settings["Camera.height"]);
    const double fx = static_cast<double>(settings["Camera1.fx"]);
    const double fy = static_cast<double>(settings["Camera1.fy"]);
    const int colorOrder = static_cast<int>(settings["Camera.RGB"]);
    const int fps = static_cast<int>(settings["Camera.fps"]);
    settings.release();
    if(width != 640 || height != 480 || fps != 30 || fx <= 0 || fy <= 0 || colorOrder != 0)
    {
        std::cerr << "Expected calibrated RealSense color YAML: 640x480, 30fps, "
                  << "positive Camera1.fx/fy and Camera.RGB=0" << std::endl;
        return 1;
    }

    cv::VideoCapture camera(device, cv::CAP_V4L2);
    if(!camera.isOpened())
    {
        std::cerr << "Cannot open color camera: " << device << std::endl;
        return 1;
    }
    camera.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'));
    camera.set(cv::CAP_PROP_FRAME_WIDTH, width);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, height);
    camera.set(cv::CAP_PROP_FPS, fps);
    if(static_cast<int>(camera.get(cv::CAP_PROP_FOURCC)) !=
       cv::VideoWriter::fourcc('Y', 'U', 'Y', 'V'))
    {
        std::cerr << "Camera did not accept YUYV format" << std::endl;
        return 1;
    }

    cv::Mat frame;
    if(!camera.read(frame) || frame.empty() || frame.cols != width || frame.rows != height)
    {
        std::cerr << "Could not read a calibrated 640x480 color frame from " << device << std::endl;
        return 1;
    }

    std::signal(SIGINT, Stop);
    ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, useViewer);
    if(!pcdFile.empty()) slam.EnableSparsePointColors();
    const float scale = slam.GetImageScale();
    const auto start = std::chrono::steady_clock::now();
    std::cout << "Color stream " << device << "; press Ctrl+C to stop." << std::endl;
    while(running)
    {
        if(!camera.read(frame) || frame.empty() || frame.cols != width || frame.rows != height)
        {
            std::cerr << "Color frame read failed or resolution changed" << std::endl;
            break;
        }
        const double timestamp = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();
        if(scale != 1.f)
            cv::resize(frame, frame, cv::Size(), scale, scale);
        slam.TrackMonocular(frame, timestamp);
    }
    camera.release();
    slam.Shutdown();
    if(!pcdFile.empty() && !slam.SaveSparsePointCloudPCD(pcdFile, true))
    {
        std::cerr << "Sparse PCD not saved; no valid map points or output error." << std::endl;
        return 1;
    }
    slam.SaveKeyFrameTrajectoryTUM("RealSense405_KeyFrameTrajectory.txt");
    return 0;
}
