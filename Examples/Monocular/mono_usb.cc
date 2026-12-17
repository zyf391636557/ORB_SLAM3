#include <chrono>
#include <csignal>
#include <iostream>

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
}

int main(int argc, char **argv)
{
    if(argc != 3)
    {
        std::cerr << "Usage: " << argv[0]
                  << " path_to_vocabulary path_to_calibrated_settings.yaml" << std::endl;
        return 1;
    }

    cv::FileStorage settings(argv[2], cv::FileStorage::READ);
    if(!settings.isOpened())
    {
        std::cerr << "Cannot open camera settings: " << argv[2] << std::endl;
        return 1;
    }

    const int width = static_cast<int>(settings["Camera.width"]);
    const int height = static_cast<int>(settings["Camera.height"]);
    const double fx = static_cast<double>(settings["Camera1.fx"]);
    const double fy = static_cast<double>(settings["Camera1.fy"]);
    if(width != 1280 || height != 720 || fx <= 0 || fy <= 0)
    {
        std::cerr << "The calibrated YAML must specify Camera.width=1280, "
                  << "Camera.height=720 and positive Camera1.fx/fy." << std::endl;
        return 1;
    }
    if(static_cast<int>(settings["Camera.RGB"]) != 0)
    {
        std::cerr << "Set Camera.RGB to 0 for OpenCV's BGR camera frames." << std::endl;
        return 1;
    }
    settings.release();

    cv::VideoCapture camera(0, cv::CAP_V4L2);
    if(!camera.isOpened())
    {
        std::cerr << "Cannot open /dev/video0" << std::endl;
        return 1;
    }
    camera.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    camera.set(cv::CAP_PROP_FRAME_WIDTH, width);
    camera.set(cv::CAP_PROP_FRAME_HEIGHT, height);
    camera.set(cv::CAP_PROP_FPS, 30);

    cv::Mat frame;
    if(!camera.read(frame) || frame.empty())
    {
        std::cerr << "Cannot read a frame from /dev/video0" << std::endl;
        return 1;
    }
    if(frame.cols != width || frame.rows != height)
    {
        std::cerr << "Camera returned " << frame.cols << "x" << frame.rows
                  << " instead of the calibrated " << width << "x" << height << std::endl;
        return 1;
    }

    std::signal(SIGINT, Stop);
    ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, true);
    const float imageScale = slam.GetImageScale();
    const auto start = std::chrono::steady_clock::now();
    std::cout << "Reading /dev/video0; press Ctrl+C to stop and save KeyFrameTrajectory.txt"
              << std::endl;

    while(running)
    {
        if(!camera.read(frame) || frame.empty())
        {
            std::cerr << "Camera stream ended or frame read failed" << std::endl;
            break;
        }
        const double timestamp = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - start).count();

        if(frame.cols != width || frame.rows != height)
        {
            std::cerr << "Camera resolution changed during capture" << std::endl;
            break;
        }
        if(imageScale != 1.f)
        {
            cv::resize(frame, frame, cv::Size(), imageScale, imageScale);
        }
        slam.TrackMonocular(frame, timestamp);
    }

    camera.release();
    slam.Shutdown();
    slam.SaveKeyFrameTrajectoryTUM("KeyFrameTrajectory.txt");
    return 0;
}