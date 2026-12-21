#include <librealsense2/rs.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <dirent.h>
#include <sys/stat.h>
#include <iomanip>
#include <iostream>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
struct SamplePose
{
    cv::Point2f center;
    float area = 0;
    float tilt = 0;
};

bool DiverseFrom(const SamplePose &a, const SamplePose &b)
{
    const float centerShift = cv::norm(a.center - b.center);
    const float areaRatio = std::max(a.area, b.area) / std::max(1e-6f, std::min(a.area, b.area));
    return centerShift > 35.0f || areaRatio > 1.18f || std::abs(a.tilt - b.tilt) > 7.0f;
}
}

int main(int argc, char **argv)
{
    for(int i = 1; i < argc; ++i)
        if(std::string(argv[i]) == "--help")
        {
            std::cout << "Usage: " << argv[0]
                      << " image_directory [--target N] [--min-tilted N] [--min-edge N]"
                      << " [--tilt-deg D] [--edge-fraction F]\n"
                      << "Defaults: target=30, tilted>=12, each image edge>=4, "
                      << "tilt>=15deg, edge band=15%." << std::endl;
            return 0;
        }
    if(argc < 2)
    {
        std::cerr << "Usage: " << argv[0]
                  << " image_directory [--target N] [--min-tilted N] [--min-edge N]"
                  << " [--tilt-deg D] [--edge-fraction F]" << std::endl;
        return 1;
    }

    const std::string outputDir = argv[1];
    if(outputDir.empty() || outputDir[0] == '-')
    {
        std::cerr << "image_directory must be a valid directory path (not an option). "
                  << "For help, pass any existing/new directory followed by --help." << std::endl;
        return 1;
    }
    int target = 30, minTilted = 12, minEdge = 4;
    float tiltThreshold = 15.0f, edgeFraction = 0.15f;
    try
    {
        for(int i = 2; i < argc; ++i)
        {
            const std::string option = argv[i];
            if(option == "--target" && i + 1 < argc) target = std::stoi(argv[++i]);
            else if(option == "--min-tilted" && i + 1 < argc) minTilted = std::stoi(argv[++i]);
            else if(option == "--min-edge" && i + 1 < argc) minEdge = std::stoi(argv[++i]);
            else if(option == "--tilt-deg" && i + 1 < argc) tiltThreshold = std::stof(argv[++i]);
            else if(option == "--edge-fraction" && i + 1 < argc) edgeFraction = std::stof(argv[++i]);
            else throw std::invalid_argument("Unknown or incomplete option: " + option);
        }
        if(target < 20 || minTilted < 0 || minEdge < 0 || minTilted > target || minEdge > target ||
           !std::isfinite(tiltThreshold) || tiltThreshold < 5 || tiltThreshold > 60 ||
           !std::isfinite(edgeFraction) || edgeFraction < 0.05f || edgeFraction > 0.3f)
            throw std::invalid_argument("Invalid target/quality thresholds");

        if(mkdir(outputDir.c_str(), 0755) != 0 && errno != EEXIST)
            throw std::runtime_error("Could not create output directory: " + outputDir);
        DIR *directory = opendir(outputDir.c_str());
        if(!directory) throw std::runtime_error("Could not open output directory: " + outputDir);
        struct dirent *entry;
        while((entry = readdir(directory)) != NULL)
        {
            const std::string name = entry->d_name;
            if(name.size() > 10 && name.compare(0, 6, "frame_") == 0 &&
               name.compare(name.size() - 4, 4, ".png") == 0)
            {
                closedir(directory);
                throw std::runtime_error("Output directory already has frame_N.png images; use a new directory to avoid mixing datasets");
            }
        }
        closedir(directory);

        rs2::pipeline pipe;
        rs2::config config;
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        pipe.start(config);
        const cv::Size pattern(9, 6);
        cv::Mat objectPoints(54, 3, CV_32F, cv::Scalar(0));
        for(int row = 0; row < pattern.height; ++row)
            for(int col = 0; col < pattern.width; ++col)
            {
                objectPoints.at<float>(row * pattern.width + col, 0) = static_cast<float>(col);
                objectPoints.at<float>(row * pattern.width + col, 1) = static_cast<float>(row);
            }
        const float edgeX = edgeFraction * 640.0f;
        const float edgeY = edgeFraction * 480.0f;
        int saved = 0, tilted = 0;
        int edgeCounts[4] = {0, 0, 0, 0}; // left, right, top, bottom
        const int minEachEdge = minEdge;
        SamplePose previous;
        bool havePrevious = false;
        int consecutiveDetectionFailures = 0;
        std::cout << "Auto-capturing SDK BGR8 640x480. Move the 9x6-inner-corner board across the frame, "
                  << "tilt it in multiple directions and vary distance. No key needed; q quits.\n"
                  << "Goal: " << target << " total, including " << minTilted << " tilted >= "
                  << tiltThreshold << " deg and >= " << minEachEdge << " samples at EACH "
                  << "left/right/top/bottom outer " << edgeFraction * 100 << "% band." << std::endl;

        while(saved < target || tilted < minTilted ||
              edgeCounts[0] < minEachEdge || edgeCounts[1] < minEachEdge ||
              edgeCounts[2] < minEachEdge || edgeCounts[3] < minEachEdge)
        {
            const rs2::video_frame color = pipe.wait_for_frames().get_color_frame();
            if(!color) continue;
            const cv::Mat bgr(cv::Size(640, 480), CV_8UC3, const_cast<void*>(color.get_data()),
                              color.get_stride_in_bytes());
            cv::Mat gray, preview = bgr.clone();
            cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
            std::vector<cv::Point2f> corners;
            const bool found = cv::findChessboardCorners(
                gray, pattern, corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
            std::string message;
            if(!found)
            {
                ++consecutiveDetectionFailures;
                message = "No 9x6 corners: show the entire sharp board";
            }
            else
            {
                consecutiveDetectionFailures = 0;
                cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1),
                    cv::TermCriteria(cv::TermCriteria::EPS | cv::TermCriteria::MAX_ITER, 30, 0.001));
                cv::drawChessboardCorners(preview, pattern, corners, true);
                std::vector<cv::Point2f> hull;
                cv::convexHull(corners, hull);
                const double area = std::abs(cv::contourArea(hull));
                const float minX = corners.front().x;
                float left = minX, right = minX, top = corners.front().y, bottom = top;
                for(const auto &p : corners)
                {
                    left = std::min(left, p.x); right = std::max(right, p.x);
                    top = std::min(top, p.y); bottom = std::max(bottom, p.y);
                }
                const float spanX = right - left, spanY = bottom - top;
                const bool edges[4] = {left < edgeX, right > 640.0f - edgeX,
                                       top < edgeY, bottom > 480.0f - edgeY};
                bool addsEdgeQuota = false;
                for(int side = 0; side < 4; ++side)
                    addsEdgeQuota = addsEdgeQuota || (edges[side] && edgeCounts[side] < minEachEdge);
                SamplePose pose;
                pose.center = cv::Point2f((left + right) * 0.5f, (top + bottom) * 0.5f);
                pose.area = static_cast<float>(area);

                cv::Mat rotationVector, translation;
                const cv::Mat cameraMatrix = (cv::Mat_<double>(3, 3) <<
                    437.648, 0, 326.184, 0, 437.190, 243.971, 0, 0, 1);
                const cv::Mat distortion = (cv::Mat_<double>(1, 5) <<
                    -0.0513167, 0.0537184, 0.00110392, 0.000474128, -0.0174103);
                const bool pnp = cv::solvePnP(objectPoints, corners, cameraMatrix, distortion,
                                                rotationVector, translation, false, cv::SOLVEPNP_ITERATIVE);
                if(pnp)
                {
                    cv::Mat rotation;
                    cv::Rodrigues(rotationVector, rotation);
                    const double normalZ = std::max(-1.0, std::min(1.0, std::abs(rotation.at<double>(2, 2))));
                    pose.tilt = static_cast<float>(std::acos(normalZ) * 180.0 / CV_PI);
                }
                const bool isTilted = pnp && pose.tilt >= tiltThreshold;
                const bool diverse = !havePrevious || DiverseFrom(pose, previous);
                const bool usableSize = area >= 2500.0 && spanX >= 70 && spanY >= 50;
                if(!usableSize) message = "Board too small: move closer";
                else if(!pnp) message = "Could not estimate pose";
                else if(!diverse) message = "Too similar to previous: move/tilt/change distance";
                else if((!isTilted || tilted >= minTilted) && !addsEdgeQuota)
                    message = "This view adds no remaining tilt/edge quota; move to a different region";
                else
                {
                    std::ostringstream filename;
                    filename << outputDir << "/frame_" << saved << ".png";
                    if(!cv::imwrite(filename.str(), bgr))
                        throw std::runtime_error("Could not write " + filename.str());
                    ++saved;
                    if(isTilted) ++tilted;
                    for(int side = 0; side < 4; ++side)
                        if(edges[side] && edgeCounts[side] < minEachEdge) ++edgeCounts[side];
                    previous = pose;
                    havePrevious = true;
                    std::cout << "Saved " << filename.str() << " | tilt " << std::fixed
                              << std::setprecision(1) << pose.tilt << " deg, edges " << edgeCounts[0] << "/"
                              << edgeCounts[1] << "/" << edgeCounts[2] << "/" << edgeCounts[3]
                              << "; total " << saved
                              << "/" << target << ", tilted " << tilted << "/" << minTilted
                              << std::endl;
                    message = "SAVED - move to a new location/angle";
                }
                const cv::Scalar boxColor = usableSize && diverse && pnp
                    ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
                cv::rectangle(preview, cv::Point(0, 0), cv::Point(639, 479), boxColor, 2);
                std::ostringstream detail;
                detail << "tilt=" << std::fixed << std::setprecision(1) << pose.tilt
                       << "deg edge L/R/T/B=" << edges[0] << edges[1] << edges[2] << edges[3];
                cv::putText(preview, detail.str(), cv::Point(12, 58), cv::FONT_HERSHEY_SIMPLEX,
                            0.55, boxColor, 2);
                if(area < 2500.0 || spanX < 70 || spanY < 50)
                    message = "Board too small: move closer";
            }
            std::ostringstream status;
            status << "saved " << saved << "/" << target << " tilt " << tilted << "/" << minTilted
                   << " L/R/T/B " << edgeCounts[0] << "/" << edgeCounts[1] << "/"
                   << edgeCounts[2] << "/" << edgeCounts[3] << " (each " << minEachEdge << ")";
            cv::putText(preview, status.str(), cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX,
                        0.65, cv::Scalar(0, 255, 255), 2);
            cv::putText(preview, message, cv::Point(12, 450), cv::FONT_HERSHEY_SIMPLEX,
                        0.5, cv::Scalar(255, 255, 0), 2);
            cv::imshow("RealSense D405 auto calibration capture", preview);
            if((cv::waitKey(1) & 255) == 'q') break;
            if(consecutiveDetectionFailures && consecutiveDetectionFailures % 300 == 0)
                std::cout << "Waiting for a sharp, fully visible 9x6-corner chessboard..." << std::endl;
        }
        pipe.stop();
        cv::destroyAllWindows();
        std::cout << "Capture finished: " << saved << " frames, " << tilted
                << " tilted; edge L/R/T/B=" << edgeCounts[0] << "/" << edgeCounts[1]
                << "/" << edgeCounts[2] << "/" << edgeCounts[3] << std::endl;
        return saved >= target && tilted >= minTilted &&
               edgeCounts[0] >= minEachEdge && edgeCounts[1] >= minEachEdge &&
               edgeCounts[2] >= minEachEdge && edgeCounts[3] >= minEachEdge ? 0 : 1;
    }
    catch(const rs2::error &error)
    {
        std::cerr << "RealSense error: " << error.what() << std::endl;
        return 1;
    }
    catch(const std::exception &error)
    {
        std::cerr << "Capture error: " << error.what() << std::endl;
        return 1;
    }
}
