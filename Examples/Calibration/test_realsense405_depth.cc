#include <librealsense2/rs.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char **argv)
{
    try
    {
        float minDepth = 0.10f, maxDepth = 1.0f, reference = 0.0f;
        std::string prefix;
        for(int i = 1; i < argc; ++i)
        {
            const std::string option = argv[i];
            if(option == "--min-depth" && i + 1 < argc) minDepth = std::stof(argv[++i]);
            else if(option == "--max-depth" && i + 1 < argc) maxDepth = std::stof(argv[++i]);
            else if(option == "--reference-distance" && i + 1 < argc) reference = std::stof(argv[++i]);
            else if(option == "--output-prefix" && i + 1 < argc) prefix = argv[++i];
            else if(option == "--help")
            {
                std::cout << "Usage: " << argv[0] << " [--min-depth m] [--max-depth m]"
                          << " [--reference-distance m] [--output-prefix path]" << std::endl;
                return 0;
            }
            else throw std::invalid_argument("Unknown or incomplete option: " + option);
        }
        if(!std::isfinite(minDepth) || !std::isfinite(maxDepth) || !std::isfinite(reference) ||
           minDepth <= 0 || minDepth >= maxDepth || maxDepth > 6.0f || reference < 0 ||
           (!prefix.empty() && prefix[0] == '-'))
            throw std::invalid_argument("Require 0 < min-depth < max-depth <= 6 and nonnegative reference distance");

        rs2::context ctx;
        const rs2::device_list devices = ctx.query_devices();
        if(devices.size() == 0)
        {
            std::cerr << "No RealSense device detected" << std::endl;
            return 1;
        }
        std::cout << "Device: " << devices[0].get_info(RS2_CAMERA_INFO_NAME) << std::endl;
        rs2::pipeline pipe(ctx);
        rs2::config cfg;
        cfg.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, 30);
        cfg.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        pipe.start(cfg);

        // Discard startup frames while auto exposure settles.
        rs2::align align(RS2_STREAM_COLOR);
        rs2::frameset frames = align.process(pipe.wait_for_frames(5000));
        for(int i = 1; i < 15; ++i)
            frames = align.process(pipe.wait_for_frames(5000));
        rs2::depth_frame depth = frames.get_depth_frame();
        rs2::video_frame color = frames.get_color_frame();
        if(!depth || !color || depth.get_width() != color.get_width() ||
           depth.get_height() != color.get_height())
        {
            std::cerr << "No aligned depth and color frames received" << std::endl;
            pipe.stop();
            return 1;
        }
        const rs2_intrinsics intr = color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
        std::cout << "Color intrinsics fx=" << intr.fx << " fy=" << intr.fy
                  << " cx=" << intr.ppx << " cy=" << intr.ppy
                  << "; depth units=" << depth.get_units() << " m/unit" << std::endl;
        std::cout << "Color distortion model=" << intr.model << " coeffs=";
        for(float coeff : intr.coeffs) std::cout << coeff << ' ';
        std::cout << std::endl;
        size_t valid = 0;
        size_t filtered = 0;
        float nearest = std::numeric_limits<float>::infinity();
        float farthest = 0;
        const int width = depth.get_width(), height = depth.get_height();
        const cv::Rect center(width / 2 - 20, height / 2 - 20, 40, 40);
        std::vector<float> centerDistances;
        centerDistances.reserve(15 * center.area());
        // Use multiple aligned frames to avoid declaring one noisy depth sample accurate.
        for(int frameNumber = 0; frameNumber < 15; ++frameNumber)
        {
            if(frameNumber) frames = align.process(pipe.wait_for_frames(5000));
            rs2::depth_frame current = frames.get_depth_frame();
            for(int y = center.y; y < center.y + center.height; ++y)
                for(int x = center.x; x < center.x + center.width; ++x)
                {
                    const float meters = current.get_distance(x, y);
                    if(std::isfinite(meters) && meters >= minDepth && meters <= maxDepth)
                        centerDistances.push_back(meters);
                }
        }
        // Summarize the last acquired aligned frameset (also used for saved images).
        depth = frames.get_depth_frame();
        color = frames.get_color_frame();
        cv::Mat mask(height, width, CV_8U, cv::Scalar(0));
        cv::Mat depthGray(height, width, CV_8U, cv::Scalar(0));
        for(int y = 0; y < depth.get_height(); ++y)
            for(int x = 0; x < depth.get_width(); ++x)
            {
                const float meters = depth.get_distance(x, y);
                if(!std::isfinite(meters) || meters <= 0) continue;
                ++valid;
                if(meters >= minDepth && meters <= maxDepth)
                {
                    ++filtered;
                    mask.at<unsigned char>(y, x) = 255;
                    depthGray.at<unsigned char>(y, x) = cv::saturate_cast<unsigned char>(
                        1 + 254 * (maxDepth - meters) / (maxDepth - minDepth));
                }
                nearest = std::min(nearest, meters);
                farthest = std::max(farthest, meters);
            }
        std::cout << "Aligned BGR and depth " << depth.get_width() << "x" << depth.get_height()
                  << ", valid pixels " << valid << "/"
                  << depth.get_width() * depth.get_height()
                  << ", within [" << minDepth << ", " << maxDepth << "] m: " << filtered
                  << " (" << 100.0 * filtered / (width * height) << "%)";
        if(valid) std::cout << ", range " << nearest << ".." << farthest << " m";
        std::cout << std::endl;
        std::cout << "Center 40x40 ROI: " << centerDistances.size() << "/"
                  << 15 * center.area() << " valid samples across 15 frames";
        if(!centerDistances.empty())
        {
            const size_t middle = centerDistances.size() / 2;
            std::nth_element(centerDistances.begin(), centerDistances.begin() + middle,
                             centerDistances.end());
            const float median = centerDistances[middle];
            std::cout << ", median " << median << " m";
            if(reference > 0)
                std::cout << ", measured-reference error " << (median - reference)
                          << " m (" << 100.0 * (median / reference - 1.0f) << "%)";
        }
        else if(reference > 0)
            std::cout << "; cannot check scale until center depth is valid";
        std::cout << std::endl;

        if(!prefix.empty())
        {
            const cv::Mat bgr(cv::Size(width, height), CV_8UC3,
                              const_cast<void*>(color.get_data()), color.get_stride_in_bytes());
            cv::Mat overlay = bgr.clone();
            // Magenta contours indicate valid-depth mask boundaries; compare
            // against the physical object edges in the underlying color image.
            std::vector<std::vector<cv::Point>> contours;
            cv::findContours(mask.clone(), contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
            cv::drawContours(overlay, contours, -1, cv::Scalar(255, 0, 255), 1);
            cv::rectangle(overlay, center, cv::Scalar(0, 255, 255), 1);
            if(!cv::imwrite(prefix + "_color.png", bgr) ||
               !cv::imwrite(prefix + "_depth.png", depthGray) ||
               !cv::imwrite(prefix + "_overlay.png", overlay))
                throw std::runtime_error("Could not write inspection PNG files");
            std::cout << "Saved " << prefix << "_{color,depth,overlay}.png"
                      << " (magenta = valid depth boundary, yellow = center ROI)" << std::endl;
        }
        pipe.stop();
        return valid ? 0 : 1;
    }
    catch(const rs2::error &error)
    {
        std::cerr << "RealSense error: " << error.what() << std::endl;
        return 1;
    }
    catch(const std::exception &error)
    {
        std::cerr << "Error: " << error.what() << std::endl;
        return 1;
    }
}