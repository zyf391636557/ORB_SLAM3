#include <librealsense2/rs.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <iostream>
#include <string>

int main(int argc, char **argv)
{
    if(argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " image_directory" << std::endl;
        return 1;
    }
    try
    {
        rs2::pipeline pipe;
        rs2::config config;
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, 30);
        pipe.start(config);
        const cv::Size pattern(9, 6);
        int saved = 0;
        std::cout << "SDK color camera: aim at 9x6 inner corners, press s to save, q to quit."
                  << std::endl;
        while(true)
        {
            const rs2::video_frame color = pipe.wait_for_frames().get_color_frame();
            if(!color) continue;
            const cv::Mat bgr(cv::Size(640, 480), CV_8UC3, const_cast<void*>(color.get_data()),
                              color.get_stride_in_bytes());
            cv::Mat gray, preview = bgr.clone();
            cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
            std::vector<cv::Point2f> corners;
            const bool found = cv::findChessboardCorners(gray, pattern, corners);
            if(found) cv::drawChessboardCorners(preview, pattern, corners, found);
            cv::putText(preview, "saved: " + std::to_string(saved) + " s=save q=quit",
                        cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.7,
                        cv::Scalar(0, 255, 0), 2);
            cv::imshow("RealSense D405 SDK color calibration", preview);
            const int key = cv::waitKey(1) & 255;
            if(key == 'q') break;
            if(key == 's' && found)
            {
                const std::string path = std::string(argv[1]) + "/frame_" +
                                         std::to_string(saved) + ".png";
                if(!cv::imwrite(path, bgr))
                    throw std::runtime_error("Could not write " + path);
                std::cout << "Saved " << path << std::endl;
                ++saved;
            }
        }
        pipe.stop();
        cv::destroyAllWindows();
        return saved >= 20 ? 0 : 1;
    }
    catch(const std::exception &error)
    {
        std::cerr << "SDK capture error: " << error.what() << std::endl;
        return 1;
    }
}