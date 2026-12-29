/* @author: YueLin */

#pragma once

#include <Eigen/Eigen>
#include <opencv2/opencv.hpp>
#include <librealsense2/rs.hpp>

namespace ia
{
    struct CameraConfig
    {
        int fps;
        float limit;
        cv::Size size;
        Eigen::Vector3f offset;
    };

    class Camera
    {
        private:
            float scale;
            rs2::pipeline pipeline;
            rs2_intrinsics intrinsics;
            const rs2::align align = rs2::align(RS2_STREAM_COLOR);
        
        public:
            const CameraConfig config;

        public:
            ~Camera();
            Camera(const CameraConfig);

            Eigen::Matrix3f intrinsic() const;
            void read(cv::Mat& bgr8, cv::Mat& depth32);

            // void convert(const cv::Mat& depth32,
            //              const Eigen::Vector4d& pose,
            //              std::vector<cv::Point3f>& pc);
    };
}
