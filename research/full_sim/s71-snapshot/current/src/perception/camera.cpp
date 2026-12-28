/* @author: YueLin */

#include <cmath>
#include <chrono>
#include <thread>

#include "perception/camera.hpp"

namespace ia
{
    Camera::~Camera()
    {
        pipeline.stop();
    }

    Camera::Camera(const CameraConfig params): config(params)
    {
        /* Setting up the camera */
        rs2::config cfg;
        cfg.enable_stream(
            RS2_STREAM_DEPTH, 
            params.size.width, 
            params.size.height, 
            RS2_FORMAT_Z16, 
            params.fps
        );
        cfg.enable_stream(
            RS2_STREAM_COLOR, 
            params.size.width, 
            params.size.height, 
            RS2_FORMAT_BGR8, 
            params.fps
        );

        /* Start the camera */
        rs2::pipeline_profile p = pipeline.start(cfg);
        std::this_thread::sleep_for(std::chrono::seconds(1));

        /* Get the scale of depth */
        scale = p.get_device().first<rs2::depth_sensor>().get_depth_scale();
        
        /* Get the intrinsic matrix */
        intrinsics = p.get_stream(RS2_STREAM_COLOR).as
        <rs2::video_stream_profile>().get_intrinsics();
    }

    Eigen::Matrix3f Camera::intrinsic() const
    {
        Eigen::Matrix3f parameters;
        parameters << intrinsics.fx, 0, intrinsics.ppx,
                      0, intrinsics.fy, intrinsics.ppy,
                      0, 0, 1;
        return parameters;
    }

    void Camera::read(cv::Mat& color, cv::Mat& depth)
    {
        rs2::frameset frame = align.process(pipeline.wait_for_frames());
        cv::Mat(
            config.size, CV_16UC1, (void*)frame.get_depth_frame().get_data(), 0
        ).convertTo(depth, CV_32FC1, scale);
        cv::medianBlur(depth, depth, 3);
        color = cv::Mat(
            config.size, CV_8UC3, (void*)frame.get_color_frame().get_data(), 0
        );
    }

    // void Camera::convert(const cv::Mat& depth,
    //                      const Eigen::Vector4d& pose,
    //                      std::vector<cv::Point3f>& pc)
    // {
    //     pc.clear();
    //     const float fx = 1. / intrinsics.fx, fy = 1. / intrinsics.fy;
    //     const float sin = std::sin(pose.yaw()), cos = std::cos(pose.yaw());
    //     for(int v = 0; v < depth.rows; v++)
    //         for(int u = 0; u < depth.cols; u++)
    //         {
    //             float d = depth.at<float>(v, u);
    //             if(d > config.limit && !std::isnan(d))
    //             {
    //                 float x = fx * (u - intrinsics.ppx) * d - config.offset.y();
    //                 float y = fy * (v - intrinsics.ppy) * d - config.offset.z();
    //                 d += config.offset.x();
    //                 pc.emplace_back(
    //                     x * sin + d * cos + pose.x(),
    //                     d * sin - x * cos + pose.y(), pose.z() - y
    //                 );
    //             }
    //         }
    // }
}
