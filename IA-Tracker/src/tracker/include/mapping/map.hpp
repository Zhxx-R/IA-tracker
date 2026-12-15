/* @author: YueLin */

#pragma once

#include <vector>

#include "Eigen/Eigen"
#include "opencv2/opencv.hpp"

namespace ia
{
    class Map
    {   
        public:
            const float resolution;
        
        private:
            cv::Mat data;
            cv::Point offset;
            const double filter;
            Eigen::Vector3f log;
        
        public:
            Map(const float res, const double radius,
                const float occupancy, const float free);

        public:
            size_t width() const noexcept {return data.cols;}
            size_t height() const noexcept {return data.rows;}

            cv::Point2d border() const noexcept 
            {
                return {offset.x * resolution, offset.y * resolution};
            }

            void assign(int8_t* grid) const;

            void update(const Eigen::Vector3d& pose,
                        const Eigen::Vector3d& target,
                        const std::vector<float>& ranges,
                        const float step, const float limit);
        
        private:
            void expand(const cv::Point& point);
            void update(float& point, const int state);

            cv::Point index(const double x, const double y) const
            {
                return {
                    static_cast<int>(std::round(x / resolution) - offset.x),
                    static_cast<int>(std::round(y / resolution) - offset.y)
                };
            }
    };
}
