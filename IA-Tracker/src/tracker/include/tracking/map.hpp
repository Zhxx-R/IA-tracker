/* @author: YueLin */

#pragma once

#include <cmath>

#include "Eigen/Eigen"
#include "opencv2/opencv.hpp"

namespace ia
{
    class Map
    {
        private:
            float resolution;
            cv::Mat data, esdf;
            cv::Point2d offset;

        public:
            Map() = default;

            /* Get the columns number of the map */
            int cols() const noexcept {return data.cols;}

            /* Get the rows number of the map */
            int rows() const noexcept {return data.rows;}

            /* Get the scale of the map */
            float scale() const noexcept {return resolution;}

            /* Get the index of the point */
            cv::Point index(const double x, const double y) const
            {
                return {
                    static_cast<int>(std::max(std::min(
                        std::round((x - offset.x) / scale()), cols() - 1.
                    ), 0.)),
                    static_cast<int>(std::max(std::min(
                        std::round((y - offset.y) / scale()), rows() - 1.
                    ), 0.))
                };
            }

            // /* Get the index of the point with double type */
            // cv::Point2d index2d(const double x, const double y) const {return 
            // {
            //     std::max(std::min((x - offset.x) / scale(), cols() - 2.), 0.),
            //     std::max(std::min((y - offset.y) / scale(), rows() - 2.), 0.)
            // };}

            /* Get the occupancy of the point */
            bool occupied(const cv::Point& point) const
            {
                return point.x < 0 || point.x >= cols() ||
                       point.y < 0 || point.y >= rows() ||
                       data.at<int8_t>(point) >= (int8_t)0x50;
            }

            /* Get occupied points */
            Eigen::Matrix2Xd obstacles(const double x,
                                       const double y, 
                                       const double range) const;

            /* Determine visibility */
            bool visible(const Eigen::Vector2d& p1, 
                         const Eigen::Vector2d& p2) const;

            /* Generate an occlusion-free sector */
            double sector(const double distance,
                          const Eigen::Vector2d& target, 
                          const Eigen::Vector2d& tracker) const;

            /* Update map */
            void update(const int8_t* arr, const int w, const int h,
                        const float res, const double ox, const double oy);

            float distance(const Eigen::Vector2d& pos, Eigen::Vector2d* grad);
    };
}
