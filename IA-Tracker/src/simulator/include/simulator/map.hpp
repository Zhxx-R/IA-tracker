/* @author: YueLin */

#pragma once

#include <cmath>
#include <ctime>
#include <cstdlib>

#include "Eigen/Eigen"
#include "pcl/point_types.h"
#include "pcl/point_cloud.h"
#include "opencv2/opencv.hpp"

namespace simulator
{
    struct MapConfig
    {
        int seed, obstacles;
        double size, resolution, height;
    };

    class RandomMap
    {
        private:
            cv::Mat data;
            cv::Size offset;

        public:
            const double width, height, resolution;
        
        public:
            RandomMap(MapConfig cfg, double radius,
                      double x1, double y1, double x2, double y2):
                width(cfg.size), height(cfg.size), resolution(cfg.resolution)
            {
                /* Initialize */
                cv::Size size(
                    std::round(cfg.size / cfg.resolution),
                    std::round(cfg.size / cfg.resolution)
                );
                cv::Mat map = cv::Mat::ones(size, CV_8UC1) * 0xFF;
                offset = size / 2;

                /* Generate random map */
                if(cfg.seed < 0)
                    cfg.seed = static_cast<unsigned int>(std::time(0));
                std::srand(cfg.seed);
                const int sqr = std::sqrt(cfg.obstacles);
                const int wh = std::sqrt(size.area()) / std::max(sqr, 1) + 1;
                while(cfg.obstacles--)
                    cv::rectangle(map, cv::Rect(
                        std::rand() % size.width,
                        std::rand() % size.height,
                        std::max(std::rand() % wh, wh / sqr),
                        std::max(std::rand() % wh, wh / sqr)
                    ), 0, -1);
                std::srand(static_cast<unsigned int>(std::time(0)));
                
                /* Obstacles cannot cover robots */
                const double r = 1. / cfg.resolution;
                cv::rectangle(map, cv::Rect(cv::Point(
                    std::round((std::min(x1, x2) - radius) * r) + offset.width,
                    std::round((std::min(y1, y2) - radius) * r) + offset.height
                ), cv::Point(
                    std::round((std::max(x1, x2) + radius) * r) + offset.width,
                    std::round((std::max(y1, y2) + radius) * r) + offset.height
                )), 0xFF, -1);

                /* Create ESDF */
                cv::Mat esdf;
                cv::distanceTransform(
                    map, data, cv::DIST_L2, cv::DIST_MASK_PRECISE
                );
                cv::distanceTransform(
                    ~map, esdf, cv::DIST_L2, cv::DIST_MASK_PRECISE
                );
                for(int y = 0; y < size.height; y++)
                    for(int x = 0; x < size.width; x++)
                        if(!map.at<uchar>(y, x))
                            data.at<float>(y, x) = -esdf.at<float>(y, x);
                data *= resolution;
            }

            Eigen::Vector2d index(const Eigen::Vector2d& point) const
            {
                return {std::max(std::min(
                    data.cols - 2., point.x() / resolution + offset.width
                ), 0.), std::max(std::min(
                    data.rows - 2., point.y() / resolution + offset.height
                ), 0.)};
            }

            cv::Point index(const double x, const double y) const
            {
                return {
                    static_cast<int>(std::max(std::min(
                        data.cols - 1., 
                        std::round(x / resolution) + offset.width
                    ), 0.)), 
                    static_cast<int>(std::max(std::min(
                        data.rows - 1., 
                        std::round(y / resolution) + offset.height
                    ), 0.))
                };
            }

            Eigen::Vector2d position(const cv::Point& point) const
            {
                return {
                    resolution * (point.x - offset.width),
                    resolution * (point.y - offset.height)
                };
            }

            int rows() const noexcept {return data.rows;}
            int cols() const noexcept {return data.cols;}
            const float* ptr() const noexcept {return data.ptr<float>();}
            
            float at(const cv::Point& point) const
            {
                return data.at<float>(point);
            }
            
            float at(const double x, const double y) const
            {
                return data.at<float>(index(x, y));
            }

            cv::Point2d goal() const
            {
                int x, y;
                do
                {
                    x = std::rand() % data.cols;
                    y = std::rand() % data.rows;
                }
                while(data.at<float>(y, x) <= 0);
                return {
                    resolution * (x - offset.width),
                    resolution * (y - offset.height)
                };
            }

            cv::LineIterator line(const cv::Point& p1,
                                  const cv::Point& p2) const
            {
                return {data, p1, p2};
            }

            pcl::PointCloud<pcl::PointXYZ> pointcloud(const double h) const
            {
                const int z0 = h / resolution;
                pcl::PointCloud<pcl::PointXYZ> cloud;
                for(int y = 0; y < data.rows; y++)
                    for(int x = 0; x < data.cols; x++)
                        if(data.at<float>(y, x) <= 0)
                            for(int z = 0; z < z0; z++)
                                cloud.emplace_back(
                                    resolution * (x - offset.width),
                                    resolution * (y - offset.height),
                                    resolution * z
                                );
                return cloud;
            }
    };
}
