/* @author: YueLin */

#include "mapping/map.hpp"

namespace ia
{
    Map::Map(const float res, const double radius,
             const float occupancy, const float free):
        resolution(res), filter(radius * radius)
    {
        const int size = std::ceil(2 * radius / res);
        data = cv::Mat::zeros(size, size, CV_32FC1);
        offset.x = -(size >> 1); offset.y = -(size >> 1);
        log << std::log(occupancy / (1 - occupancy)),
               std::log(free / (1 - free)),
               std::log(1e2 - 1e-2);
    }

    void Map::assign(int8_t* grid) const
    {
        #pragma omp parallel for collapse(2)
        for(int y = 0; y < data.rows; y++)
        for(int x = 0; x < data.cols; x++)
            grid[y * data.cols + x] = 1e2-1e2 
                                    / (1 + std::exp(data.at<float>(y, x)));
    }

    void Map::update(const Eigen::Vector3d& pose,
                     const Eigen::Vector3d& target,
                     const std::vector<float>& ranges,
                     const float step, const float limit)
    {
        expand(index(pose.x() + limit, pose.y() + limit));
        expand(index(pose.x() - limit, pose.y() - limit));

        const cv::Point point = index(pose.x(), pose.y());
        const bool clear = target.z() < 1e1;
        double angle = pose.z();
        for(float range: ranges)
        {
            if(std::isinf(range))
                range = limit - resolution;
            if(range < limit)
            {
                Eigen::Vector2d scan(
                    pose.x() + range * std::cos(angle),
                    pose.y() + range * std::sin(angle)
                );
                cv::Point obstacle = index(scan.x(), scan.y());

                cv::LineIterator line(data, point, obstacle);
                for(int p = line.count; --p; ++line)
                    update(data.at<float>(line.pos()), true);
                
                if(!clear || (target.head(2) - scan).squaredNorm() > filter)
                    update(data.at<float>(obstacle), false);
            }
            angle += step;
        }

        if(clear)
            cv::circle(
                data, index(target.x(), target.y()), 
                std::ceil(filter / resolution) + 1,
                cv::Scalar::all(-log.z()), -1
            );
    }

    void Map::expand(const cv::Point& point)
    {
        const int top = std::max(-point.y, 0);
        const int left = std::max(-point.x, 0);
        const int right = std::max(point.x - data.cols + 1, 0);
        const int bottom = std::max(point.y - data.rows + 1, 0);
        if(std::max(std::max(top, bottom), std::max(left, right)))
        {
            offset.y -= top;
            offset.x -= left;
            cv::copyMakeBorder(
                data, data, top, bottom, left, right,
                cv::BORDER_CONSTANT, cv::Scalar::all(0)
            );
        }
    }

    void Map::update(float& value, const int state)
    {
        value += log[state];
        if(std::fabs(value) > log.z())
            value = std::copysign(log.z(), value);
    }
}
