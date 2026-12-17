/* @author: YueLin */

#include "utils/angle.h"
#include "tracking/map.hpp"

namespace ia
{
    /* Update map */
    void Map::update(const int8_t* arr, const int w, const int h,
                     const float res, const double ox, const double oy)
    {
        /* Update data */
        resolution = res;
        offset = {ox, oy};
        if(w != data.cols || h != data.rows)
            data = cv::Mat(h, w, CV_8SC1);
        std::memcpy(data.data, arr, w * h * sizeof(int8_t));

        /* Update ESDF */
        cv::Mat sdf;
        cv::Mat grid(data.size(), CV_8UC1);

        #pragma omp parallel for collapse(2)
        for(int y = 0; y < h; y++)
            for(int x = 0; x < w; x++)
                grid.at<uchar>(y, x) = arr[w * y + x] >= 0x32? 0: 0xFF;
        
        cv::distanceTransform(grid, esdf, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        cv::distanceTransform(~grid, sdf, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        
        #pragma omp parallel for collapse(2)
        for(int y = 0; y < grid.rows; y++)
            for(int x = 0; x < grid.cols; x++)
                if(!grid.at<uchar>(y, x))
                    esdf.at<float>(y, x) = -sdf.at<float>(y, x);
        esdf *= resolution;
    }

    Eigen::Matrix2Xd Map::obstacles(const double x,
                                    const double y, 
                                    const double range) const
    {
        std::vector<Eigen::Vector2d> points;
        const Eigen::Vector2d tl(x - range, y - range);
        const Eigen::Vector2d br(x + range, y + range);
        for(double y = tl.y(); y <= br.y(); y += resolution)
            for(double x = tl.x(); x <= br.x(); x += resolution)
                if(occupied(index(x, y)))
                    points.emplace_back(x, y);
        return Eigen::Map<Eigen::Matrix2Xd>(
            points.front().data(), 2, points.size()
        );
    }

    bool Map::visible(const Eigen::Vector2d& p1, 
                      const Eigen::Vector2d& p2) const
    {
        cv::LineIterator line(
            data, index(p1.x(), p1.y()), index(p2.x(), p2.y())
        );
        for(int p = 0; p < line.count; p++)
            if(occupied(line++.pos()))
                return false;
        return true;
    }

    float Map::distance(const Eigen::Vector2d& pos, Eigen::Vector2d* grad)
    {
        /* Linear interpolation */
        cv::Point2f point(
            std::max(std::min((pos.x() - offset.x) / scale(), cols() - 2.), 0.),
            std::max(std::min((pos.y() - offset.y) / scale(), rows() - 2.), 0.)
        );
        const cv::Point p11(point.x, point.y);
        const cv::Point p22(p11.x + 1, p11.y + 1);
        const cv::Point p12(p11.x, p22.y), p21(p22.x, p11.y);
        const float x1 = point.x - p11.x, y1 = point.y - p11.y;
        const float x2 = 1 - x1, y2 = 1 - y1;

        /* Calculate gradient */
        if(grad != nullptr)
        {
            grad->x() = y1 * (esdf.at<float>(p22) - esdf.at<float>(p12))
                      + y2 * (esdf.at<float>(p21) - esdf.at<float>(p11));
            grad->y() = x1 * (esdf.at<float>(p22) - esdf.at<float>(p21))
                      + x2 * (esdf.at<float>(p12) - esdf.at<float>(p11));

            //change: add esdf gradient about resolution
            *grad /= scale();
        }

        /* Calculate ESDF value */
        return x1 * y1 * esdf.at<float>(p22)
             + x1 * y2 * esdf.at<float>(p21)
             + x2 * y1 * esdf.at<float>(p12)
             + x2 * y2 * esdf.at<float>(p11);
    }

    double Map::sector(const double distance,
                       const Eigen::Vector2d& target, 
                       const Eigen::Vector2d& tracker) const
    {
        const double step = resolution / distance;
        const double start = std::atan2(tracker.y() - target.y(),
                                        tracker.x() - target.x());
        Eigen::Vector2d angles(start, start);

        auto visibility = [&](const double a) -> bool
        {
            return visible(target, target + distance * Eigen::Vector2d(
                std::cos(a), std::sin(a)
            ));
        };

        if(visibility(start))
        {
            for(double a = start + step; a <= start + PI; a += step)
            {
                if(!visibility(a))
                    break;
                angles[1] = a;
            }
            for(double a = start - step; a >= start - PI; a -= step)
            {
                if(!visibility(a))
                    break;
                angles[0] = a;
            }
        }

        else
        {
            int direction = 0;
            for(int i = 1; i * step <= PI; i++)
            {
                for(int d = -1; d <= 1; d += 2)
                {
                    const double a = start + i * d * step;
                    if(visibility(a))
                    {
                        angles.setConstant(a);
                        direction = d;
                        break;
                    }
                }
                if(direction) break;
            }

            if(!direction) return NAN;
            
            for(double a = angles[0] + direction * step;; a += direction * step)
            {
                if(std::abs(a - start) > step + PI || !visibility(a))
                    break;
                angles[1] = a;
            }
        }

        return std::atan2(
            angles.array().sin().sum(), 
            angles.array().cos().sum()
        );
    }
}
