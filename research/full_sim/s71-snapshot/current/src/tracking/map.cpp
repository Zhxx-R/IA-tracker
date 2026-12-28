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

        rebuildFields();
    }

    void Map::updateLocal(const int8_t* arr, int w, int h, float res,
                          double ox, double oy, const Eigen::Vector2d& centre, double radius)
    {
        if(!(res>0 && radius>0) || !centre.allFinite() || !std::isfinite(radius)) {
            update(arr,w,h,res,ox,oy);
            return;
        }
        const int half=std::ceil(radius/res);
        const int x=std::round((centre.x()-ox)/res), y=std::round((centre.y()-oy)/res);
        const int left=std::max(0,x-half), right=std::min(w,x+half+1);
        const int top=std::max(0,y-half), bottom=std::min(h,y+half+1);
        if(right-left<2 || bottom-top<2) {
            update(arr,w,h,res,ox,oy);
            return;
        }
        resolution=res;
        offset={ox+left*double(res),oy+top*double(res)};
        data.create(bottom-top,right-left,CV_8SC1);
        for(int j=top;j<bottom;++j)
            std::memcpy(data.ptr(j-top),arr+j*w+left,(right-left)*sizeof(int8_t));
        rebuildFields();
    }

    void Map::rebuildFields()
    {
        const int w=cols(), h=rows();
        cv::Mat sdf;
        cv::Mat grid(data.size(), CV_8UC1);

        cv::compare(data,50,grid,cv::CMP_LT);
        cv::distanceTransform(grid, esdf, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        cv::distanceTransform(~grid, sdf, cv::DIST_L2, cv::DIST_MASK_PRECISE);
        
        #pragma omp parallel for collapse(2)
        for(int y = 0; y < grid.rows; y++)
            for(int x = 0; x < grid.cols; x++)
                if(!grid.at<uchar>(y, x))
                    esdf.at<float>(y, x) = -sdf.at<float>(y, x);
        esdf *= resolution;
        // Unknown space has occupancy 50. Retain conservative collision
        // checks but use the same evidence threshold as visible() for LOS.
        if(separateSight) {
            cv::compare(data,80,grid,cv::CMP_LT);
            cv::distanceTransform(grid,sight,cv::DIST_L2,cv::DIST_MASK_PRECISE);
            cv::distanceTransform(~grid,sdf,cv::DIST_L2,cv::DIST_MASK_PRECISE);
            for(int j=0;j<h;++j)
                for(int i=0;i<w;++i)
                    if(!grid.at<uchar>(j,i)) sight.at<float>(j,i)=-sdf.at<float>(j,i);
            sight *= resolution;
        }
    }

    void Map::localBoundary(const Eigen::Vector2d& c, double radius,
                            std::vector<Eigen::Vector2d>& out, int threshold) const {
        out.clear();
        const auto lo=index(c.x()-radius,c.y()-radius), hi=index(c.x()+radius,c.y()+radius);
        for(int y=std::max(1,lo.y);y<=std::min(rows()-2,hi.y);++y) {
            const auto row=data.ptr<int8_t>(y);
            const auto up=data.ptr<int8_t>(y-1), down=data.ptr<int8_t>(y+1);
            for(int x=std::max(1,lo.x);x<=std::min(cols()-2,hi.x);++x)
                if(row[x]>=threshold && (row[x-1]<threshold || row[x+1]<threshold ||
                                         up[x]<threshold || down[x]<threshold))
                    out.emplace_back(offset.x+x*double(resolution),offset.y+y*double(resolution));
        }
    }

    bool Map::boxBlocked(const Eigen::Vector2d& c, const Eigen::Vector2d& f,
                         double a, double b, double margin) const {
        if(cols()<2 || rows()<2 || !c.allFinite() || !f.allFinite()) return true;
        const double u=std::abs(f.x()),v=std::abs(f.y()),h=.5*resolution;
        const double rx=a*u+b*v+h+margin,ry=a*v+b*u+h+margin;
        if(c.x()-rx<offset.x || c.y()-ry<offset.y ||
           c.x()+rx>offset.x+(cols()-1)*resolution || c.y()+ry>offset.y+(rows()-1)*resolution)
            return true;
        // Only skip SAT inside the map. Allow a half-diagonal each for
        // the occupied cell and for bilinear interpolation of the ESDF.
        Eigen::Vector2d grad;
        if(interpolate(c,grad)>std::hypot(a+margin,b+margin)+2*std::sqrt(2.)*h)
            return false;
        const double extra=h*(u+v)+margin;
        const auto lo=index(c.x()-rx,c.y()-ry),hi=index(c.x()+rx,c.y()+ry);
        for(int y=lo.y;y<=hi.y;++y) {
            const double dy=offset.y+y*double(resolution)-c.y();
            if(std::abs(dy)>ry) continue;
            const auto row=data.ptr<int8_t>(y);
            for(int x=lo.x;x<=hi.x;++x) if(row[x]>=50) {
                const double dx=offset.x+x*double(resolution)-c.x();
                if(std::abs(dx)<=rx && std::abs(dx*f.x()+dy*f.y())<=a+extra &&
                   std::abs(dy*f.x()-dx*f.y())<=b+extra) return true;
            }
        }
        return false;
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
