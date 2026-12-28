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
            cv::Mat data, esdf, sight;
            cv::Point2d offset;
            void rebuildFields();

        public:
            bool separateSight=false;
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

            void localBoundary(const Eigen::Vector2d& c, double radius,
                               std::vector<Eigen::Vector2d>& out, int threshold=50) const;
            bool boxBlocked(const Eigen::Vector2d& c, const Eigen::Vector2d& forward,
                            double halfLength, double halfWidth, double margin) const;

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

            // Keep the global mapper intact. Copy a square, grid-aligned window
            // into the planner, including unknown cells and the original cell centres.
            void updateLocal(const int8_t* arr, int w, int h, float res,
                             double ox, double oy, const Eigen::Vector2d& centre,
                             double radius);

            // Use double for interpolation and return the derivative of the
            // actual clamped interpolant. Cancelling nearly equal float values
            // changes the line search near the visibility boundary.
            // Uniform tensor cubic B-spline with replicated edge coefficients.
            // Returns D and its gradient, and H times the target-side displacement.
            double sight71(const Eigen::Vector2d& p, const Eigen::Vector2d& shift,
                           Eigen::Vector2d& g, Eigen::Vector2d& hv) const {
                const double inv=1./double(scale());
                const double x=(p.x()-offset.x)*inv, y=(p.y()-offset.y)*inv;
                const int i=int(std::floor(x)), j=int(std::floor(y));
                const auto basis=[](double t,double *w,double *d,double *dd) {
                    const double u=1.-t;
                    w[0]=u*u*u/6.; w[3]=t*t*t/6.;
                    w[1]=2./3.-t*t+3.*w[3]; w[2]=2./3.-u*u+3.*w[0];
                    d[0]=-.5*u*u; d[3]=.5*t*t;
                    d[1]=-2.*t+3.*d[3]; d[2]=2.*u+3.*d[0];
                    dd[0]=u; dd[1]=3.*t-2.; dd[2]=1.-3.*t; dd[3]=t;
                };
                double a[4],b[4],c[4],r[4],s[4],t[4];
                basis(x-i,a,b,c);basis(y-j,r,s,t);
                const cv::Mat& f=sight.empty()?esdf:sight;
                const bool inner=i>0 && i+2<f.cols && j>0 && j+2<f.rows;
                double val=0,gx=0,gy=0,xx=0,xy=0,yy=0;
                for(int l=0;l<4;++l) {
                    const float* v=f.ptr<float>(inner?j+l-1:std::max(0,std::min(f.rows-1,j+l-1)));
                    double z[4];
                    for(int k=0;k<4;++k) z[k]=v[inner?i+k-1:std::max(0,std::min(f.cols-1,i+k-1))];
                    const auto dot=[&](const double *w){return w[0]*z[0]+w[1]*z[1]+w[2]*z[2]+w[3]*z[3];};
                    const double f0=dot(a),fx=dot(b);
                    val+=r[l]*f0;gx+=r[l]*fx;gy+=s[l]*f0;
                    xx+=r[l]*dot(c);xy+=s[l]*fx;yy+=t[l]*f0;
                }
                g=inv*Eigen::Vector2d(gx,gy);
                hv=(inv*inv)*Eigen::Vector2d(xx*shift.x()+xy*shift.y(),xy*shift.x()+yy*shift.y());
                return val;
            }
            double interpolate(const Eigen::Vector2d& pos, Eigen::Vector2d& g, bool ray=false) const
            {
                const double u=(pos.x()-offset.x)/scale(), v=(pos.y()-offset.y)/scale();
                const double x=std::max(0.,std::min(u,cols()-1.));
                const double y=std::max(0.,std::min(v,rows()-1.));
                const int i=std::min(int(x),cols()-2), j=std::min(int(y),rows()-2);
                const double a=x-i, b=y-j;
                const cv::Mat& field=(ray && !sight.empty())?sight:esdf;
                const double A=field.at<float>(j,i), B=field.at<float>(j,i+1);
                const double C=field.at<float>(j+1,i), D=field.at<float>(j+1,i+1);
                g.x()=x==u? ((1-b)*(B-A)+b*(D-C))/scale():0;
                g.y()=y==v? ((1-a)*(C-A)+a*(D-B))/scale():0;
                return (1-b)*((1-a)*A+a*B)+b*((1-a)*C+a*D);
            }

            float distance(const Eigen::Vector2d& pos, Eigen::Vector2d* grad);
    };
}
