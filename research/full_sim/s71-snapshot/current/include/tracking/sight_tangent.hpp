#pragma once
#include <algorithm>
#include <utility>
#include <vector>
#include "tracking/map.hpp"

namespace ia {
// Local supporting half-plane for a predicted target hidden from the current
// observer. Freeze the selected side for both solves. This is a soft guide,
// not a visibility certificate. The ordinary LOS and body checks still apply.
class SightTangent {
    using V = Eigen::Vector2d;
    std::vector<V> points, normals;
    std::vector<std::pair<double,double>> intervals;

    V edge(const V& c, const V& q, double radius) {
        const V to=c-q;
        const double length=to.norm();
        if(length<=radius) return V::Zero();
        const V axis=to/length, left(-axis.y(),axis.x());
        intervals.clear();
        for(const V& p:points) {
            const V r=p-q;
            const double a=axis.dot(r);
            if(a<=0. || a>=length) continue;
            const double d=r.norm();
            if(d<=radius) return V::Zero();
            const double theta=std::atan2(left.dot(r),a);
            const double half=std::asin(radius/d);
            intervals.emplace_back(theta-half,theta+half);
        }
        // Only the connected angular obstruction containing the current ray
        // matters. Unrelated walls must not move the tangent to another side.
        if(intervals.empty()) return V::Zero();
        std::sort(intervals.begin(),intervals.end());
        double lo=intervals.front().first, hi=intervals.front().second;
        for(const auto& span:intervals) {
            if(span.first>hi) {
                if(hi>=0.) break;
                lo=span.first;
            }
            hi=std::max(hi,span.second);
        }
        if(lo>=0. || hi<=0.) return V::Zero();
        const double side=hi<-lo ? 1. : -1.;
        const double turn=std::min(hi,-lo);
        if(turn>=.5*std::acos(-1.)) return V::Zero();
        return -std::sin(turn)*axis + side*std::cos(turn)*left;
    }
public:
    void prepare(const Map& map, const V& c, const Eigen::Matrix2Xd& q, double margin) {
        normals.assign(std::max(0,int(q.cols())-1),V::Zero());
        const double radius=margin+std::sqrt(.5)*map.scale();
        bool loaded=false;
        // A forecast that runs through an observed wall cannot justify
        // a sidestep. Keep only the connected prefix on the target's side.
        for(int j=1;j<q.cols();++j) {
            if(!map.visible(q.col(j-1),q.col(j))) break;
            if(map.visible(c,q.col(j))) continue;
            if(!loaded) {
                const double reach=(q.colwise()-c).colwise().norm().maxCoeff();
                map.localBoundary(c,reach+radius,points,80);
                loaded=true;
            }
            normals[j-1]=edge(c,q.col(j),radius);
        }
    }
    // n points to the free side. Penalise the signed distance in metres.
    double cost(int j, const V& c, const V& q, V& gradient) const {
        if(j<0 || j>=int(normals.size())) return 0.;
        const V& n=normals[j];
        const double e=std::min(0.,n.dot(c-q));
        gradient+=2.*e*n;
        return e*e;
    }
};
}
