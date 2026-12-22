#pragma once
#include <cassert>

#include "tracking/car.hpp"
#include "tracking/map.hpp"

namespace ia {
// Static rectangular footprint. Only the perimeter of nearby occupied regions
// enters the smooth objective. Full square cells are checked independently
// on candidate trajectories (including cells entirely inside the chassis).
class Footprint {
    using V = Eigen::Vector2d;
    using Pose = Eigen::Vector3d;
    double halfLength=0., halfWidth=0., rearOffset=0., diagonal=0., travel=0.;
    double cell=0., clearance=0., margin=0., far2=0., weight=0., reach=0.;
    // A query at any vehicle centre needs only one list, in map traversal order.
    V origin=V::Zero();
    double invPitch=0.;
    int side=0;
    std::vector<V> boundary;
    std::vector<std::vector<V>> nearby;

    static bool freePose(const Map& map, const Car& car) {
        const double a=.5*car.length, b=.5*car.width, halfCell=.5*map.scale();
        const V center(car.x(),car.y());
        return !map.boxBlocked(center,car.trigonometric(),a,b,halfCell);
    }
public:
    // Vehicle frame is centred at the rear axle. Dimensions never depend on the map.
    void configure(const Car& car, double horizon) {
        halfLength=car.length*.5;
        halfWidth=car.width*.5;
        rearOffset=car.wb*.5;
        diagonal=std::hypot(halfLength,halfWidth);
        travel=horizon*car.limit[0];
        side=0;
        boundary.clear();
    }

    void prepare(const Map& map, const V& rear, double safety) {
        assert(halfLength>0. && halfWidth>0. && map.scale()>0. && safety>=0.);
        if(!side || cell!=map.scale() || safety!=clearance) {
            cell=map.scale();
            clearance=safety;
            margin=clearance+cell*std::sqrt(.5);
            const double radius=diagonal+margin;
            far2=radius*radius;
            weight=500.*cell*2./(halfLength+halfWidth);
            reach=travel+rearOffset+diagonal+clearance+2*cell;
            // A whole extra cell covers rounding of the map limits. With pitch
            // greater than radius, only the same or adjacent bins can interact.
            invPitch=1./(radius+cell);
            side=2*(int(std::ceil((reach+cell)*invPitch))+1);
            nearby.resize(side*side);
        }
        map.localBoundary(rear,reach,boundary);
        for(auto& bin:nearby) bin.clear();
        origin=rear-V::Constant((side/2)/invPitch);
        for(const V& p:boundary) {
            const int x=int((p.x()-origin.x())*invPitch);
            const int y=int((p.y()-origin.y())*invPitch);
            // The extra ring is reserved for these neighbours. Append in scan
            // order so removing distant points leaves the same floating-point sum.
            assert(x>0 && x<side-1 && y>0 && y<side-1);
            for(int j=y-1;j<=y+1;++j)
                for(int i=x-1;i<=x+1;++i)
                    nearby[j*side+i].push_back(p);
        }
    }

    // d = signed distance of a cell centre to the box, minus the cell's
    // circumradius. Transform obstacle centres to the body frame only once per pose.
    double cost(const Pose& z, Pose& g) const {
        return cost(z,std::cos(z.z()),std::sin(z.z()),g);
    }
    double cost(const Pose& z, double c, double s, Pose& g) const {
        g.setZero();
        if(boundary.empty()) return 0.;
        const double cx=z.x()+rearOffset*c, cy=z.y()+rearOffset*s;
        const double u=(cx-origin.x())*invPitch, v=(cy-origin.y())*invPitch;
        // Soft control limits allow a line-search trial to leave the local window.
        if(!(u>=0. && u<side && v>=0. && v<side)) return 0.;
        double sum=0.;
        for(const V& p:nearby[int(v)*side+int(u)]) {
            const double dx=p.x()-cx, dy=p.y()-cy;
            if(dx*dx+dy*dy>=far2) continue;
            const double a=c*dx+s*dy, b=c*dy-s*dx;
            const double x=std::abs(a)-halfLength, y=std::abs(b)-halfWidth;
            if(x>=margin || y>=margin) continue;
            double dist, gx, gy;
            if(x>0. && y>0.) {
                dist=std::sqrt(x*x+y*y);
                if(dist>=margin) continue;
                gx=x/dist; gy=y/dist;
            } else {
                dist=std::max(x,y);
                gx=x>=y; gy=1.-gx;
            }
            gx=std::copysign(gx,a); gy=std::copysign(gy,b);
            const double e=margin-dist;
            sum+=e*e;
            g.x()+=2*e*(gx*c-gy*s);
            g.y()+=2*e*(gx*s+gy*c);
            g.z()+=2*e*((a+rearOffset)*gy-b*gx);
        }
        g*=weight;
        return weight*sum;
    }

    // Use the same substeps for Hybrid A*, warm starts and trajectory checks.
    static bool advance(const Map& map, Car& car, const V& u, double dt) {
        const int steps=std::max(1,int(std::round(dt/.05)));
        for(int j=0;j<steps;++j) {
            car.set(car.step(dt/steps,u));
            if(!freePose(map,car)) return false;
        }
        return true;
    }

    static bool clear(const Map& map, Car car, const Eigen::MatrixXd& path, double dt) {
        if(!path.allFinite() || map.cols()<2 || map.rows()<2) return false;
        for(int k=1;k<path.cols();++k)
            if(!advance(map,car,path.col(k).tail<2>(),dt)) return false;
        return true;
    }

    // Check the command at publication time, including when an old plan is being replayed.
    // Use the vehicle's deceleration bound and the current map, with no new target measurements.
    // The next update may be late. Extend only the first hold, without
    // assuming more deceleration is available on the subsequent commands.
    static bool stoppingClear(const Map& map, Car car, V u, double dt, double slack=0.) {
        const double dv=car.limit[2]*dt;
        if(!(dv>0) || !u.allFinite() || map.cols()<2 || map.rows()<2 ||
           !std::isfinite(slack) || slack<0.) return false;
        double hold=dt+slack;
        while(std::abs(u.x())>1e-8) {
            const int steps=std::max(1,int(std::ceil(hold/.05)));
            for(int j=0;j<steps;++j) {
                car.set(car.step(hold/steps,u));
                if(!freePose(map,car)) return false;
            }
            hold=dt;
            u.x()=std::copysign(std::max(0.,std::abs(u.x())-dv),u.x());
        }
        return true;
    }
};
}
