#pragma once
#include "tracking/car.hpp"
#include "tracking/map.hpp"

namespace ia {
// Optional simulation diagnostic. Check one command and a constant-steer
// braking suffix using the local ESDF only. Does not certify dynamic safety.
inline bool stoppingClear(const Map& map, Car car, Eigen::Vector2d u, double dt) {
    const int sub=std::max(1,int(std::round(dt/.05)));
    const double dv=car.limit[2]*dt;
    if(dv<=0 || !u.allFinite() || map.cols()<2 || map.rows()<2) return false;
    Eigen::Vector2d g;
    // ESDF samples cover the whole footprint with at most 10 cm spacing.
    const int nx=std::ceil(car.length/.1), ny=std::ceil(car.width/.1);
    while(std::abs(u.x())>1e-8) {
        for(int i=0;i<sub;++i) {
            car.set(car.step(dt/sub,u));
            const Eigen::Vector2d c(car.x(),car.y()), f=car.trigonometric(), n(-f.y(),f.x());
            if(map.interpolate(c,g)>.5*std::hypot(car.length,car.width)+.10) continue;
            for(int k=0;k<=nx;++k) for(int l=0;l<=ny;++l) {
                const Eigen::Vector2d p=c+car.length*(double(k)/nx-.5)*f+car.width*(double(l)/ny-.5)*n;
                if(map.interpolate(p,g)<.10) return false;
            }
        }
        u.x()=std::copysign(std::max(0.,std::abs(u.x())-dv),u.x());
    }
    return true;
}
}
