#pragma once
#include <algorithm>
#include <cmath>
#include "tracking/car.hpp"
#include "tracking/map.hpp"

namespace ia {
// Estimate an entrance frame once per observation. During a line search all
// geometry and gates derived from the observation are fixed.
class CornerPreview {
    using V = Eigen::Vector2d;
    int remaining = 0, cooldown = 0;
    V axis = V::Zero(), inside = V::Zero(), corner = V::Zero();
    bool blocked = false, turning = false;
    double space = 0;

    static double sweep(const Car& car, double dt, double fraction) {
        // Inside front corner under a rate-limited ramp starting straight.
        const double T = (std::ceil(car.limit[1]/(dt*car.limit[3]))+1)*dt;
        const double h = fraction*T/20;
        double y=0, yaw=0, extent=0;
        for(int i=0; i<20; ++i) {
            y += h*car.limit[0]*std::sin(yaw);
            const double psi=std::min(car.limit[1],car.limit[3]*h*(i+.5));
            yaw += h*car.limit[0]*std::tan(psi)/car.wb;
            extent = std::max(extent, y+.5*(car.length+car.wb)*std::sin(yaw)
                                      +.5*car.width*std::cos(yaw));
        }
        return extent+.20;
    }

    // Ignore map edges. Map::index clamps points outside its extent.
    static bool hit(const Map& map, const V& p) {
        const cv::Point idx=map.index(p.x(),p.y());
        return idx.x>0 && idx.y>0 && idx.x<map.cols()-1 && idx.y<map.rows()-1
            && map.occupied(idx);
    }

    bool detect(const Map& map, const V& c, const V& radial, const V& travel) {
        const V forward=radial.normalized(), side(-forward.y(), forward.x());
        const double range=radial.norm();
        double best=-1;
        for(double sign : {-1.,1.}) {
            const V n=sign*side;
            double offset=2, end=-1, solid=0;
            for(double a=.30; a<=range+1.8; a+=.05) {
                for(double d=.35; d<=1.40; d+=.05) {
                    if(hit(map,c+a*forward+d*n)) {
                        offset=std::min(offset,d);
                        end=a;
                        solid+=.05;
                        break;
                    }
                }
            }
            if(solid<.45 || end<.5 || end>range+1.55 || end<range-.85)continue;
            if(offset>.9 && travel.dot(n)<.05)continue;
            const double score=1.4-offset+travel.dot(n);
            if(score>best) {
                best=score;
                axis=forward;
                inside=n;
                corner=c+end*axis+offset*n;
            }
        }
        return best>=0;
    }

    bool wallAhead(const Map& map, const V& c, const Car& car) const {
        const V start=c+(corner-c).dot(axis)*axis;
        // Matched lateral returns can see around the target's lidar shadow.
        for(double x=.45; x<=2*car.limit[0]+1.5*car.length; x+=.05) {
            const V a=start+x*axis;
            if(hit(map,a))return true;
            bool left=false, right=false;
            for(double d=.35; d<=1.20; d+=.10) {
                left=left || hit(map,a+d*inside);
                right=right || hit(map,a-d*inside);
            }
            if(left && right)return true;
        }
        return false;
    }
public:
    bool reserve=false, view=false;
    double wSpace=60., centerScale=.12, wSight=500., wEdge=750.;
    double wTip=450., lineMargin=.48;
    bool valid() const {
        for(double x : {wSpace,centerScale,wSight,wEdge,wTip,lineMargin})
            if(!std::isfinite(x) || x<0) return false;
        return centerScale<=1.;
    }
    void reset() {
        remaining=cooldown=0;
        turning=blocked=false;
        space=0;
    }
    bool active() const {return remaining>0 && (reserve||view);}
    bool committed() const {return blocked||turning;}
    double clearance() const {return space;}
    bool update(const Map& map, const Car& car, const Eigen::Matrix2Xd& q, double dt) {
        if(!(reserve||view) || q.cols()<4 || !q.allFinite() || map.rows()<3 ||
           map.cols()<3 || !car.state().allFinite() || dt<=0 || car.wb<=0 ||
           car.limit.minCoeff()<=0 || car.limit[1]>=PI/2) {
            reset(); return false;
        }
        if(cooldown>0) {--cooldown;return false;}
        const V c(car.x(),car.y()), radial=q.col(0)-c, travel=q.col(3)-q.col(0);
        if(!remaining && radial.norm()>.1 && travel.norm()>.10 && detect(map,c,radial,travel)) {
            remaining=65;
            turning=blocked=false;
        }
        if(!remaining)return false;
        if(!turning && travel.dot(inside)>.065) {
            turning=true;
            remaining=85;
        }
        if(--remaining==0 || (!turning && (q.col(0)-corner).dot(axis)>1.) ||
           (c-corner).dot(inside)>1.) {
            reset();cooldown=12;return false;
        }
        if(!turning && !blocked)blocked=wallAhead(map,c,car);
        space=sweep(car,dt,committed()?1.:.5);
        return true;
    }

    // Return stage cost and add its derivative w.r.t. rear axle (x,y,yaw).
    // If view is enabled, this replaces just the nominal centering cost.
    double stage(const Car& car, const V& target, double angleWeight, Eigen::Vector3d& g) const {
        const V c(car.x(),car.y()), f=car.trigonometric(), dc=.5*car.wb*V(-f.y(),f.x());
        const double u=(c-corner).dot(axis), h=(corner-c).dot(inside);
        V grad=V::Zero();
        double value=0;
        if(reserve && h<space && u<-.40) {
            // Release the lateral preference smoothly as the inside wall ends.
            const double z=std::min(1.,(-u-.40)/1.25);
            const double fade=z*z*(3-2*z), slope=-6*z*(1-z)/1.25;
            const double e=space-h;
            value+=wSpace*fade*e*e;
            grad+=wSpace*(2*fade*e*inside+slope*e*e*axis);
        }
        if(turning && reserve) {
            // Rotate the clearance half-plane with the predicted turn. This
            // lets forward motion clear the corner, even if the outer wall
            // prevents a full lateral approach. The normal is fixed per knot.
            const double X=std::max(.5,(target-corner).dot(axis));
            const double Y=std::max(0.,(target-corner).dot(inside));
            const V normal=(.65*Y*axis-X*inside).normalized();
            const double radius=.5*std::hypot(car.width,car.length)+.14;
            const double tip=std::max(0.,radius-(c-corner).dot(normal));
            value+=wTip*tip*tip;
            grad-=2*wTip*tip*normal;
            // The front and rear corners can straddle a convex wall tip.
            // Prefer a center clearance of half the width plus the MPC margin.
            const V away=std::max(0.,u)*axis-std::max(0.,h)*inside;
            const double d=std::sqrt(away.squaredNorm()+1e-8);
            const double e=std::max(0.,.5*car.width+.20-d);
            value+=10*wTip*e*e;
            grad-=20*wTip*e*away/d;
        }
        if(view) {
            const V delta=target-c;
            const double r2=delta.squaredNorm();
            if(r2>1e-8) {
                const double a=angle(car.yaw()-std::atan2(delta.y(),delta.x()));
                const double k=angleWeight*centerScale;
                const double excess=std::max(0.,std::abs(a)-.70*car.fov);
                value+=k*(1-std::cos(a))+wEdge*excess*excess;
                const double da=k*std::sin(a)+std::copysign(2*wEdge*excess,a);
                grad+=da*V(-delta.y(),delta.x())/r2;
                g.z()+=da;
                const double X=(target-corner).dot(axis), Y=(target-corner).dot(inside);
                if(turning && X>0 && Y>-.30) {
                    // Signed sight clearance. The target and corner are constants.
                    const double r=std::sqrt(r2), gap=(h*X+u*Y)/r;
                    // Once the target has gone deep into the exit, leave
                    // room for the observing vehicle at the near ray end.
                    const double phase=std::min(1.,std::max(0.,(Y-car.length)/car.length));
                    const double margin=lineMargin+phase*std::max(0.,.5*std::hypot(car.width,car.length)+.20-lineMargin);
                    const double e=std::max(0.,margin-gap);
                    value+=wSight*e*e;
                    grad-=2*wSight*e*((Y*axis-X*inside)/r+gap*delta/r2);
                }
            }
        }
        g.head<2>()+=grad;
        g.z()+=grad.dot(dc);
        return value;
    }
};
} // namespace ia
