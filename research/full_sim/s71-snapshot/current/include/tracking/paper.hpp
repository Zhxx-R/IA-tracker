#pragma once
#include "tracking/car.hpp"
#include "tracking/map.hpp"
#include "tracking/footprint.hpp"
#include "tracking/sight_tangent.hpp"

namespace ia {
// Experimental R9 tracking objective. Same control-space L-BFGS, with the
// simulated sensor origin, substeps and actuator projection in the objective.
class PaperObjective {
    using V = Eigen::Vector2d;
    using Pose = Eigen::Vector3d;
    struct Stage {
        V slope, carry, residual;
        Pose g, sweptState;
        V sweptInput;
        Eigen::Matrix3d A;
        Eigen::Matrix<double,3,2> B;
    };
    std::vector<Stage> cache;
public:
    bool legacyFloat=false;
    bool terminalClearance=false; int mask=3; double terms[11];
    bool sweptBody=false, softControls=false, cumulativeSight=false;
    Footprint footprint;
    SightTangent tangent;
    bool useTangent=false;
    // Optional for the isolated first-action experiment. Each pair of
    // rows is one predicted path, in the same frame and at the same knots
    // as q. An empty matrix retains the original angular objective.
    Eigen::MatrixXd viewSamples;
    double bodyClearance=.20, sightClearance=.15;
    // Local corner experiment only, with sensor above the wall and
    // target to its right. Callers supply the observed tangent vertex.
    bool cornerPlane=false, worstSample=false;
    V vertex=V::Zero();
    // Compare two executable plans using a terminal range residual. Continue
    // the last radial rate for one horizon, without extrapolating a new path.
    // This is a selection criterion only, outside both smooth L-BFGS solves.
    static double terminalRangeCost(const Car& car, const Eigen::MatrixXd& path,
                                    const Eigen::Matrix2Xd& target, double td) {
        const int n=path.cols()-1;
        if(n<2 || target.cols()!=n+1) return 0.;
        const double b=.5*car.wb;
        const auto range=[&](int i) {
            const double yaw=path(2,i);
            const V centre=path.col(i).head<2>()+b*V(std::cos(yaw),std::sin(yaw));
            return (target.col(i)-centre).norm();
        };
        const double d=range(n);
        const double error=d-(td-b)+n*(d-range(n-1));
        return .5*error*error;
    }

// Signed rectangle-to-disc gap. Derivative w.r.t. rear-axle pose.
// At a tie inside the rectangle, select the x face as Footprint does.
static double targetGap(const Pose& z,double c,double s,const V& q,Pose& dg){
    double dx=q.x()-z.x(),dy=q.y()-z.y();
    double a=c*dx+s*dy-.325,b=c*dy-s*dx;
    double x=std::abs(a)-.5,y=std::abs(b)-.4,d,gx,gy;
    if(x>0 && y>0){ d=std::sqrt(x*x+y*y);gx=x/d;gy=y/d; }
    else {d=std::max(x,y);gx=x>=y;gy=1.-gx;}
    gx=std::copysign(gx,a);gy=std::copysign(gy,b);
    dg<<-gx*c+gy*s,-gx*s-gy*c,b*gx-(a+.325)*gy;
    return d-.25;
}
Eigen::Matrix<double,2,24> samples;
bool rect=false,mapped=false;
    bool directional=false; V revision[6];

    // C1 saturation. The central region is exactly linear. A quadratic
    // transition rounds the two corners without exceeding either bound.
    static double saturate(double x, double bound, double width, double& derivative) {
        const double d=bound-std::abs(x);
        if(d>=width) {derivative=1.; return x;}
        if(d<=-width) {derivative=0.; return std::copysign(bound,x);}
        derivative=(d+width)/(2.*width);
        return std::copysign(bound-width*derivative*derivative,x);
    }

    double evaluate(Map& map, Car car, const Eigen::Matrix2Xd& q, double dt,
                    double td, const Eigen::VectorXd& x, Eigen::VectorXd& grad,
                    Eigen::Matrix3Xd& pos, Eigen::Matrix2Xd& cmd) {
        const int n=q.cols(), sub=std::max(1,int(std::round(dt/.05)));
        const double h=dt/sub, b=car.wb/2;
        double total=0;
        cache.resize(n);
        for(int j=0;j<n;++j) {
            auto& s=cache[j];
            V u(x[j],x[j+n]);
            s.sweptState.setZero();
            s.sweptInput.setZero();
            for(int k=0;k<2;++k) {
                const double prev=cmd(k,j), rate=car.limit[k+2]*dt;
                if(softControls) {
                    cmd(k,j+1)=u[k];
                    s.carry[k]=0.; s.slope[k]=1.;
                    continue;
                }
                const double clip=std::max(-car.limit[k],std::min(car.limit[k],u[k]));
                cmd(k,j+1)=std::max(prev-rate,std::min(prev+rate,clip));
                s.carry[k]=clip!=cmd(k,j+1);
                s.slope[k]=!s.carry[k] && clip==u[k];
            }
            s.residual=u-cmd.col(j+1);
            total+=s.residual.squaredNorm();
            s.A.setIdentity(); s.B.setZero();
            const double v=cmd(0,j+1), tanD=std::tan(cmd(1,j+1));
            Pose z=pos.col(j);
            double co=std::cos(z.z()),si=std::sin(z.z());
            for(int a=0;a<sub;++a) {
                const V side(-si,co);
                s.A.topRows<2>() += (h*v)*side*s.A.row(2);
                s.B.topRows<2>() += (h*v)*side*s.B.row(2);
                s.B.col(0)+=h*Pose(co,si,tanD/car.wb);
                s.B(2,1)+=h*v*(1+tanD*tanD)/car.wb;
                z+=h*v*Pose(co,si,tanD/car.wb);
                // The end of this substep is the start of the next one.
                if(sweptBody || a+1<sub) {
                    co=std::cos(z.z());
                    si=std::sin(z.z());
                }
                if(sweptBody) {
                    Pose gz;
                    const double penalty=footprint.cost(z,co,si,gz);
                    if(penalty==0.) continue;
                    total+=penalty/sub;
                    s.sweptState+=s.A.transpose()*gz/sub;
                    s.sweptInput+=s.B.transpose()*gz/sub;
                }
            }
            z.z()=angle(z.z());
            pos.col(j+1)=z;
            car.set(z);
            V c(car.x(),car.y()), r=q.col(j)-c, gc=V::Zero(), normal;
            const double d=std::max(1e-6,r.norm());
            const double yaw=angle(z.z()-std::atan2(r.y(),r.x()));
            const double edge=std::max(0.,std::abs(yaw)-car.fov);
            const double near=std::max(0.,.5*car.length+.25+.3-d);
            const double range=d-(td-b);
            const bool cone=viewSamples.rows()>0;
            total+=1-std::cos(yaw)+.5*range*range+(cone?0.:80*edge*edge)+250*near*near;
            double ga=std::sin(yaw);
            if(!cone) {
                ga+=160*std::copysign(edge,yaw);
            }
            gc+=ga*V(-r.y(),r.x())/(d*d)-(range-500*near)*r/d;
            const V f=car.trigonometric(), side(-f.y(),f.x());
            if(cone) {
                // Signed distance to the nearer supporting half-plane of
                // the camera cone. Differentiate its active face only.
                const double sa=std::sin(car.fov), ca=std::cos(car.fov);
                const double weight=80./(worstSample?1:viewSamples.rows()/2);
                const V offset=c-vertex;
                const double radius=std::max(1e-8,offset.norm());
                double minimum=0., maxYaw=0.;
                V maxPosition=V::Zero();
                for(int i=0;i<viewSamples.rows();i+=2) {
                    const V rel=viewSamples.block<2,1>(i,j)-c;
                    const double lat=side.dot(rel), along=f.dot(rel);
                    const double signedCos=std::copysign(ca,lat);
                    double gap=sa*along-signedCos*lat;
                    V dg=signedCos*side-sa*f;
                    double dy=sa*lat+signedCos*along;
                    const V sample=viewSamples.block<2,1>(i,j)-vertex;
                    if(cornerPlane && sample.y()<0. && sample.x()>0.) {
                        const V n(-sample.y(),sample.x());
                        const double los=n.dot(offset)/radius;
                        if(los<gap) {
                            gap=los;
                            dg=n/radius-los*offset/(radius*radius);
                            dy=0.;
                        }
                    }
                    if(gap>=0.) continue;
                    if(worstSample) {
                        if(gap<minimum) {minimum=gap; maxYaw=dy; maxPosition=dg;}
                        continue;
                    }
                    total+=weight*gap*gap;
                    gc+=2*weight*gap*dg;
                    ga+=2*weight*gap*dy;
                }
                if(worstSample) {
                    total+=weight*minimum*minimum;
                    gc+=2*weight*minimum*maxPosition;
                    ga+=2*weight*minimum*maxYaw;
                }
            }
            // Accumulate clearance deficits before squaring. Keep R9's
            // worst-point policy available for the original baseline.
            double violation=0;
            V ray=V::Zero();
            if(!(cone && cornerPlane)) {
                if(cumulativeSight) {
                    for(int k=1;k<=8;++k) {
                        const double t=k/8.;
                        const double e=sightClearance-map.interpolate(c+(1-t)*r,normal,true);
                        if(e>0.) {violation+=e; ray+=t*normal;}
                    }
                } else for(int k=1;k<32;++k) {
                    const double t=k/32.;
                    const double err=sightClearance-(legacyFloat?map.distance(c+t*r,&normal):map.interpolate(c+t*r,normal,true));
                    if(err>violation) {violation=err; ray=(1-t)*normal;}
                }
            }
            total+=250*violation*violation;
            gc-=500*violation*ray;
            if(useTangent) {
                V g=V::Zero();
                total+=250*tangent.cost(j,c,q.col(j),g);
                gc+=250*g;
            }
            double gy=ga;
            // Terminal clearance along the direction needed to keep range.
            // Estimate signed travel from predictions, frozen for this solve.
            if(terminalClearance && sweptBody && j==n-1 && n>1) {
                const V axis(std::cos(pos(2,0)),std::sin(pos(2,0)));
                const double speed=(q.col(n-1)-q.col(0)).dot(axis)/((n-1)*dt);
                const double reference=std::max(-car.limit.x(),std::min(car.limit.x(),speed));
                const double step=dt*reference;
                // Sum squared longitudinal drift over the same probe interval.
                const double sumTimeSquared=dt*dt*n*(n+1)*(2*n+1)/6.;
                const double dv=cmd(0,n)-reference;
                total+=.5*sumTimeSquared*dv*dv;
                s.sweptInput.x()+=sumTimeSquared*dv;
                for(int k=1;k<=n;++k) {
                    const double l=k*step;
                    Pose probe=z,g;
                    probe.head<2>()+=l*f;
                    const double cost=footprint.cost(probe,f.x(),f.y(),g);
                    total+=cost/n;
                    gc+=g.head<2>()/n;
                    // gc's b*side lever arm is added below for sensor terms.
                    gy+=(g.z()+(l-b)*g.head<2>().dot(side))/n;
                }
            }
            if(!sweptBody) for(int a=-1;a<=1;++a) for(int l=-1;l<=1;++l) {
                const V off=.5*(a*car.length*f+l*car.width*side);
                const double err=bodyClearance-(legacyFloat?map.distance(c+off,&normal):map.interpolate(c+off,normal));
                if(err<=0) continue;
                total+=500*err*err;
                const V g=-1000*err*normal;
                gc+=g;
                gy+=g.dot(V(-off.y(),off.x()));
            }
            s.g<<gc,gy+b*gc.dot(side);
        }
        Pose adj=Pose::Zero();
        V carry=V::Zero();
        for(int j=n-1;j>=0;--j) {
            auto& s=cache[j];
            const V du=cmd.col(j+1)-cmd.col(j);
            const V smooth=V(.08,1.).cwiseProduct(du);
            total+=du.dot(smooth);
            adj+=s.g;
            V g=carry+s.B.transpose()*adj+2*(smooth-s.residual)+s.sweptInput;
            V prev=-2*smooth;
            if(softControls) for(int k=0;k<2;++k) {
                const double u=cmd(k,j+1), rate=car.limit[k+2]*dt;
                const double mag=u-std::max(-car.limit[k],std::min(car.limit[k],u));
                const double diff=du[k]-std::max(-rate,std::min(rate,du[k]));
                total+=500*(mag*mag+diff*diff);
                g[k]+=1000*(mag+diff);
                prev[k]-=1000*diff;
            }
            const V raw=s.slope.cwiseProduct(g)+2*s.residual;
            grad[j]=raw.x(); grad[j+n]=raw.y();
            carry=s.carry.cwiseProduct(g)+prev;
            adj=(s.A.transpose()*adj+s.sweptState).eval();
        }
        return total;
    }
    double evaluateR30(Map& map, Car car, const Eigen::Matrix2Xd& q, double dt,
                    double td, const Eigen::VectorXd& x, Eigen::VectorXd& grad,
                    Eigen::Matrix3Xd& pos, Eigen::Matrix2Xd& cmd) {
        const int n=q.cols(), sub=std::max(1,int(std::round(dt/.05)));
        const double h=dt/sub, b=car.wb/2;
        double total=0;
        cache.resize(n);
        for(int j=0;j<n;++j) {
            auto& s=cache[j];
            V u(x[j],x[j+n]);
            s.sweptState.setZero();
            s.sweptInput.setZero();
            for(int k=0;k<2;++k) {
                const double prev=cmd(k,j), rate=car.limit[k+2]*dt;
                if(softControls) {
                    const double width=.01*std::min(rate,car.limit[k]);
                    double mag,inc;
                    const double goal=saturate(u[k],car.limit[k],width,mag);
                    const double delta=saturate(goal-prev,rate,width,inc);
                    cmd(k,j+1)=prev+delta;
                    s.slope[k]=mag*inc;
                    s.carry[k]=1.-inc;
                    continue;
                }
                const double clip=std::max(-car.limit[k],std::min(car.limit[k],u[k]));
                cmd(k,j+1)=std::max(prev-rate,std::min(prev+rate,clip));
                s.carry[k]=clip!=cmd(k,j+1);
                s.slope[k]=!s.carry[k] && clip==u[k];
            }
            s.residual=u-cmd.col(j+1);
            total+=s.residual.squaredNorm();
            s.A.setIdentity(); s.B.setZero();
            const double v=cmd(0,j+1), tanD=std::tan(cmd(1,j+1));
            Pose z=pos.col(j);
            double co=std::cos(z.z()),si=std::sin(z.z());
            for(int a=0;a<sub;++a) {
                const V side(-si,co);
                s.A.topRows<2>() += (h*v)*side*s.A.row(2);
                s.B.topRows<2>() += (h*v)*side*s.B.row(2);
                s.B.col(0)+=h*Pose(co,si,tanD/car.wb);
                s.B(2,1)+=h*v*(1+tanD*tanD)/car.wb;
                z+=h*v*Pose(co,si,tanD/car.wb);
                // The end of this substep is the start of the next one.
                if(sweptBody || a+1<sub) {
                    co=std::cos(z.z());
                    si=std::sin(z.z());
                }
                if(sweptBody) {
                    Pose gz;
                    double penalty=footprint.cost(z,co,si,gz);
                    
                    if(rect){
                        Pose dg;
                        const double d=targetGap(z,co,si,samples.col(4*j+a),dg);
                        const double e=std::max(0.,.30-d);
                        penalty+=250*e*e;
                        
                        gz-=500*e*dg;
                    }
                    if(penalty==0.) continue;
                    total+=penalty/sub;
                    s.sweptState+=s.A.transpose()*gz/sub;
                    s.sweptInput+=s.B.transpose()*gz/sub;
                }
            }
            z.z()=angle(z.z());
            pos.col(j+1)=z;
            car.set(z);
            V c(car.x(),car.y()), r=q.col(j)-c, gc=V::Zero(), normal;
            const double d=std::max(1e-6,r.norm());
            const double yaw=angle(z.z()-std::atan2(r.y(),r.x()));
            const double edge=std::max(0.,std::abs(yaw)-car.fov);
            const double near=rect?0.:std::max(0.,.5*car.length+.25+.3-d);
            const double range=d-(td-b);
            const bool cone=viewSamples.rows()>0;
            total+=1-std::cos(yaw)+.5*range*range+(cone?0.:80*edge*edge)+250*near*near;
            double ga=std::sin(yaw);
            if(!cone) {
                ga+=160*std::copysign(edge,yaw);
            }
            gc+=ga*V(-r.y(),r.x())/(d*d)-(range-500*near)*r/d;
            const V f=car.trigonometric(), side(-f.y(),f.x());
            if(cone) {
                // Signed distance to the nearer supporting half-plane of
                // the camera cone. Differentiate its active face only.
                const double sa=std::sin(car.fov), ca=std::cos(car.fov);
                const double weight=80./(worstSample?1:viewSamples.rows()/2);
                const V offset=c-vertex;
                const double radius=std::max(1e-8,offset.norm());
                double minimum=0., maxYaw=0.;
                V maxPosition=V::Zero();
                for(int i=0;i<viewSamples.rows();i+=2) {
                    const V rel=viewSamples.block<2,1>(i,j)-c;
                    const double lat=side.dot(rel), along=f.dot(rel);
                    const double signedCos=std::copysign(ca,lat);
                    double gap=sa*along-signedCos*lat;
                    V dg=signedCos*side-sa*f;
                    double dy=sa*lat+signedCos*along;
                    const V sample=viewSamples.block<2,1>(i,j)-vertex;
                    if(cornerPlane && sample.y()<0. && sample.x()>0.) {
                        const V n(-sample.y(),sample.x());
                        const double los=n.dot(offset)/radius;
                        if(los<gap) {
                            gap=los;
                            dg=n/radius-los*offset/(radius*radius);
                            dy=0.;
                        }
                    }
                    if(gap>=0.) continue;
                    if(worstSample) {
                        if(gap<minimum) {minimum=gap; maxYaw=dy; maxPosition=dg;}
                        continue;
                    }
                    total+=weight*gap*gap;
                    gc+=2*weight*gap*dg;
                    ga+=2*weight*gap*dy;
                }
                if(worstSample) {
                    total+=weight*minimum*minimum;
                    gc+=2*weight*minimum*maxPosition;
                    ga+=2*weight*minimum*maxYaw;
                }
            }
            // Accumulate clearance deficits before squaring. Keep R9's
            // worst-point policy available for the original baseline.
            double violation=0;
            V ray=V::Zero();
            if(!(cone && cornerPlane)) {
                if(cumulativeSight) {
                    for(int k=1;k<=8;++k) {
                        const double t=k/8.;
                        if(directional){
                        const auto pos71=[](double z,double& slope) {
                            constexpr double eps=.001; // 1 mm C1 join, no change outside [0,eps].
                            if(z<=0.) {slope=0.;return 0.;}
                            if(z>=eps) {slope=1.;return z;}
                            const double u=z/eps;slope=u*(4.-3.*u);return z*u*(2.-u);
                        };
                        const V shift=(1.-t)*revision[j];
                        V hv;
                        const double d71=map.sight71(c+(1.-t)*r,shift,normal,hv);
                        double a71,b71;
                        const double dr=pos71(-normal.dot(shift),a71);
                        const double e=pos71(sightClearance-d71+dr,b71);
                        violation+=e;
                        ray+=(t*b71)*(normal+a71*hv);
                        } else {
                        const double e=sightClearance-map.interpolate(c+(1-t)*r,normal,true);
                        if(e>0.) {violation+=e; ray+=t*normal;}
                        }
                    }
                } else for(int k=1;k<32;++k) {
                    const double t=k/32.;
                    const double err=sightClearance-(legacyFloat?map.distance(c+t*r,&normal):map.interpolate(c+t*r,normal,true));
                    if(err>violation) {violation=err; ray=(1-t)*normal;}
                }
            }
            total+=250*violation*violation;
            gc-=500*violation*ray;
            if(useTangent) {
                V g=V::Zero();
                total+=250*tangent.cost(j,c,q.col(j),g);
                gc+=250*g;
            }
            double gy=ga;
            // Terminal clearance along the direction needed to keep range.
            // Estimate signed travel from predictions, frozen for this solve.
            if(terminalClearance && sweptBody && j==n-1 && n>1) {
                const V axis(std::cos(pos(2,0)),std::sin(pos(2,0)));
                const double speed=(q.col(n-1)-q.col(0)).dot(axis)/((n-1)*dt);
                const double reference=std::max(-car.limit.x(),std::min(car.limit.x(),speed));
                const double step=dt*reference;
                // Sum squared longitudinal drift over the same probe interval.
                const double sumTimeSquared=dt*dt*n*(n+1)*(2*n+1)/6.;
                const double dv=cmd(0,n)-reference;
                total+=.5*sumTimeSquared*dv*dv;
                s.sweptInput.x()+=sumTimeSquared*dv;
                for(int k=1;k<=n;++k) {
                    const double l=k*step;
                    Pose probe=z,g;
                    probe.head<2>()+=l*f;
                    const double cost=footprint.cost(probe,f.x(),f.y(),g);
                    total+=cost/n;
                    gc+=g.head<2>()/n;
                    // gc's b*side lever arm is added below for sensor terms.
                    gy+=(g.z()+(l-b)*g.head<2>().dot(side))/n;
                }
            }
            if(!sweptBody) for(int a=-1;a<=1;++a) for(int l=-1;l<=1;++l) {
                const V off=.5*(a*car.length*f+l*car.width*side);
                const double err=bodyClearance-(legacyFloat?map.distance(c+off,&normal):map.interpolate(c+off,normal));
                if(err<=0) continue;
                total+=500*err*err;
                const V g=-1000*err*normal;
                gc+=g;
                gy+=g.dot(V(-off.y(),off.x()));
            }
            s.g<<gc,gy+b*gc.dot(side);
        }
        Pose adj=Pose::Zero();
        V carry=V::Zero();
        for(int j=n-1;j>=0;--j) {
            auto& s=cache[j];
            const V du=cmd.col(j+1)-cmd.col(j);
            const V smooth=V(.08,1.).cwiseProduct(du);
            total+=du.dot(smooth);
            adj+=s.g;
            V g=carry+s.B.transpose()*adj+2*(smooth-s.residual)+s.sweptInput;
            V prev=-2*smooth;
            const V raw=s.slope.cwiseProduct(g)+2*s.residual;
            grad[j]=raw.x(); grad[j+n]=raw.y();
            carry=s.carry.cwiseProduct(g)+prev;
            adj=(s.A.transpose()*adj+s.sweptState).eval();
        }
        return total;
    }
    double evaluateTerms(Map& map, Car car, const Eigen::Matrix2Xd& q, double dt,
                    double td, const Eigen::VectorXd& x, Eigen::VectorXd& grad,
                    Eigen::Matrix3Xd& pos, Eigen::Matrix2Xd& cmd) {
        const int n=q.cols(), sub=std::max(1,int(std::round(dt/.05)));
        const double h=dt/sub, b=car.wb/2;
        double total=0; std::fill_n(terms,11,0.);
        cache.resize(n);
        for(int j=0;j<n;++j) {
            auto& s=cache[j];
            V u(x[j],x[j+n]);
            s.sweptState.setZero();
            s.sweptInput.setZero();
            for(int k=0;k<2;++k) {
                const double prev=cmd(k,j), rate=car.limit[k+2]*dt;
                if(softControls) {
                    cmd(k,j+1)=u[k];
                    s.carry[k]=0.; s.slope[k]=1.;
                    continue;
                }
                const double clip=std::max(-car.limit[k],std::min(car.limit[k],u[k]));
                cmd(k,j+1)=std::max(prev-rate,std::min(prev+rate,clip));
                s.carry[k]=clip!=cmd(k,j+1);
                s.slope[k]=!s.carry[k] && clip==u[k];
            }
            s.residual=u-cmd.col(j+1);
            total+=s.residual.squaredNorm();
            s.A.setIdentity(); s.B.setZero();
            const double v=cmd(0,j+1), tanD=std::tan(cmd(1,j+1));
            Pose z=pos.col(j);
            double co=std::cos(z.z()),si=std::sin(z.z());
            for(int a=0;a<sub;++a) {
                const V side(-si,co);
                s.A.topRows<2>() += (h*v)*side*s.A.row(2);
                s.B.topRows<2>() += (h*v)*side*s.B.row(2);
                s.B.col(0)+=h*Pose(co,si,tanD/car.wb);
                s.B(2,1)+=h*v*(1+tanD*tanD)/car.wb;
                z+=h*v*Pose(co,si,tanD/car.wb);
                // The end of this substep is the start of the next one.
                if(sweptBody || a+1<sub) {
                    co=std::cos(z.z());
                    si=std::sin(z.z());
                }
                if(sweptBody) {
                    Pose gz;
                    double penalty=footprint.cost(z,co,si,gz);
                    terms[0]+=penalty/sub;
                    if(rect){
                        Pose dg;
                        const double d=targetGap(z,co,si,samples.col(4*j+a),dg);
                        const double e=std::max(0.,.30-d);
                        penalty+=250*e*e;
                        terms[4]+=250*e*e/sub;
                        gz-=500*e*dg;
                    }
                    if(penalty==0.) continue;
                    total+=penalty/sub;
                    s.sweptState+=s.A.transpose()*gz/sub;
                    s.sweptInput+=s.B.transpose()*gz/sub;
                }
            }
            z.z()=angle(z.z());
            pos.col(j+1)=z;
            car.set(z);
            V c(car.x(),car.y()), r=q.col(j)-c, gc=V::Zero(), normal;
            const double d=std::max(1e-6,r.norm());
            const double yaw=angle(z.z()-std::atan2(r.y(),r.x()));
            const double edge=std::max(0.,std::abs(yaw)-car.fov);
            const double near=rect?0.:std::max(0.,.5*car.length+.25+.3-d);
            const double range=d-(td-b);
            const bool cone=viewSamples.rows()>0;
            total+=1-std::cos(yaw)+.5*range*range+(cone?0.:80*edge*edge)+250*near*near;
            terms[1]+=1-std::cos(yaw); terms[2]+=.5*range*range;
            terms[3]+=80*edge*edge; terms[4]+=250*near*near;
            double ga=std::sin(yaw);
            if(!cone) {
                ga+=160*std::copysign(edge,yaw);
            }
            gc+=ga*V(-r.y(),r.x())/(d*d)-(range-500*near)*r/d;
            const V f=car.trigonometric(), side(-f.y(),f.x());
            if(cone) {
                // Signed distance to the nearer supporting half-plane of
                // the camera cone. Differentiate its active face only.
                const double sa=std::sin(car.fov), ca=std::cos(car.fov);
                const double weight=80./(worstSample?1:viewSamples.rows()/2);
                const V offset=c-vertex;
                const double radius=std::max(1e-8,offset.norm());
                double minimum=0., maxYaw=0.;
                V maxPosition=V::Zero();
                for(int i=0;i<viewSamples.rows();i+=2) {
                    const V rel=viewSamples.block<2,1>(i,j)-c;
                    const double lat=side.dot(rel), along=f.dot(rel);
                    const double signedCos=std::copysign(ca,lat);
                    double gap=sa*along-signedCos*lat;
                    V dg=signedCos*side-sa*f;
                    double dy=sa*lat+signedCos*along;
                    const V sample=viewSamples.block<2,1>(i,j)-vertex;
                    if(cornerPlane && sample.y()<0. && sample.x()>0.) {
                        const V n(-sample.y(),sample.x());
                        const double los=n.dot(offset)/radius;
                        if(los<gap) {
                            gap=los;
                            dg=n/radius-los*offset/(radius*radius);
                            dy=0.;
                        }
                    }
                    if(gap>=0.) continue;
                    if(worstSample) {
                        if(gap<minimum) {minimum=gap; maxYaw=dy; maxPosition=dg;}
                        continue;
                    }
                    total+=weight*gap*gap;
                    gc+=2*weight*gap*dg;
                    ga+=2*weight*gap*dy;
                }
                if(worstSample) {
                    total+=weight*minimum*minimum;
                    gc+=2*weight*minimum*maxPosition;
                    ga+=2*weight*minimum*maxYaw;
                }
            }
            // Accumulate clearance deficits before squaring. Keep R9's
            // worst-point policy available for the original baseline.
            double violation=0;
            V ray=V::Zero();
            if(!(cone && cornerPlane)) {
                if(cumulativeSight) {
                    for(int k=1;k<=8;++k) {
                        const double t=k/8.;
                        const double e=sightClearance-map.interpolate(c+(1-t)*r,normal,true);
                        if(e>0.) {violation+=e; ray+=t*normal;}
                    }
                } else for(int k=1;k<32;++k) {
                    const double t=k/32.;
                    const double err=sightClearance-(legacyFloat?map.distance(c+t*r,&normal):map.interpolate(c+t*r,normal,true));
                    if(err>violation) {violation=err; ray=(1-t)*normal;}
                }
            }
            terms[5]+=250*violation*violation; total+=250*violation*violation;
            gc-=500*violation*ray;
            if(useTangent) {
                V g=V::Zero();
                total+=250*tangent.cost(j,c,q.col(j),g);
                gc+=250*g;
            }
            double gy=ga;
            // Terminal clearance along the direction needed to keep range.
            // Estimate signed travel from predictions, frozen for this solve.
            if(terminalClearance && sweptBody && j==n-1 && n>1) {
                const V axis(std::cos(pos(2,0)),std::sin(pos(2,0)));
                const double speed=(q.col(n-1)-q.col(0)).dot(axis)/((n-1)*dt);
                const double reference=std::max(-car.limit.x(),std::min(car.limit.x(),speed));
                const double step=dt*reference;
                // Sum squared longitudinal drift over the same probe interval.
                const double sumTimeSquared=dt*dt*n*(n+1)*(2*n+1)/6.;
                const double dv=cmd(0,n)-reference;
                if(mask&2){ terms[6]+=.5*sumTimeSquared*dv*dv; total+=.5*sumTimeSquared*dv*dv;
                s.sweptInput.x()+=sumTimeSquared*dv; } if(mask&1)
                for(int k=1;k<=n;++k) {
                    const double l=k*step;
                    Pose probe=z,g;
                    probe.head<2>()+=l*f;
                    const double cost=footprint.cost(probe,f.x(),f.y(),g);
                    terms[7]+=cost/n; total+=cost/n;
                    gc+=g.head<2>()/n;
                    // gc's b*side lever arm is added below for sensor terms.
                    gy+=(g.z()+(l-b)*g.head<2>().dot(side))/n;
                }
            }
            if(!sweptBody) for(int a=-1;a<=1;++a) for(int l=-1;l<=1;++l) {
                const V off=.5*(a*car.length*f+l*car.width*side);
                const double err=bodyClearance-(legacyFloat?map.distance(c+off,&normal):map.interpolate(c+off,normal));
                if(err<=0) continue;
                total+=500*err*err;
                const V g=-1000*err*normal;
                gc+=g;
                gy+=g.dot(V(-off.y(),off.x()));
            }
            s.g<<gc,gy+b*gc.dot(side);
        }
        Pose adj=Pose::Zero();
        V carry=V::Zero();
        for(int j=n-1;j>=0;--j) {
            auto& s=cache[j];
            const V du=cmd.col(j+1)-cmd.col(j);
            const V smooth=V(.08,1.).cwiseProduct(du);
            terms[8]+=du.dot(smooth); total+=du.dot(smooth);
            adj+=s.g;
            V g=carry+s.B.transpose()*adj+2*(smooth-s.residual)+s.sweptInput;
            V prev=-2*smooth;
            if(softControls) for(int k=0;k<2;++k) {
                const double u=cmd(k,j+1), rate=car.limit[k+2]*dt;
                const double mag=u-std::max(-car.limit[k],std::min(car.limit[k],u));
                const double diff=du[k]-std::max(-rate,std::min(rate,du[k]));
                terms[9]+=500*mag*mag; terms[10]+=500*diff*diff; total+=500*(mag*mag+diff*diff);
                g[k]+=1000*(mag+diff);
                prev[k]-=1000*diff;
            }
            const V raw=s.slope.cwiseProduct(g)+2*s.residual;
            grad[j]=raw.x(); grad[j+n]=raw.y();
            carry=s.carry.cwiseProduct(g)+prev;
            adj=(s.A.transpose()*adj+s.sweptState).eval();
        }
        return total;
    }
};
}
