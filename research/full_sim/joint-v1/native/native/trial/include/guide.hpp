#pragma once
#include "front_edge.hpp"
#include "tracking/car.hpp"
#include <tuple>
namespace ia {
// Offline switches only. One common planner, independent A* references.
struct Guide : FrontEdge {
    using V=Eigen::Vector2d;
    enum Mode {F1,G3,Sync,Tail,Unified,Local,Lite,Path};
    int mode=F1,k=6;
    static constexpr double margin=.15;
    struct Ray {bool risk=false;V n=V::Zero();};
    Ray rays[7];
    Eigen::Matrix<double,2,7> forecast;
    bool sync()const{return mode>=Sync;}
    bool geometry()const{return mode>=Tail;}
    bool unified()const{return mode>=Unified;}
    bool active()const{return mode!=F1 && (rays[k].risk || (unified() && mode!=Local));}
    struct Counters {
        int risk=0,missing=0,root=0,backup=0,scaled=0,cross=0,attempts=0,guided=0,
            candidates=0,invalid=0,empty=0,wide=0,visibleRisk=0,crossNormal=0;
        double bestMargin=-1,bestAngle=-1,start=0;
    } log;
    double gap(const Map& map,const V& c,const V& q) const {
        const double length=(c-q).norm();
        const int n=std::max(1,int(std::ceil(length/map.scale())));
        V grad; double value=1e6;
        for(int i=0;i<=n;++i) {
            if(geometry() && i<n && length*i<.25*n)continue;
            value=std::min(value,map.interpolate(q+(double(i)/n)*(c-q),grad,true));
        }
        return value-std::sqrt(.5)*map.scale();
    }
    void prepare(const Map& map,const V& c,const Eigen::Matrix2Xd& q) {
        log={}; k=6;
        if(mode==F1) return;
        if(mode==Path)forecast=q;
        const double half=std::sqrt(.5)*map.scale();
        bool loaded=false;
        for(int j=1;j<=6;++j) {
            auto& ray=rays[j];ray={};
            const V point=q.col(j);
            const double m=gap(map,c,point);
            if(j==6)log.start=m;
            const bool clear=map.visible(c,point);
            ray.risk=m<margin || !clear;
            if(!ray.risk)continue;
            ++log.risk; log.visibleRisk+=clear;
            const bool cross=!map.visible(q.col(j-1),point);
            log.cross+=cross;
            if(map.occupied(map.index(point.x(),point.y()))) {++log.invalid;++log.missing;continue;}
            if(!loaded) {
                map.localBoundary(c,(q.colwise()-c).colwise().norm().maxCoeff()+margin+half,points,80);
                loaded=true;
            }
            double r=margin+half;
            if(!geometry())for(const auto& p:points) r=std::min(r,.99*(p-point).norm());
            if(r<margin+half)++log.scaled;
            ray.n=edge(c,point,r,geometry(),log.scaled);
            if(ray.n.isZero(0.)){++log.empty;++log.missing;}
            else if(cross)++log.crossNormal;
        }
    }
    double rank(const Eigen::VectorXd& z,const V& q,double cost,double original) const {
        const V& n=rays[k].n;
        if(mode==F1 || n.isZero(0.))return original;
        const V axis(std::cos(z[2]),std::sin(z[2]));
        const V d=q-z.head<2>()-.325*axis;
        const double beta=std::abs(angle(std::atan2(d.y(),d.x())-z[2]));
        return cost+3.*std::max(0.,n.dot(d))+2.175*std::max(0.,beta-PI/4)
            +(mode==Lite?0.:std::max(0.,std::abs(d.norm()-2.175)-1.));
    }
    bool lost(const Map& map,const Car& at,int j)const {
        const V c(at.x(),at.y()),d=forecast.col(j)-c;
        return d.norm()>5. || std::abs(angle(at.yaw()-std::atan2(d.y(),d.x())))>=58.75*deg2rad
               || !map.visible(c,forecast.col(j));
    }
    struct Score {
        double m,beta,g,loss;
        bool moved;
        bool better(const Score& other,bool useLoss)const {
            if(useLoss){
                if(std::abs(loss-other.loss)>1.e-10)return loss<other.loss;
                return std::tie(beta,g)<std::tie(other.beta,other.g);
            }
            return std::make_tuple(m,moved,-beta,-g)>std::make_tuple(other.m,other.moved,-other.beta,-other.g);
        }
    };
    int candidate(const Map& map,const Car& at,const V& q,double cost,bool moved,Score& score) const {
        const V c(at.x(),at.y()),d=q-c;
        if(geometry()?std::abs(d.norm()-2.175)>=1.:std::abs((q-at.state().head<2>()).norm()-2.5)>=1.)return 0;
        const double beta=std::abs(angle(at.yaw()-std::atan2(d.y(),d.x())));
        if(beta>=58.75*deg2rad || !map.visible(c,q))return 0;
        const double m=gap(map,c,q);
        score={std::min(m,margin),beta,cost,0.,moved};
        if(!unified())return m>=margin && beta<PI/8 ? 2 : 1;
        const double occ=std::max(0.,1.-m/margin);
        const double fov=std::max(0.,beta-PI/4)/(13.75*deg2rad);
        score.loss=occ*occ+fov*fov;
        return score.loss==0. ? 2 : 1;
    }
};
}
