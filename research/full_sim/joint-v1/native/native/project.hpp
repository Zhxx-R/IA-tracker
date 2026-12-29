#pragma once
#include <algorithm>
#include <cmath>
#include <cassert>
// Euclidean projection on a six-command chain. The optimal prefix cost
// conditional on endpoint x has a piecewise affine derivative. Its minimum
// on [x-r,x+r] is obtained by clipping the previous prefix minimizer.
struct Chain {
    struct Segment { double l,h,a,b; };
    Segment seg[12]; int n=0; double opt=0;
    void add(double l,double h,double a,double b){
        if(h<=l) return;
        assert(n<12); seg[n++]={l,h,a,b};
        // Derivative is monotone, with possible jumps at reachable bounds.
    }
    void finish(){
        opt=seg[0].l;
        for(int i=0;i<n;i++){
            auto s=seg[i];
            if(s.a*s.l+s.b>=0){opt=s.l;return;}
            if(s.a*s.h+s.b>=0){opt=-s.b/s.a;return;}
            opt=s.h;
        }
    }
};
inline double clip(double x,double l,double h){return std::max(l,std::min(x,h));}
inline void project6(const double* y,double start,double bound,double rate,double* z){
    Chain f;
    f.add(std::max(-bound,start-rate),std::min(bound,start+rate),1,-y[0]);
    f.finish();double m[6]={f.opt};
    for(int k=1;k<6;k++){
        Chain g;
        for(int i=0;i<f.n;i++){
            auto s=f.seg[i];
            g.add(std::max(-bound,s.l-rate),std::min(f.opt,s.h)-rate,s.a+1,s.b+s.a*rate-y[k]);
        }
        g.add(std::max(-bound,f.opt-rate),std::min(bound,f.opt+rate),1,-y[k]);
        for(int i=0;i<f.n;i++){
            auto s=f.seg[i];
            g.add(std::max(f.opt,s.l)+rate,std::min(bound,s.h+rate),s.a+1,s.b-s.a*rate-y[k]);
        }
        g.finish();m[k]=g.opt;f=g;
    }
    z[5]=m[5];
    for(int k=4;k>=0;k--) z[k]=clip(m[k],z[k+1]-rate,z[k+1]+rate);
}
