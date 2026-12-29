#include "project.hpp"
using U=Matrix<double,12,1>;
extern "C" void projection(const double* a,const double* prev,double* z){
    project6(a,prev[0],1.5,.6,z);
    project6(a+6,prev[1],33*M_PI/180,M_PI/20,z+6);
}
static U project(const U& v,const Vector2d& prev){
    U z;projection(v.data(),prev.data(),z.data());return z;
}
static double gap24(const MatrixXd& p){
    Vector3d z=p.col(0).head<3>(),dg;
    double gap=1.e9;
    for(int k=0;k<24;k++){
        auto u=p.col(k/4+1).tail<2>();
        z+=.05*u.x()*Vector3d(cos(z.z()),sin(z.z()),tan(u.y())/.65);
        gap=std::min(gap,ia::PaperObjective::targetGap(z,cos(z.z()),sin(z.z()),m.objective.samples.col(k),dg));
    }
    return gap;
}
static bool safe(const MatrixXd& p){
    ia::Car at(car);at.set(p.col(0).head<3>());
    return gap24(p)>0 && ia::Footprint::clear(grid,at,p,.2)
                      && ia::Footprint::stoppingClear(grid,at,p.col(1).tail<2>(),.2,.1);
}
// Projected L-BFGS proposal, optional spectral projected gradient (arm 5).
// Same 100 accepted-step limit, memory 8, three-step cost test as R40.
static MatrixXd optimize(int arm,const MatrixXd& seed,const Matrix2Xd& q,double* st,MatrixXd& before){
    const Vector2d prev=seed.col(0).tail<2>();
    Matrix3Xd pos=seed.topRows(3);
    Matrix2Xd cmd=seed.bottomRows(2);
    U x;
    x<<cmd.row(0).tail(6).transpose(),cmd.row(1).tail(6).transpose();
    x=project(x,prev);
    auto eval=[&](const U& point,U& grad){
        VectorXd g(12);
        st[10]++;
        double f=m.objective.evaluateTerms(grid,m.robot,q,.2,2.5,point,g,pos,cmd);
        grad=g;return f;
    };
    U g,ss[8],yy[8],xs[101];double rho[8],alpha[8],cost[101];
    int it=0,mem=0;
    double scale=1.;
    cost[0]=eval(x,g);xs[0]=x;
    while(it<100){
        U pg=project(x-g,prev)-x;
        if(pg.lpNorm<Infinity>()<1.e-5){st[11]=1;break;}
        U dir=-g;
        for(int j=0;j<mem;j++){alpha[j]=rho[j]*ss[j].dot(dir);dir-=alpha[j]*yy[j];}
        dir*=scale;
        for(int j=mem-1;j>=0;j--)dir+=(alpha[j]-rho[j]*yy[j].dot(dir))*ss[j];
        U d=project(x+dir,prev)-x;
        if(g.dot(d)>=0){st[12]++;d=pg;}
        double a=1.,slope=g.dot(d),next=0;
        U z,h;
        int bt=0;
        for(;bt<25;bt++,a*=.5){
            z=x+a*d; next=eval(z,h);
            if(next<=cost[it]+1e-4*a*slope && std::isfinite(next))break;
        }
        if(bt==25){st[11]=2;break;}
        U s=z-x,y=h-g;
        double sy=s.dot(y);
        if(sy>1.e-6*s.squaredNorm()*g.norm() && sy>0){
            scale=clip(arm==5?s.squaredNorm()/sy:sy/y.squaredNorm(),1e-10,1e5);
            if(arm!=5){
                mem=std::min(8,mem+1);
                for(int j=mem-1;j>0;j--){ss[j]=ss[j-1];yy[j]=yy[j-1];rho[j]=rho[j-1];}
                ss[0]=s;yy[0]=y;rho[0]=1./sy;
            }
        }
        x=z;g=h;it++;cost[it]=next;xs[it]=x;
        if(it>=3 && (cost[it-3]-next)/std::max(1.,std::abs(next))<1e-6){st[11]=3;break;}
    }
    st[13]=(project(x-g,prev)-x).lpNorm<Infinity>();
    m.iters=it;
    auto unpack=[&](int i){
        MatrixXd p=seed;
        p.row(3).tail(6)=xs[i].head(6).transpose();
        p.row(4).tail(6)=xs[i].tail(6).transpose();
        return p;
    };
    // Monotone Armijo: the last safe accepted iterate is the cheapest one.
    int pick=it;
    if(arm==4){
        while(pick>=0 && !safe(unpack(pick)))--pick;
        if(pick<0){st[14]=1;pick=it;} // explicit unresolved cases, B3 output for evaluation
    }
    st[15]=pick; st[7]=cost[it];st[4]=cost[pick];
    before=unpack(it);
    eval(xs[pick],g);
    MatrixXd p=unpack(pick);p.topRows(3)=pos;
    return p;
}
