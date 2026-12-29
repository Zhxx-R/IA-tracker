#include <chrono>
#include "tracking/astar.hpp"
#include "tracking/mpc.hpp"

using namespace Eigen;
static ia::Model car{.8,1.,.65,90.,1.5,3.,33.,45.};
static ia::Map grid;
static ia::HybridAStar planner(&grid,car,{32,3,.2,1.,2.5});
static ia::HybridAStar::Reference ref;
static ia::Parameters settings(){
 ia::Parameters p{};p.n=6;p.kappa=4;p.dt=.2;p.td=2.5;p.i=100;p.mem=8;p.steps=1e20;p.eps=1e-6;p.past=3;p.delta=1e-6;p.epsilon=1e-5;p.wolfe=.9;p.armijo=.0001;return p;
}
static ia::Parameters params=settings();
static ia::ModelPredictiveControl m(&grid,car,params);
extern "C" void change(const double *meta,const int8_t *cells){
 cv::setNumThreads(1);grid.separateSight=true;grid.update(cells,meta[0],meta[1],meta[2],meta[3],meta[4]);
 planner.budget=500; planner.constrained=true; planner.futureFirst=true;
 m.paper=true;m.objective.terminalClearance=m.objective.mask!=0;
 m.objective.sweptBody=m.objective.softControls=m.objective.cumulativeSight=true;
 m.objective.footprint.configure(ia::Car(car),(m.objective.mask&1)?2.4:1.2);
}
#include "solver.hpp"
static int variant=0;
extern "C" void mode(int arm){
    variant=arm; m.objective.rect=(arm==3 || arm==4 || arm>=6);m.objective.mapped=arm==1 || arm==7;
}
extern "C" void samples(const double* in){
    m.objective.samples=Map<const Matrix<double,2,24>>(in);
}
extern "C" void solve(int arm,int used,const double*z,const double*q0,double* seed,double* sol,double* stats,double* before){
 std::fill_n(stats,22,0.);
 VectorXd s=Map<const VectorXd>(z,5);
 Matrix2Xd q=Map<const Matrix2Xd>(q0,2,7);
 MatrixXd initial;int goal=-1,steps=-1,src=-1;
 using clk=std::chrono::steady_clock;
 auto start=clk::now();
 if(arm<0)initial=Map<MatrixXd>(seed,5,7);
 else{
  planner.vis.mode=arm;
  src=int(planner.initialize(ref,used,s,q,initial,goal,steps));
  Map<MatrixXd>(seed,5,7)=initial;
 }
 auto t0=clk::now();
 m.objective.footprint.prepare(grid,s.head<2>(),.2);
 m.set(initial,q.rightCols(6));
 MatrixXd raw,path;
 if(variant<2 || variant>=6){
    path=m.ctrl();
    raw=path;
    raw.row(3).tail(6)=m.rawControls.head(6).transpose();
    raw.row(4).tail(6)=m.rawControls.tail(6).transpose();
    stats[4]=m.costs.sum();
    stats[15]=m.iters;
 }else path=optimize(variant,initial,q.rightCols(6),stats,raw);
 auto end=clk::now();
 stats[9]=std::chrono::duration<double,std::milli>(end-t0).count();
 stats[16]=std::chrono::duration<double,std::milli>(t0-start).count();
 Map<MatrixXd>(sol,5,7)=path;
 Map<MatrixXd>(before,5,7)=raw;
 stats[0]=src;stats[1]=steps;stats[2]=goal;stats[3]=m.iters;
 ia::Car at(car);at.set(s.head<3>());
 stats[5]=!ia::Footprint::stoppingClear(grid,at,path.col(1).tail<2>(),.2,.1);
 stats[6]=!ia::Footprint::clear(grid,at,path,.2);
 stats[17]=gap24(path);stats[18]=gap24(raw);stats[19]=gap24(initial);
 stats[20]=safe(initial);
 stats[21]=safe(path);
}
extern "C" void decompose(const double* q0,double* path,double* stats){
 MatrixXd a=Map<MatrixXd>(path,5,7);
 Matrix2Xd q=Map<const Matrix2Xd>(q0,2,7);
 VectorXd x(12),grad(12);
 Matrix3Xd pos=a.topRows(3);Matrix2Xd cmd=a.bottomRows(2);
 x.head(6)=cmd.row(0).tail(6).transpose();x.tail(6)=cmd.row(1).tail(6).transpose();
 ia::Car at(car);at.set(pos.col(0));
 stats[0]=m.objective.evaluateTerms(grid,at,q.rightCols(6),.2,2.5,x,grad,pos,cmd);
 std::copy_n(m.objective.terms,11,stats+1);
 Map<MatrixXd> res(path,5,7);res.topRows(3)=pos;
}
extern "C" void gradient(double* q0,double* path,double* val){
 MatrixXd a=Map<MatrixXd>(path,5,7);
 Matrix2Xd q=Map<Matrix2Xd>(q0,2,7);
 Matrix3Xd p=a.topRows(3);Matrix2Xd cmd=a.bottomRows(2);
 VectorXd u(12),g(12);
 u<<cmd.row(0).tail(6).transpose(),cmd.row(1).tail(6).transpose();
 val[0]=m.objective.evaluateTerms(grid,m.robot,q.rightCols(6),.2,2.5,u,g,p,cmd);
 Map<VectorXd>(val+1,12)=g;
}
