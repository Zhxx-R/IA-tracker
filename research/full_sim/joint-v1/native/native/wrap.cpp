#include "arc.cpp"
#include "predictor.hpp"
static ia::Bezier bz(4,.6);
static ia::Predictor pre(&bz,10);
extern "C" void pred(int valid,double* q,double* out){
 if(!valid){age69=0;pre.reset();return;}
 yaw69=q[2];pre.useDense=false;pre.enqueue(q[0],q[1]);pre.predict(q[2]);
 for(int i=0;i<=24;i++){auto y=bz.pos(.05*i);out[2*i]=y.x();out[2*i+1]=y.y();}
 out[0]=q[0];out[1]=q[1];
}
extern "C" void nav(double*x,double*out){
 Vector3d target;target.head<2>()=bz.pos(bz.duration());auto de=bz.derivative(bz.duration());target.z()=atan2(de.y(),de.x());
 VectorXd s=Map<VectorXd>(x,5);
 m.set(planner.navigate(target,s,2.4)); Map<MatrixXd>(out,5,7)=m.ctrl(target);
}
extern "C" void guard53(double*x,double*u,double*out){
 ia::Car at(car);at.set(Map<Vector3d>(x));
 out[0]=!ia::Footprint::stoppingClear(grid,at,Map<Vector2d>(u),.2,.1);
}
