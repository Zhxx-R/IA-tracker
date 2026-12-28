// Diagnostic executable only. Link the frozen MPC and map objects. No ROS processes.
#include "tracking/mpc.hpp"
#include "utils/bezier.hpp"
#include <fstream>
#include <chrono>
#include <thread>
#include <iostream>
#include <iomanip>
#include <time.h>
#include <vector>
#include <cstring>
extern "C" double us();
double now(clockid_t id) {
 timespec t;clock_gettime(id,&t);return t.tv_sec+1.e-9*t.tv_nsec;
}
struct Frame{double seed[35],q[14],bezier[10],old[14],yaw,ok,opt[35],iters;};
static_assert(sizeof(Frame)==111*8,"record layout");
int main(int argc,char**argv){
 if(argc!=5)return 1;
 int n=std::stoi(argv[3]),stride=std::stoi(argv[4]);
 std::vector<int8_t> field(n*n);
 if(!std::ifstream(argv[2],std::ios::binary).read((char*)field.data(),field.size()))return 2;
 std::ifstream stream(argv[1],std::ios::binary);Frame f;std::vector<Frame> frames;
 while(stream.read((char*)&f,sizeof(f)))frames.push_back(f);
 if(frames.size()!=1866)return 3;
 cv::setNumThreads(1);
 ia::Map map;map.separateSight=true;map.update(field.data(),n,n,.05,-n*.025,-n*.025);
 ia::Model model{.8,1.,.65,90.,1.5,3.,33.,45.};
 ia::Parameters parms{6,4,.2,2.5,{1e5,.3,500.,50.,10.},3,8,100,1e-6,1e20,1e-6,1e-5,.9,.0001};
 ia::ModelPredictiveControl mpc(&map,model,parms);
 auto& obj=mpc.objective;
 mpc.paper=obj.sweptBody=obj.terminalClearance=obj.softControls=obj.cumulativeSight=obj.rect=obj.mapped=true;
 obj.footprint.configure(mpc.robot,2*mpc.n*mpc.dt);
 ia::Bezier bez(4,600000000*1.e-9);
 std::cout<<std::setprecision(10)<<"frame,width,mode,wallUS,cpuUS,probeUS,iters,expected,maxDiff\n";
 for(size_t i=0;i<frames.size();i+=stride){
  auto& x=frames[i];
  Eigen::MatrixXd initial=Eigen::Map<Eigen::Matrix<double,5,7>>(x.seed);
  Eigen::Matrix2Xd q=Eigen::Map<Eigen::Matrix<double,2,7>>(x.q);
  bez.control=Eigen::Map<Eigen::Matrix<double,2,5>>(x.bezier);
  auto solve=[&](){
   obj.footprint.prepare(map,initial.col(0).head<2>(),obj.bodyClearance);
   for(int k=0;k<24;++k)obj.samples.col(k)=bez.pos(.05*(k+1));
   for(auto& a:obj.revision)a.setZero();
   mpc.set(initial,q.rightCols(6));return mpc.ctrl();
  };
  for(int j=0;j<(stride==1?1:2);j++){
   const bool hot=stride==1 || ((i/stride+j)%2);
   if(stride!=1) {
    std::this_thread::sleep_for(std::chrono::milliseconds(85));
    // Wake this core with unrelated arithmetic, outside the timed section.
    if(hot){double till=now(CLOCK_MONOTONIC)+.015;while(now(CLOCK_MONOTONIC)<till)us();}
   }
   double wall=now(CLOCK_MONOTONIC),cpu=now(CLOCK_THREAD_CPUTIME_ID);
   Eigen::MatrixXd out=solve();
   cpu=1.e6*(now(CLOCK_THREAD_CPUTIME_ID)-cpu);wall=1.e6*(now(CLOCK_MONOTONIC)-wall);
   double rate=us();
   double err=(out-Eigen::Map<Eigen::Matrix<double,5,7>>(x.opt)).cwiseAbs().maxCoeff();
   std::cout<<i<<','<<n<<','<<(stride==1?"batch":hot?"warm":"idle")<<','<<wall<<','<<cpu<<','<<rate<<','<<mpc.iters<<','<<x.iters<<','<<err<<'\n';
  }
 }
}
