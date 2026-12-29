#include "combo.cpp"
using clk50 = std::chrono::steady_clock;
double us(clk50::time_point t){return std::chrono::duration<double,std::micro>(clk50::now()-t).count();}
extern "C" void front(const double* x,const double*q,int used,double*out,double*meta){
 VectorXd s=Map<const VectorXd>(x,5);
 Matrix2Xd y=Map<const Matrix2Xd>(q,2,7);MatrixXd a;
 planner.vis.mode=3;int goal=-1,n=0;
 auto t=clk50::now();
 meta[0]=int(planner.initialize(ref,used,s,y,a,goal,n));meta[1]=n;meta[2]=us(t);meta[3]=goal;Map<MatrixXd>(out,5,7)=a;
}
// first violation substep per constraint. Signed v permits both directions.
struct View { int far=25,angle=25,los=25;
 bool ok() const{return std::min({far,angle,los})==25;}
 void write(double*r)const{r[0]=far;r[1]=angle;r[2]=los;}
};
View test(const MatrixXd &a){
 Vector3d z=a.col(0).head<3>();View y;
 for(int i=1;i<=24;i++){
  auto u=a.col((i+3)/4).tail<2>();
  z+=.05*u.x()*Vector3d(cos(z.z()),sin(z.z()),tan(u.y())/.65);
  Vector2d e(cos(z.z()),sin(z.z())),c=z.head<2>()+.325*e,q=m.objective.samples.col(i-1),r=q-c;
  if(y.far==25&&r.squaredNorm()>=25)y.far=i;
  if(y.angle==25&&e.dot(r)<=cos(58.75*M_PI/180.)*r.norm())y.angle=i;
  if(y.los==25&&!grid.visible(c,q))y.los=i;
 }
 return y;
}
void block(MatrixXd &p,int from,int to,int key){
 for(int k=from;k<=to;k++){
  double v=p(3,k-1)+.6*(key/3-1),d=p(4,k-1)+(M_PI/20)*(key%3-1);
  p(3,k)=std::max(-1.5,std::min(1.5,v));
  p(4,k)=std::max(-33*M_PI/180.,std::min(33*M_PI/180.,d));
 }
}
// Constant curvature, discrete inverse timing, 0.06 m and 0.3 m/s levels.
// V[k][s][v] = smallest cumulative distance deviation on a feasible suffix.
int invert(MatrixXd &a,int side,bool view){
 const double d=std::max(-33*M_PI/180.,std::min(33*M_PI/180.,a(4,0)+side*M_PI/20)),k=tan(d)/.65,theta=a(2,0);
 Vector3d z[61],g; Vector2d e[61],c[61];bool free[61];
 for(int i=0;i<=60;i++){
  double s=.06*(i-30),h=.5*s*k,f=std::abs(h)<1e-10?s:s*sin(h)/h;
  z[i]=a.col(0).head<3>()+Vector3d(f*cos(theta+h),f*sin(theta+h),2*h);
  e[i]=Vector2d(cos(z[i].z()),sin(z[i].z()));c[i]=z[i].head<2>()+.325*e[i];
  free[i]=!grid.boxBlocked(c[i],e[i],.5,.4,.5*grid.scale());
 }
 constexpr double inf=1e10;
 double V[2][61][11]={}; int next[6][61][11],mask=0;
 for(int t=5;t>=0;t--){
  double cost[61];
  for(int i=30-5*(t+1);i<=30+5*(t+1);i++){
   Vector2d q=m.objective.samples.col(4*t+3),r=q-c[i];double len=r.norm();
   bool ok=free[i]&&ia::PaperObjective::targetGap(z[i],e[i].x(),e[i].y(),q,g)>0;
   if(view)ok=ok && len<5 && e[i].dot(r)>cos(58.75*M_PI/180.)*len && grid.visible(c[i],q);
   cost[i]=ok?(len-2.175)*(len-2.175):inf;
  }
  for(int i=30-5*t;i<=30+5*t;i++)for(int last=-5;last<=5;last++){
   if(!t&&last)continue;
   double &v=V[t%2][i][last+5];v=inf;
   for(int j=t?std::max(-5,last-2):-5;j<=(t?std::min(5,last+2):5);j++){
    if(!t&&fabs(.3*j-a(3,0))>.6000000001)continue;
    double val=cost[i+j]+V[1-t%2][i+j][j+5];
    if(!t&&val<inf)mask|=1<<(j+5);
    if(val<v){v=val;next[t][i][last+5]=j;}
   }
  }
 }
 if(!mask)return 0;
 int i=30,last=0;
 for(int t=0;t<6;t++){last=next[t][i][last+5];i+=last;a(3,t+1)=.3*last;a(4,t+1)=d;}
 return mask;
}

int arm69=0,count69=0,failed69=0,age69=0;
double yaw69=0,prep_us=0;
Vector2d delta69[6],corner[5];
int signC[5];
double riskLog[5],peakRisk[5];
Eigen::Matrix<double,2,7> past69[2];
extern "C" void setup69(int mode){arm69=mode;age69=0;}
extern "C" void record69(double *out){
 out[0]=count69;out[1]=failed69;out[2]=age69;
 for(int j=0;j<6;j++)out[j+3]=delta69[j].norm();
 out[9]=prep_us;
 for(int j=0;j<5;++j){
  double* p=out+10+5*j;
  p[0]=signC[j];p[1]=corner[j].x();p[2]=corner[j].y();p[3]=riskLog[j];p[4]=peakRisk[j];
 }
}
inline Vector2d perpC(Vector2d v){return {-v.y(),v.x()};}
void prepare69(const Matrix2Xd& q,const MatrixXd& best){
 auto start=clk50::now();
 count69=failed69=0;
 const Vector2d n(-sin(yaw69),cos(yaw69));
 for(int j=0;j<6;j++){
   delta69[j].setZero();
   if(arm69>=2 && age69>=2 && j<5)
      delta69[j]=n*n.dot(q.col(j+1)-past69[age69%2].col(j+2));
 }
 past69[age69%2]=q;
 ++age69;
 Vector3d z=best.col(0).head<3>();
 Vector2d center=z.head<2>()+.325*Vector2d(cos(z.z()),sin(z.z()));
 static std::vector<Vector2d> pts,vertices;
 vertices.clear();
 if(arm69 && age69>=3){
  grid.localBoundary(center,5.5,pts,80);
  for(auto &p:pts)if((p-center).squaredNorm()<=30.25)
    for(double x:{.025,-.025})for(double y:{.025,-.025})vertices.emplace_back(p.x()+x,p.y()+y);
 }
 for(int j=0;j<5;++j){
  signC[j]=0;corner[j].setZero();riskLog[j]=peakRisk[j]=0.;
  auto u=best.col(j+1).tail<2>();
  for(int i=0;i<4;i++)z+=.05*u.x()*Vector3d(cos(z.z()),sin(z.z()),tan(u.y())/.65);
  Vector2d c=z.head<2>()+.325*Vector2d(cos(z.z()),sin(z.z())),r=q.col(j+1)-c;
  double side=perpC(r).dot(delta69[j]);
  if(side==0.)continue;
  int s=side>0?1:-1;
  Vector2d normal=s*perpC(r);
  double D=r.squaredNorm(),min2=1e30;
  for(auto &w:vertices){
   Vector2d p=w-c;
   double a=p.dot(normal),b=p.dot(r),rad=p.squaredNorm();
   if(a>=0. && b>0. && b<D && rad>.0025 && a*a<min2*rad){
    min2=a*a/rad;corner[j]=w;signC[j]=s;
   }
  }
 }
 prep_us=us(start);
}
struct AffC{double a,b;Vector2d n;};
static double pieceC(double a,double b,double L,double H,double& da,double& db){
 constexpr double h=.05;
 da=db=0.;
 if(std::max(a+b*L,a+b*H)<=0)return 0.;
 if(std::min(a+b*L,a+b*H)>=h)return exp(-L)-exp(-H);
 double sat=0;
 if(b>0.){
   L=std::max(L,-a/b);double cut=(h-a)/b;
   if(cut<H){sat=exp(-cut)-exp(-H);H=cut;}
 }else if(b<0.){
   H=std::min(H,-a/b);double cut=(h-a)/b;
   if(cut>L){sat=exp(-L)-exp(-cut);L=cut;}
 }
 double d=H-L;if(d<=0.)return sat;
 double m[4]={};
 if(d<.5){
  double term=1.;
  for(int k=0;k<=12;++k){
   for(int i=0;i<4;++i)m[i]+=term/(i+k+1);
   term*=-d/(k+1);
  }
 }else{
  double ed=exp(-d);m[0]=(1.-ed)/d;
  for(int i=1;i<4;++i)m[i]=(i*m[i-1]-ed)/d;
 }
 double p=(a+b*L)/h,v=b*d/h,Z=d*exp(-L),g=p*(1-p),w=(1-2*p)*v;
 da=6*Z/h*(g*m[0]+w*m[1]-v*v*m[2]);
 db=L*da+6*Z*d/h*(g*m[1]+w*m[2]-v*v*m[3]);
 return sat+Z*((3-2*p)*p*p*m[0]+6*g*v*m[1]+3*w*v*m[2]-2*v*v*v*m[3]);
}
double addRisk(int j,const Vector2d& c,const Vector2d& r,const Vector2d& f,Vector2d& gc,double& ga){
 constexpr double alpha=58.75*M_PI/180.,weight=5.625;
 const Vector2d v=corner[j]-c,dq=delta69[j];
 double R=std::max(.05,v.norm());
 AffC a[3];int N=signC[j]?3:2;
 a[0].n=-sin(alpha)*f+cos(alpha)*perpC(f);
 a[1].n=-sin(alpha)*f-cos(alpha)*perpC(f);
 a[2].n=signC[j]*perpC(v)/R;
 for(int i=0;i<N;++i){a[i].a=a[i].n.dot(r);a[i].b=a[i].n.dot(dq);}
 double total=0.;
 for(int i=0;i<N;++i){
   double L=0.,H=80.;
   for(int k=0;k<N;++k){
    if(k==i || (arm69==3 && (k==2 || i==2)))continue;
    double d=a[i].b-a[k].b,g=a[k].a-a[i].a;
    if(d>1e-12)L=std::max(L,g/d);
    else if(d< -1e-12)H=std::min(H,g/d);
    else if(g>1e-12 || (std::abs(g)<=1e-12 && k<i)){H=0;break;}
   }
   if(H<=L)continue;
   double da,db;total+=pieceC(a[i].a,a[i].b,L,H,da,db);
   const Vector2d n=a[i].n,t=weight*(da*r+db*dq);
   gc-=weight*da*n;
   if(i<2)ga+=perpC(n).dot(t);
   else{
    gc+=signC[j]*perpC(t)/R;
    if(R>.05)gc+=(n.dot(t)/(R*R))*v;
   }
 }
 riskLog[j]=total;peakRisk[j]=std::max(peakRisk[j],total);
 return total*weight;
}
extern "C" void checkcorner(int mode,double*x,double*out){
 arm69=mode;signC[0]=int(x[9]);corner[0]=Vector2d(x[3],x[4]);delta69[0]=Vector2d(x[5],x[6]);
 Vector2d c(x[0],x[1]),f(cos(x[2]),sin(x[2])),r=Vector2d(x[7],x[8])-c,g=Vector2d::Zero();
 double y=0;out[0]=addRisk(0,c,r,f,g,y);out[1]=g.x();out[2]=g.y();out[3]=y;
}

extern "C" void calc(const double*q0,const double*ini,int n,int method,double*paths,double*r){
 Matrix2Xd q=Map<const Matrix2Xd>(q0,2,7);
 MatrixXd a=Map<const MatrixXd>(ini,5,7),best=a,obs=a;
 auto t=clk50::now();
 m.objective.footprint.prepare(grid,a.col(0).head<2>(),.2);
 double bj=1e30,oj=1e30;int bi=0,oi=-1,have=0,any=0,valid=0,mask=0,smask=0;
 int possible[9]={};
 auto evaluate=[&](MatrixXd &p,int key){
  if(!safe(p))return;
  auto h=test(p); double terms[12];decompose(q0,p.data(),terms);
  if(key>=2){
    valid++;int k=(key-2)/9;smask|=1<<k;
    if(h.ok()){mask|=1<<k;possible[k]++;any++;}
  }
  if(terms[0]<bj-1e-9){bj=terms[0];bi=key;best=p;}
  if(h.ok() && terms[0]<oj-1e-9){oj=terms[0];oi=key;obs=p;}
 };
 if(method){evaluate(a,0);
  if(n>0&&n<6){
   MatrixXd h=a;for(int k=n+1;k<=6;k++)h.col(k).tail<2>()=h.col(n).tail<2>();
   evaluate(h,1);
  }
 }
 r[0]=bi;
 if(method>=4){
  if(method!=4)for(int i=0;i<3;i++){
   MatrixXd g=a;
   int viable=invert(g,i-1,method==6);
   possible[3+i]=viable;
   if(viable)evaluate(g,2+i*9);
  }
 }else if(method>=2){
  MatrixXd g=a;
  for(int i=0;i<9;i++){
   block(g,1,3,i);
   for(int j=0;j<9;j++){block(g,4,6,j);evaluate(g,2+i*9+j);}
  }
 }
 r[1]=bi;
 if((method==3||method>=4)&&oi>=0){bi=oi;best=obs;}
 r[2]=bi;r[3]=valid;r[4]=any;r[5]=smask;r[6]=mask;
 r[7]=us(t);t=clk50::now();
 prepare69(q,best);m.set(best,q.rightCols(6));MatrixXd sol=m.ctrl();
 r[8]=us(t);r[9]=m.iters;
 ia::Car at(car);at.set(a.col(0).head<3>());
 r[10]=!ia::Footprint::stoppingClear(grid,at,sol.col(1).tail<2>(),.2,.1);
 r[11]=gap24(sol);r[12]=safe(sol);r[13]=safe(best);
 test(best).write(r+14);test(sol).write(r+17);r[20]=m.costs.sum();
 Map<MatrixXd>(paths,5,7)=best;Map<MatrixXd>(paths+35,5,7)=sol;
 for(int k=0;k<9;k++)r[21+k]=possible[k];
}
// Freeze an actual prefix, report how many of nine continuations pass, no extra MPC.
extern "C" void probe(const double*path,double*r){
 MatrixXd g=Map<const MatrixXd>(path,5,7);
 test(g).write(r);
 for(int n=0;n<2;n++){
  int cnt[5]={};int keep=n?3:1;
  for(int i=0;i<9;i++){
   g=Map<const MatrixXd>(path,5,7);block(g,keep+1,6,i);
   if(!safe(g))continue;
   auto h=test(g);cnt[0]++;cnt[1]+=h.ok();cnt[2]+=h.far==25;cnt[3]+=h.angle==25;cnt[4]+=h.los==25;
  }
  for(int i=0;i<5;i++)r[3+5*n+i]=cnt[i];
 }
}
