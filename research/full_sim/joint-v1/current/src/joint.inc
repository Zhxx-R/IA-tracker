using namespace Eigen;
using clk50 = std::chrono::steady_clock;
double us(clk50::time_point t){return std::chrono::duration<double,std::micro>(clk50::now()-t).count();}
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
void prepare69(ia::Map& grid,const Matrix2Xd& q,const MatrixXd& best){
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
