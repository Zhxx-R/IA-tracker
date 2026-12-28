            // Uniform tensor cubic B-spline with replicated edge coefficients.
            // Returns D and its gradient, and H times the target-side displacement.
            double sight71(const Eigen::Vector2d& p, const Eigen::Vector2d& shift,
                           Eigen::Vector2d& g, Eigen::Vector2d& hv) const {
                const double inv=1./double(scale());
                const double x=(p.x()-offset.x)*inv, y=(p.y()-offset.y)*inv;
                const int i=int(std::floor(x)), j=int(std::floor(y));
                const auto basis=[](double t,double *w,double *d,double *dd) {
                    const double u=1.-t;
                    w[0]=u*u*u/6.; w[3]=t*t*t/6.;
                    w[1]=2./3.-t*t+3.*w[3]; w[2]=2./3.-u*u+3.*w[0];
                    d[0]=-.5*u*u; d[3]=.5*t*t;
                    d[1]=-2.*t+3.*d[3]; d[2]=2.*u+3.*d[0];
                    dd[0]=u; dd[1]=3.*t-2.; dd[2]=1.-3.*t; dd[3]=t;
                };
                double a[4],b[4],c[4],r[4],s[4],t[4];
                basis(x-i,a,b,c);basis(y-j,r,s,t);
                const cv::Mat& f=sight.empty()?esdf:sight;
                const bool inner=i>0 && i+2<f.cols && j>0 && j+2<f.rows;
                double val=0,gx=0,gy=0,xx=0,xy=0,yy=0;
                for(int l=0;l<4;++l) {
                    const float* v=f.ptr<float>(inner?j+l-1:std::max(0,std::min(f.rows-1,j+l-1)));
                    double z[4];
                    for(int k=0;k<4;++k) z[k]=v[inner?i+k-1:std::max(0,std::min(f.cols-1,i+k-1))];
                    const auto dot=[&](const double *w){return w[0]*z[0]+w[1]*z[1]+w[2]*z[2]+w[3]*z[3];};
                    const double f0=dot(a),fx=dot(b);
                    val+=r[l]*f0;gx+=r[l]*fx;gy+=s[l]*f0;
                    xx+=r[l]*dot(c);xy+=s[l]*fx;yy+=t[l]*f0;
                }
                g=inv*Eigen::Vector2d(gx,gy);
                hv=(inv*inv)*Eigen::Vector2d(xx*shift.x()+xy*shift.y(),xy*shift.x()+yy*shift.y());
                return val;
            }
