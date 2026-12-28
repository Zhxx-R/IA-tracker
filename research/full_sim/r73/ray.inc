const auto pos71=[](double z,double& slope) {
                            constexpr double eps=.001; // 1 mm C1 join, no change outside [0,eps].
                            if(z<=0.) {slope=0.;return 0.;}
                            if(z>=eps) {slope=1.;return z;}
                            const double u=z/eps;slope=u*(4.-3.*u);return z*u*(2.-u);
                        };
                        const V shift=(1.-t)*delta69[j];
                        V hv;
                        const double d71=map.sight71(c+(1.-t)*r,shift,normal,hv);
                        double a71,b71;
                        const double dr=pos71(-normal.dot(shift),a71);
                        const double e=pos71(sightClearance-d71+dr,b71);
                        violation+=e;
                        ray+=(t*b71)*(normal+a71*hv);
