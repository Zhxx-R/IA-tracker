            // Read-only diagnostics after solve, no change to the candidate or gradient.
            static std::ofstream diag73(std::string(std::getenv("IA_DIR"))+"/sight.csv");
            static Eigen::Vector2d fixed[48];
            static double lastD[48];
            static bool priorValid=false;
            double shiftMax=0.,correctionMax=0.,mapJump=0.,minClear=1e6,deltaActive=0.;
            for(int j=0;j<6;++j){
                const auto &rev=obj.revision[j];
                shiftMax=std::max(shiftMax,rev.norm());
                const double yaw=trajectory(2,j+1);
                Eigen::Vector2d c=trajectory.col(j+1).head<2>()+.325*Eigen::Vector2d(std::cos(yaw),std::sin(yaw));
                for(int k=1;k<=8;++k){
                    int l=j*8+k-1;
                    double t=k/8.;
                    Eigen::Vector2d n,h;
                    if(priorValid && sequence>1 && lastD[l]<.4)
                        mapJump=std::max(mapJump,std::abs(map.sight71(fixed[l],Eigen::Vector2d::Zero(),n,h)-lastD[l]));
                    fixed[l]=c+(1.-t)*(target.col(j+1)-c);
                    double d=lastD[l]=map.sight71(fixed[l],Eigen::Vector2d::Zero(),n,h);
                    double dr=std::max(0.,-(1.-t)*n.dot(rev));
                    if(d-dr<.15) deltaActive+=dr;
                    minClear=std::min(minClear,d);
                    correctionMax=std::max(correctionMax,dr);
                }
            }
            priorValid=true;
            diag73<<std::setprecision(14)<<stamp73<<','<<yaw73<<','<<sequence<<','<<shiftMax
                  <<','<<correctionMax<<','<<deltaActive<<','<<minClear<<','<<mapJump
                  <<','<<mapRx73<<','<<poseStamp73<<','<<lastStart73<<std::endl;
