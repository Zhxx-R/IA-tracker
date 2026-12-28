            // Pose headers carry acquisition time. The Path header encodes Bezier dt.
            const auto &obs73=msg->poses.front();
            const double stamp73=obs73.header.stamp.toSec();
            const double yaw73=tf2::getYaw(obs73.pose.orientation);
            const double prevGap=stamp73-historyStamp;
            if(std::abs(prevGap-.1)>1e-5) sequence=0;
            const Eigen::Vector2d normal73(-std::sin(yaw73),std::cos(yaw73));
            auto& prior=history73[sequence%2];
            auto& obj=mpc.objective;
            for(int j=0;j<6;++j){
                obj.revision[j].setZero();
                if(obj.directional && sequence>=2 && j<5)
                    obj.revision[j]=normal73*normal73.dot(target.col(j+1)-prior.col(j+2));
            }
            if(obj.directional) prior=target;
            historyStamp=stamp73;
            ++sequence;
