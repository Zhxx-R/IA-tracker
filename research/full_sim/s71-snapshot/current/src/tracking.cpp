#include <ros/ros.h>
#include <fstream>
#include <iomanip>
#include <cstdlib>
struct CallbackTime {
    double start;
    double stamp;
    CallbackTime(double t):start(ros::WallTime::now().toSec()),stamp(t){}
    ~CallbackTime(){
        const double dt = ros::WallTime::now().toSec()-start;
        static std::ofstream out(std::getenv("IA_TIMES"));
        out<<std::setprecision(16)<<stamp<<","<<dt*1000.<<std::endl;
    }
};
/* @author: YueLin */

#include <tf/tf.h>
#include <ros/ros.h>
#include <tf2/utils.h>
#include <algorithm>
#include <fstream>
#include <iomanip>

#include "nav_msgs/Path.h"
#include "geometry_msgs/Twist.h"
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PoseStamped.h"

#include "utils/bezier.hpp"
#include "tracking/map.hpp"
#include "tracking/mpc.hpp"
#include "tracking/astar.hpp"
#include "tracking/rollout.hpp"
#include "tracking/stop_check.hpp"


static double lastPrediction = -1;
static int solves = 0;

struct Signal
{
    int lost = -1;
    bool mapping = false;
    bool detection = false;
    bool localization = false;
};

int main(int argc, char* argv[])
{
    /* Initialize ROS */
    const std::string name = "planning";
    const char* node = name.c_str();
    ros::init(argc, argv, name);
    ros::NodeHandle nh(name);
    ROS_INFO("[%s] Initializing node.", node);

    /* Initialize message */
    nav_msgs::Path visualization;
    nh.getParam("world", visualization.header.frame_id);
    ROS_INFO(
        "[%s] Initialized message with frame %s.", 
        node, visualization.header.frame_id.c_str()
    );

    /* Initialize map */
    ia::Map map;

    /* Initialize Bezier curve */
    ia::Bezier bezier;

    /* Initialize robot model */
    ia::Model model;
    nh.getParam("car/fov", model.fov);
    nh.getParam("car/vel", model.vel);
    nh.getParam("car/acc", model.acc);
    nh.getParam("car/psi", model.psi);
    nh.getParam("car/omega", model.omega);
    nh.getParam("car/width", model.width);
    nh.getParam("car/length", model.length);
    nh.getParam("car/wheelbase", model.wheelbase);
    
    /* Initialize robot */
    ia::Car robot(model);
    Eigen::Vector2d ctrl = Eigen::Vector2d::Zero();
    ROS_INFO(
        "[%s] Initialized robot model with %ld vertices.", 
        node, static_cast<long>(robot.convex(nullptr).cols())
    );

    /* Initialize L-BFGS */
    ia::Parameters params;
    nh.getParam("lbfgs/iters", params.i);
    nh.getParam("lbfgs/eps", params.eps);
    nh.getParam("lbfgs/past", params.past);
    nh.getParam("lbfgs/memory", params.mem);
    nh.getParam("lbfgs/delta", params.delta);
    nh.getParam("lbfgs/steps", params.steps);
    nh.getParam("lbfgs/wolfe", params.wolfe);
    nh.getParam("lbfgs/armijo", params.armijo);
    nh.getParam("lbfgs/epsilon", params.epsilon);

    /* Initialize MPC */
    nh.getParam("mpc/n", params.n);
    nh.getParam("mpc/dt", params.dt);
    nh.getParam("mpc/td", params.td);
    nh.getParam("mpc/kappa", params.kappa);
    nh.getParam("mpc/lambda/angle", params.lambda[ia::Angle]);
    nh.getParam("mpc/lambda/penalty", params.lambda[ia::Penalty]);
    nh.getParam("mpc/lambda/distance", params.lambda[ia::Distance]);
    nh.getParam("mpc/lambda/occlusion", params.lambda[ia::Occlusion]);
    nh.getParam("mpc/lambda/smoothness", params.lambda[ia::Smoothness]);
    std::string corner_mode;
    ros::NodeHandle priv("~");
    priv.param<std::string>("corner_mode", corner_mode, "A");
    if(corner_mode.size() != 1 || corner_mode[0] < 'A' || corner_mode[0] > 'E')
    {
        ROS_FATAL("Invalid corner_mode '%s', expected A, B, C, D or E", corner_mode.c_str());
        return 1;
    }
    std::string exp_tail, exp_stats;
    bool bound = false, strong = false;
    nh.param<std::string>("exp_tail", exp_tail, "clamp");
    nh.param<std::string>("exp_stats", exp_stats, "");
    nh.param("exp_bound", bound, false);
    nh.param("exp_strong", strong, false);
    std::ofstream stats;
    if(!exp_stats.empty()) {
        stats.open(exp_stats);
        if(!stats) return 2;
        stats << std::setprecision(12)
              << "stamp,n,duration,reuse,init_ms,solve_ms,total_ms,iters,age_ms,pred_x,pred_y,map_ms,goal_step,seed_steps\n";
    }
    ia::RolloutMPC rollout;
    rollout.step = params.dt;
    if(corner_mode == "E")
    {
        nh.param("rollout/steps", params.n, 8);
        nh.param("rollout/angle", rollout.angleCost, 100.);
        nh.param("rollout/reserve", rollout.reserve, 50.);
        nh.param("rollout/range", rollout.rangeCost, 18.);
        nh.param("rollout/braking", rollout.braking, true);
        rollout.step = params.dt;
        rollout.td = params.td;
        rollout.n = params.n;
        if(!rollout.valid() || robot.limit.minCoeff() <= 0 || model.wheelbase <= 0)
        {
            ROS_FATAL("Invalid rollout or vehicle parameters");
            return 1;
        }
    }
    ia::ModelPredictiveControl mpc(&map, model, params);
    mpc.paper = strong;
    nh.param("paper/swept_body",mpc.objective.sweptBody,false);
    nh.param("paper/terminal_clearance",mpc.objective.terminalClearance,false);
    if(mpc.objective.terminalClearance)
        mpc.objective.footprint.configure(robot,2*mpc.n*mpc.dt);
    nh.param("paper/soft_controls",mpc.objective.softControls,false);
    nh.param("paper/cumulative_sight",mpc.objective.cumulativeSight,false);
    nh.param("paper/sight_tangent",mpc.objective.useTangent,false);
    nh.param("exp_known", map.separateSight, false);
    nh.param("exp_float", mpc.objective.legacyFloat, false);
    bool checkFootprint=false;
    nh.param("paper/check_braking",checkFootprint,true);
    checkFootprint=checkFootprint && strong && bound && mpc.objective.sweptBody;
    bool terminalRange=false;
    nh.param("paper/terminal_range",terminalRange,false);
    double sensorRange=0., commandSlack=0.;
    nh.param("paper/sensor_range",sensorRange,0.);
    nh.param("paper/command_slack",commandSlack,0.);
    // Cover the observation range, the longest Hybrid A* search and a body length.
    const double localRadius=(strong && mpc.objective.sweptBody && sensorRange>0.)
        ? sensorRange+2*mpc.n*mpc.dt*model.vel+model.length : 0.;
    bool stopCheck=false;
    nh.param("exp_stop",stopCheck,false);
    std::ofstream stops;
    if((stopCheck || checkFootprint) && !exp_stats.empty()) {
        stops.open(exp_stats+".brake");
        stops << "trigger,ms,requested,applied,steer,detected" << std::endl;
    }
    bool multi=false;
    nh.param("exp_multi",multi,false);
    double mapMs = 0;
    mpc.corner.reserve = corner_mode == "B" || corner_mode == "D";
    mpc.corner.view = corner_mode == "C" || corner_mode == "D";
    nh.getParam("corner/space_weight", mpc.corner.wSpace);
    nh.getParam("corner/center_scale", mpc.corner.centerScale);
    nh.getParam("corner/sight_weight", mpc.corner.wSight);
    nh.getParam("corner/edge_weight", mpc.corner.wEdge);
    nh.getParam("corner/sweep_weight", mpc.corner.wTip);
    nh.getParam("corner/sight_margin", mpc.corner.lineMargin);
    if(!mpc.corner.valid())
    {
        ROS_FATAL("Check /planning/corner weights, center_scale and sight_margin");
        return 1;
    }
    if(corner_mode == "E")
        ROS_INFO("[corner] mode=E reserve_weight=%.1f angle_weight=%.1f braking=%d",
                 rollout.reserve, rollout.angleCost, int(rollout.braking));
    else
        ROS_INFO("[corner] mode=%s reserve=%d view=%d", corner_mode.c_str(),
                 int(mpc.corner.reserve), int(mpc.corner.view));
    ROS_INFO("[%s] Initialized MPC with %d steps.", node, params.n);

    /* Initialize A* algorithm */
    ia::AStarConfig config;
    config.dt = params.dt;
    config.td = params.td;
    nh.getParam("astar/angles", config.angles);
    nh.getParam("astar/epsilon", config.epsilon);
    nh.getParam("astar/samples", config.samples);
    ia::HybridAStar planner(&map, model, config);
    nh.param("astar/future_first", planner.futureFirst, false);

    if(strong) planner.budget = 500;
    const std::string trialLog(std::getenv("IA_TIMES"));
    if(trialLog.find("/G3-tail/H/")!=std::string::npos)planner.vis.mode=ia::Guide::Tail;
    else if(trialLog.find("/G3-local/H/")!=std::string::npos)planner.vis.mode=ia::Guide::Local;
    else if(trialLog.find("/F1/H/")!=std::string::npos)planner.vis.mode=ia::Guide::F1;
    else throw std::runtime_error("Missing R38 variant");
    bool b7=false;
    nh.param("paper/r42_b7",b7,false);
    if(b7!=(trialLog.find("/B7/G3-tail/")!=std::string::npos) || !mpc.objective.terminalClearance
       || mpc.n!=6 || !mpc.objective.softControls || !mpc.objective.sweptBody || multi) return 3;
    mpc.objective.rect=mpc.objective.mapped=b7;
    planner.guide=trialLog.find("/G/future_first/")!=std::string::npos;
    planner.constrained=strong && !multi && mpc.objective.sweptBody;
    /* Intialize trajectory */
    Eigen::MatrixXd trajectory(
        robot.state().size() + ctrl.size(), params.n + 1
    );

    /* Initialize signal */
    Signal signal;
    
    /* Create publishers */
    ros::Publisher safe = nh.advertise<nav_msgs::Path>("/corridor", 1);
    ros::Publisher visualizer = nh.advertise<nav_msgs::Path>("/path", 1);
    ros::Publisher initializer = nh.advertise<nav_msgs::Path>("/path/init", 1);
    ros::Publisher command = nh.advertise<geometry_msgs::Twist>("/cmd_vel", 1);

    double poseStamp73=0., mapRx73=0., historyStamp=-1.;
    Eigen::Matrix<double,2,7> history73[2];
    int sequence=0;
    std::string sightMode;
    nh.param<std::string>("paper/sight_mode",sightMode,"A0");
    if(sightMode!="A0" && sightMode!="S71" && sightMode!="B1")return 73;
    mpc.objective.directional=(sightMode=="S71");
    if(sightMode=="B1")mpc.objective.sightClearance=.30;
    ROS_INFO("R73 sight=%s G3-tail=%d B7=%d M3=%d",sightMode.c_str(),int(planner.vis.mode==ia::Guide::Tail),b7,mpc.objective.terminalClearance);
    /* Pose subscriber */
    ros::Subscriber localization = nh.subscribe<geometry_msgs::PoseStamped>(
        "/pose", 1, 
        [&robot, &signal, &node, &poseStamp73](geometry_msgs::PoseStamped::ConstPtr msg)
        {
            poseStamp73=msg->header.stamp.toSec();
            robot.set(
                msg->pose.position.x, 
                msg->pose.position.y,
                tf2::getYaw(msg->pose.orientation), true
            );
            if(!signal.localization)
            {
                signal.localization = true;
                ROS_INFO("[%s] Subscribed the pose of the robot.", node);
            }
        }
    );

    /* Map subscriber */
    ros::Subscriber mapping = nh.subscribe<nav_msgs::OccupancyGrid>("/map", 1, [
        &map, &signal, &node, &mapMs, &robot, localRadius, &mapRx73
    ](nav_msgs::OccupancyGrid::ConstPtr msg)
    {
        mapRx73=ros::Time::now().toSec();
        const auto mapStart = ros::WallTime::now();
        /* Update map */
        const auto& grid=msg->info;
        const auto& origin=grid.origin.position;
        if(localRadius>0. && signal.localization)
            map.updateLocal(msg->data.data(),grid.width,grid.height,grid.resolution,
                            origin.x,origin.y,{robot.x(),robot.y()},localRadius);
        else
            map.update(msg->data.data(),grid.width,grid.height,grid.resolution,origin.x,origin.y);

        mapMs=(ros::WallTime::now()-mapStart).toSec()*1000;
        /* Generate the collusion table */
        if(!signal.mapping)
        {
            signal.mapping = true;
            ROS_INFO("[%s] Received map.", node);
        }
    });

    ia::HybridAStar::Reference reference;
    /* Target subscriber */
    ros::Subscriber subscriber = nh.subscribe<nav_msgs::Path>("/bezier", 1, [
        &signal, &bezier, &node, &mpc, &planner, &reference, &robot, &ctrl, &trajectory, &map,
        &visualization, &initializer, &rollout, corner_mode, &stats, exp_tail, strong, &mapMs, multi, terminalRange, &sequence,&history73,&historyStamp,&poseStamp73,&mapRx73
    ](nav_msgs::Path::ConstPtr msg)
    {
        if(signal.mapping && signal.localization &&
           msg->poses.size() >= 3 && msg->header.stamp.nsec)
        {
            const auto started = ros::WallTime::now();
            const double lastStart73=ros::Time::now().toSec();
            CallbackTime timer(msg->poses.front().header.stamp.toSec());
            /* Initialize the Bezier curve */
            bezier.reset(msg->poses.size() - 1, msg->header.stamp.nsec * 1e-9);
            for(int c = 0; c <= bezier.order(); c++)
                bezier.control.col(c) << msg->poses[c].pose.position.x,
                                         msg->poses[c].pose.position.y;
            ROS_DEBUG(
                "[%s] Received Bezier curve with %d orders.",
                node, bezier.order()
            );

            /* Get the predictions */
            Eigen::Matrix2Xd target(2, mpc.n + 1);
            if(corner_mode == "E")
            {
                const auto start = ros::WallTime::now();
                rollout.forecast(bezier, msg->poses.front().header.stamp.toSec(), target);
                if(!target.allFinite() || !robot.state().allFinite() || !(map.scale() > 0))
                    return;
                Eigen::MatrixXd seed;
                if(signal.detection && signal.lost >= 0 && signal.lost < mpc.n)
                {
                    seed = trajectory;
                    seed.middleCols(1, mpc.n-signal.lost) = trajectory.rightCols(mpc.n-signal.lost);
                }
                trajectory = rollout.plan(map, robot, ctrl, target, seed);
                signal.lost = 0;
                signal.detection = true;
                ROS_INFO_THROTTLE(.5, "[corner] mode=E mpc_ms=%.3f",
                    (ros::WallTime::now()-start).toSec()*1000.);
                return;
            }

            for(int t = 0; t <= mpc.n; t++)
            {
                const double at = t * mpc.dt;
                target.col(t) = bezier.pos(at);
                if(exp_tail == "tangent" && at > bezier.duration())
                    target.col(t) += (at-bezier.duration())*bezier.derivative(bezier.duration());
            }

            /* Initialize the initial state */
            Eigen::VectorXd tracker(robot.state().size() + ctrl.size());
            tracker.head(robot.state().size()) = robot.state();
            tracker.tail(ctrl.size()) = ctrl;

            /* Reuse the current trajectory when its terminal state is still valid. */
            const ros::WallTime init_start = ros::WallTime::now();
            bool reuse = false; int sourceId=-1;
            Eigen::MatrixXd initial;
            int goalStep = -1;
            int seedSteps = mpc.n - signal.lost;
            if(planner.constrained) {
                // signal.lost counts actual controller ticks since the last prediction.
                const auto source=planner.initialize(reference,signal.detection ? signal.lost : -1,
                                                     tracker,target,initial,goalStep,seedSteps);
                sourceId=int(source); reuse=source==ia::HybridAStar::SeedSource::Reused ||
                      source==ia::HybridAStar::SeedSource::Retained;
            }
            else if(signal.lost >= 0 && signal.lost + 1 < trajectory.cols())
            {
                const Eigen::Vector3d terminal = trajectory.topRightCorner(3, 1);
                const Eigen::Vector2d prediction = target.col(target.cols() - 1);
                const Eigen::Vector2d delta = prediction - terminal.head(2);
                const double distance = delta.norm();
                const double heading = std::atan2(delta.y(), delta.x());
                const double yaw = std::atan2(
                    std::sin(terminal.z() - heading),
                    std::cos(terminal.z() - heading)
                );
                reuse = std::fabs(distance - mpc.td) <= std::min(1.0, 0.5 * mpc.td) &&
                        std::fabs(yaw) <= robot.fov &&
                        map.visible(terminal.head(2), prediction);
            }

            if(reuse && !planner.constrained)
            {
                const int cols = trajectory.cols() - signal.lost;
                initial.resize(trajectory.rows(), cols);
                initial.col(0) = tracker;
                if(cols > 1)
                    initial.rightCols(cols - 1) = trajectory.rightCols(cols - 1);
            }
            else if(!planner.constrained)
            {
                ROS_DEBUG(
                    "[%s] Start path planning, max duration: %.1fs.", 
                    node, mpc.n * mpc.dt
                );
                const double horizon = mpc.n * mpc.dt;
                initial = planner.track(target, tracker, 2*horizon, &goalStep);
                seedSteps = initial.cols()-1;
                // Failed searches return one column. Keep the actual command
                // in column zero, including after an unsuccessful expansion.
                if(strong) initial.col(0)=tracker;
            }

            const double init_ms = (ros::WallTime::now() - init_start).toSec()*1000.;
            nav_msgs::Path path;
            path.header = visualization.header;
            path.header.stamp = ros::Time::now();
            path.poses.resize(initial.cols());
            for(int p = 0; p < initial.cols(); p++)
            {
                path.poses[p].header = path.header;
                path.poses[p].pose.position.x = initial(0, p);
                path.poses[p].pose.position.y = initial(1, p);
                path.poses[p].pose.orientation.z = std::sin(initial(2, p) / 2);
                path.poses[p].pose.orientation.w = std::cos(initial(2, p) / 2);
            }
            initializer.publish(path);
            const ros::WallTime preview_start = ros::WallTime::now();
            if(!signal.detection || signal.lost >= 2)
                mpc.corner.reset();
            const bool active = mpc.corner.update(map, robot, target, mpc.dt);
            const ros::WallTime solve_start = ros::WallTime::now();
            const bool swept=strong && mpc.objective.sweptBody;
            if(swept) mpc.objective.footprint.prepare(map,robot.state().head<2>(),mpc.objective.bodyClearance);
            if(strong && mpc.objective.useTangent)
                mpc.objective.tangent.prepare(map,{robot.x(),robot.y()},target,
                                              mpc.objective.sightClearance);
            if(mpc.objective.rect)
                for(int k=0;k<24;k++)mpc.objective.samples.col(k)=bezier.pos(.05*(k+1));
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
            mpc.set(initial, target.rightCols(mpc.n));
            ROS_DEBUG("[%s] Start model predictive control.", node);
            
            /* Model predictive control */
            solves = 1;
            trajectory = mpc.ctrl();
            if(multi && strong) {
                // A second full L-BFGS solve from a constant-speed, straight
                // warm start tests whether the first solve was locally stuck.
                const auto score=[&](const Eigen::MatrixXd& path) {
                    return mpc.costs.sum()+(terminalRange
                        ? ia::PaperObjective::terminalRangeCost(robot,path,target,mpc.td) : 0.);
                };
                const double first=score(trajectory);
                Eigen::MatrixXd neutral=tracker.replicate(1,mpc.n+1);
                neutral.bottomRightCorner(1,mpc.n).setZero();
                mpc.set(neutral,target.rightCols(mpc.n));
                ++solves;
                Eigen::MatrixXd other=mpc.ctrl();
                bool prefer=score(other)<first;
                if(swept) {
                    const bool safeA=ia::Footprint::clear(map,robot,trajectory,mpc.dt);
                    const bool safeB=ia::Footprint::clear(map,robot,other,mpc.dt);
                    if(safeA!=safeB) prefer=safeB;
                }
                if(other.allFinite() && prefer) trajectory=other;
            }
            const double mpc_ms = (ros::WallTime::now()-solve_start).toSec()*1000.;
            if(stats.is_open()) {
                const auto stamp = msg->poses.front().header.stamp;
                stats << stamp.toSec() << ',' << mpc.n << ',' << bezier.duration() << ',' << reuse
                      << ',' << init_ms << ',' << mpc_ms << ',' << (ros::WallTime::now()-started).toSec()*1000
                      << ',' << mpc.iters << ',' << (ros::Time::now()-stamp).toSec()*1000
                      << ',' << target(0,mpc.n) << ',' << target(1,mpc.n) << ',' << mapMs
                      << ',' << goalStep << ',' << seedSteps << std::endl;
            }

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
            // stamp, solve count, raw seed rate violations, q[0:6], optimal states[0:6].
            static std::ofstream dump(std::string(std::getenv("IA_TIMES"))+".bin",std::ios::binary);
            lastPrediction=msg->poses.front().header.stamp.toSec();
            double header[]={lastPrediction,double(solves),0.,0.};
            for(int j=1;j<initial.cols();++j)
                for(int k=0;k<2;++k)
                    header[2+k]+=std::abs(initial(3+k,j)-initial(3+k,j-1))>robot.limit[k+2]*mpc.dt+1.e-8;
            dump.write(reinterpret_cast<const char*>(header),sizeof(header));
            dump.write(reinterpret_cast<const char*>(target.data()),target.size()*sizeof(double));
            dump.write(reinterpret_cast<const char*>(trajectory.data()),trajectory.size()*sizeof(double));
            static std::ofstream check(std::string(std::getenv("IA_TIMES"))+".body",std::ios::binary);
            const int count = reuse ? mpc.n : seedSteps;
            const double body[] = {
                double(ia::Footprint::clear(map,robot,initial.leftCols(count+1),mpc.dt)),
                double(ia::Footprint::clear(map,robot,initial,mpc.dt)),
                double(ia::Footprint::clear(map,robot,trajectory,mpc.dt))
            };
            check.write(reinterpret_cast<const char*>(body),sizeof(body));
            check.write(reinterpret_cast<const char*>(initial.data()),initial.size()*sizeof(double));


            static std::ofstream extra(std::string(std::getenv("IA_TIMES"))+".guide");
            extra<<std::setprecision(16)<<lastPrediction<<" "<<planner.futureFirst<<" "<<planner.guide<<" "
                 <<(reuse?0:planner.proposals)<<" "<<(reuse?0:planner.rotations)<<" "<<(reuse?0:planner.skips)
                 <<" "<<planner.observation.transpose()<<" "<<initial(3,0)<<" "<<initial(4,0)<<" "<<(sourceId?planner.used:0)<<" "<<(sourceId?planner.attempts:0)
                 <<" "<<sourceId<<" "<<reference.cursor<<" "<<reference.path.cols()<<" "<<(signal.detection?signal.lost:-1)
                 <<" "<<planner.vis.mode<<" "<<planner.vis.log.risk<<" "<<planner.vis.log.backup
                 <<" "<<planner.vis.log.guided<<" "<<planner.vis.log.start
                 <<" "<<planner.vis.log.bestAngle<<" "<<planner.vis.log.bestMargin<<std::endl;
            // Same diagnostic for both modes, after the solve and within callback timing.
            static std::ofstream audit(std::string(std::getenv("IA_TIMES"))+".terms",std::ios::binary);
            double meta42[]={lastPrediction,double(mpc.objective.rect),double(mpc.objective.mapped),mpc.costs.sum()};
            audit.write(reinterpret_cast<const char*>(meta42),sizeof(meta42));
            for(const auto* path42:{&initial,&trajectory}){
                Eigen::Matrix3Xd z42=path42->topRows(3);
                Eigen::Matrix2Xd c42=path42->bottomRows(2);
                Eigen::VectorXd x42(12),g42(12);
                x42.head(6)=c42.row(0).tail(6).transpose();
                x42.tail(6)=c42.row(1).tail(6).transpose();
                mpc.objective.evaluateTerms(map,robot,target.rightCols(6),mpc.dt,mpc.td,x42,g42,z42,c42);
                audit.write(reinterpret_cast<const char*>(mpc.objective.terms),11*sizeof(double));
            }
            audit.write(reinterpret_cast<const char*>(mpc.rawControls.data()),12*sizeof(double));
            const double preview_ms = (solve_start-preview_start).toSec()*1000.;
            ROS_INFO_THROTTLE(0.5, "[corner] mode=%s active=%d committed=%d "
                              "reserve_m=%.3f reuse=%d init_ms=%.3f preview_ms=%.3f mpc_ms=%.3f",
                              corner_mode.c_str(), int(active), int(mpc.corner.committed()),
                              mpc.corner.reserve ? mpc.corner.clearance() : 0., int(reuse),
                              init_ms, preview_ms, mpc_ms);
            ROS_DEBUG("[%s] Steps: %d", node, mpc.iters);
            ROS_DEBUG("[%s] VA: %f", node, mpc.costs[ia::Cost::Angle]);
            ROS_DEBUG("[%s] TD: %f", node, mpc.costs[ia::Cost::Distance]);
            ROS_DEBUG("[%s] OCC: %f", node, mpc.costs[ia::Cost::Occlusion]);
            ROS_DEBUG("[%s] Penalty: %f", node, mpc.costs[ia::Cost::Penalty]);
            ROS_DEBUG("[%s] Smooth: %f", node, mpc.costs[ia::Cost::Smoothness]);
            
            /* Set singal */
            signal.lost = 0;
            signal.detection = true;
        }
    });

    /* Create controller */
    ros::Timer controller = nh.createTimer(ros::Duration(params.dt), [
        &signal, &mpc, &bezier, &robot, &ctrl, &planner, 
        &trajectory, &command, &visualization, &visualizer, &node, &rollout, corner_mode, bound, stopCheck, checkFootprint, commandSlack, &map, &stops
    ](ros::TimerEvent event)
    {
        if(signal.lost == mpc.n && signal.detection)
        {
            signal.detection = false;
            
            /* Get the predicted pose of the target */
            Eigen::Vector3d target;
            const double times = bezier.duration();
            target.head(2) = bezier.pos(times);
            const Eigen::Vector2d derivative = bezier.derivative(times);
            target.z() = std::atan2(derivative.y(), derivative.x());

            /* Initialize the initial state */
            Eigen::VectorXd tracker(robot.state().size() + ctrl.size());
            tracker.head(robot.state().size()) = robot.state();
            tracker.tail(ctrl.size()) = ctrl;

            mpc.set(planner.navigate(target, tracker, 2 * mpc.n * mpc.dt));
            trajectory = mpc.ctrl(target);
            signal.lost = 0;
        }

        if(signal.lost >= 0 && signal.lost < mpc.n)
        {
            /* Publish control command */
            geometry_msgs::Twist twist;
            const Eigen::Vector2d next = trajectory.col(++signal.lost).tail(2);
            Eigen::Vector2d out=(bound || corner_mode=="E") ? rollout.project(robot,ctrl,next) : next;
            if(bound && (stopCheck || checkFootprint)) {
                const auto start=ros::WallTime::now();
                const double requested=out.x();
                const bool brake=checkFootprint
                    ? !ia::Footprint::stoppingClear(map,robot,out,mpc.dt,commandSlack)
                    : !ia::stoppingClear(map,robot,out,mpc.dt);
                if(brake) out=rollout.project(robot,ctrl,Eigen::Vector2d(0.,ctrl.y()));
                if(stops.is_open()) stops << brake << ',' << (ros::WallTime::now()-start).toSec()*1e3
                    << ',' << requested << ',' << out.x() << ',' << out.y() << ',' << signal.detection << std::endl;
            }

            static std::ofstream commands(std::string(std::getenv("IA_TIMES"))+".cmd");
            commands<<std::setprecision(12)<<ros::Time::now().toSec()<<" "<<lastPrediction<<" "
                    <<signal.lost<<" "<<signal.detection<<" "<<out.x()<<" "<<out.y()<<std::endl;

            ctrl=out;
            twist.angular.z = ctrl.y();
            twist.linear.x = ctrl.x();
            command.publish(twist);

            /* Visualize the trajectory */
            visualization.header.stamp = event.current_real;
            if(signal.lost == 1)
            {
                const int length = trajectory.cols();
                visualization.poses.resize(length);
                for(int p = 0; p < length; p++)
                {
                    visualization.poses[p].header = visualization.header;
                    visualization.poses[p].pose.position.x = trajectory(0, p);
                    visualization.poses[p].pose.position.y = trajectory(1, p);
                }
            }
            else
            {
                visualization.poses.erase(visualization.poses.begin());
                visualization.poses.begin()->pose.position.x = robot.x();
                visualization.poses.begin()->pose.position.y = robot.y();
            }
            visualizer.publish(visualization);
        }
        else
        {
            if(bound) ctrl = rollout.project(robot,ctrl,Eigen::Vector2d(0.,(stopCheck||checkFootprint)?ctrl.y():0.));
            else ctrl.setZero();
            signal.detection = false;
            ROS_INFO("[%s] Target lost.", node);
            geometry_msgs::Twist stop;
            stop.linear.x = ctrl.x();
            stop.angular.z = ctrl.y();
            command.publish(stop);
        }
    });

    /* Main loop */
    ROS_INFO("[%s] Spin.", node);
    return ros::spin(), 0;
}
