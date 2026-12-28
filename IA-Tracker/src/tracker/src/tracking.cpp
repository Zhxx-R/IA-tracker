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
    nh.param("paper/feasible_controls",mpc.objective.feasibleControls,false);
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

    /* Pose subscriber */
    ros::Subscriber localization = nh.subscribe<geometry_msgs::PoseStamped>(
        "/pose", 1, 
        [&robot, &signal, &node](geometry_msgs::PoseStamped::ConstPtr msg)
        {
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
        &map, &signal, &node, &mapMs, &robot, localRadius
    ](nav_msgs::OccupancyGrid::ConstPtr msg)
    {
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
        &visualization, &initializer, &rollout, corner_mode, &stats, exp_tail, strong, &mapMs, multi, terminalRange
    ](nav_msgs::Path::ConstPtr msg)
    {
        if(signal.mapping && signal.localization &&
           msg->poses.size() >= 3 && msg->header.stamp.nsec)
        {
            const auto started = ros::WallTime::now();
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
            bool reuse = false;
            Eigen::MatrixXd initial;
            int goalStep = -1;
            int seedSteps = mpc.n - signal.lost;
            if(planner.constrained) {
                // signal.lost counts actual controller ticks since the last prediction.
                const auto source=planner.initialize(reference,signal.detection ? signal.lost : -1,
                                                     tracker,target,initial,goalStep,seedSteps);
                reuse=source==ia::HybridAStar::SeedSource::Reused ||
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
            mpc.set(initial, target.rightCols(mpc.n));
            ROS_DEBUG("[%s] Start model predictive control.", node);
            
            /* Model predictive control */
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
