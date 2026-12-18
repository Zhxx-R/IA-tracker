/* @author: YueLin */

#include <tf/tf.h>
#include <fstream>
#include <iomanip>
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <pcl_conversions/pcl_conversions.h>

#include "nav_msgs/Path.h"
#include "geometry_msgs/Twist.h"
#include "sensor_msgs/LaserScan.h"
#include "sensor_msgs/PointCloud2.h"
#include "geometry_msgs/PoseStamped.h"
#include "geometry_msgs/PointStamped.h"

#include "planner.hpp"
#include "simulator/lidar.hpp"
#include "simulator/simulator.hpp"

void transform(const std::string& frame, 
               tf::Transform* transformer,
               geometry_msgs::PoseStamped* pose,
               tf::TransformBroadcaster* broadcaster)
{
    transformer->setOrigin({pose->pose.position.x, pose->pose.position.y, 0});
    transformer->setRotation({
        pose->pose.orientation.x, pose->pose.orientation.y,
        pose->pose.orientation.z, pose->pose.orientation.w
    });
    broadcaster->sendTransform(tf::StampedTransform(
        *transformer, pose->header.stamp, pose->header.frame_id, frame
    ));
}

int main(int argc, char* argv[])
{
    /* Initialize ROS */
    ros::init(argc, argv, "simulator"); ros::NodeHandle nh("~");
    const std::string node_name = nh.getNamespace().substr(1);
    const char* node = node_name.c_str();
    ROS_INFO("[%s] Initializing node.", node);

    /* Initialize frames */
    enum Frame {Tracker, Target, World};
    std::string frame[World + 1];
    nh.getParam("map/name", frame[World]);
    nh.getParam("target/name", frame[Target]);
    nh.getParam("tracker/name", frame[Tracker]);

    /* Initialize the target */
    Eigen::Vector4d robot;
    nh.getParam("target/x", robot.x());
    nh.getParam("target/y", robot.y());
    nh.getParam("target/yaw", robot.z());
    nh.getParam("target/radius", robot.w());
    simulator::Target target(robot.x(), robot.y(), robot.z(), robot.w());
    ROS_INFO(
        "[%s] Initialized the target at (%.2f, %.2f) with yaw as %.2f degree.",
        node, robot.x(), robot.y(), rad2deg * target.yaw()
    );

    /* Initialize the tracker */
    Eigen::Vector3d car;
    nh.getParam("tracker/x", robot.x());
    nh.getParam("tracker/y", robot.y());
    nh.getParam("tracker/yaw", robot.z());
    nh.getParam("tracker/width", car.x());
    nh.getParam("tracker/length", car.y());
    nh.getParam("tracker/wheelbase", car.z());
    simulator::Tracker tracker(
        robot.x(), robot.y(), robot.z(), car.x(), car.y(), car.z()
    );
    ROS_INFO(
        "[%s] Initialized the tracker at (%.2f, %.2f) with yaw as %.2f degree.",
        node, robot.x(), robot.y(), rad2deg * tracker.yaw()
    );

    /* Initialize random map */
    simulator::MapConfig config;
    nh.getParam("map/seed", config.seed);
    nh.getParam("map/size", config.size);
    nh.getParam("map/height", config.height);
    nh.getParam("map/obstacles", config.obstacles);
    nh.getParam("map/resolution", config.resolution);
    simulator::RandomMap map(config, std::max(
        2 * target.radius, car.head(2).norm()
    ), tracker.x(), tracker.y(), target.x(), target.y());
    ROS_INFO(
        "[%s] Initialized the random map with %d obstacles in size %dx%d.",
        node, config.obstacles, map.cols(), map.rows()
    );

    /* Initialize simulator */
    double alpha, distance;
    nh.getParam("perception/alpha", alpha);
    nh.getParam("perception/distance", distance);
    simulator::Simulator simulator(alpha, distance, &target, &tracker, &map);

    /* Initialize LiDAR */
    int ray;
    nh.getParam("perception/rays", ray);
    simulator::LiDAR lidar(&map, ray);
    ROS_INFO("[%s] Initialized the LiDAR with %d rays in CUDA.", node, ray);

    /* Initialize planner */
    simulator::PlannerParams params;
    nh.getParam("planner/dt", params.dt);
    nh.getParam("target/max_vel", params.vm);
    nh.getParam("target/max_acc", params.am);
    nh.getParam("target/radius", params.radius);
    nh.getParam("planner/lambda", params.lambda);
    nh.getParam("planner/lbfgs/eps", params.eps);
    nh.getParam("planner/lbfgs/past", params.past);
    nh.getParam("planner/lbfgs/steps", params.steps);
    nh.getParam("planner/lbfgs/delta", params.delta);
    nh.getParam("planner/lbfgs/wolfe", params.wolfe);
    nh.getParam("planner/lbfgs/armijo", params.armijo);
    nh.getParam("planner/lbfgs/memory", params.memory);
    nh.getParam("planner/lbfgs/epsilon", params.epsilon);
    nh.getParam("planner/lbfgs/iterations", params.iters);
    simulator::Planner planner(&map, &target, params);
    ROS_INFO("[%s] Initialized path planner.", node);

    /* Initialize publishers */
    ros::Publisher views[2] = {
        nh.advertise<nav_msgs::Path>("/fov/lost", 1),
        nh.advertise<nav_msgs::Path>("/fov", 1)
    };
    ros::Publisher trajectories[2] = {
        nh.advertise<nav_msgs::Path>("/tracker/trajectory", 1),
        nh.advertise<nav_msgs::Path>("/target/trajectory", 1)
    };
    ros::Publisher localization[2] = {
        nh.advertise<geometry_msgs::PoseStamped>("/pose", 1),
        nh.advertise<geometry_msgs::PoseStamped>("/target", 1)
    };
    ros::Publisher laser = nh.advertise<sensor_msgs::LaserScan>("/scan", 1);

    /* Initialize messages */
    nav_msgs::Path fov[2];
    nav_msgs::Path path[3];
    tf::Transform transformer;
    sensor_msgs::LaserScan scan;
    geometry_msgs::PoseStamped pose[2];
    tf::TransformBroadcaster broadcaster;
    for(int r = 0; r < 3; r++)
        path[r].header.frame_id = frame[World];
    for(int r = 0; r < 2; r++)
        pose[r].header.frame_id = frame[World];
    pose[Target].pose.position.z = 100;

    /* Initialize laser scan */
    scan.angle_min = 0;
    scan.range_min = 0;
    scan.angle_max = 2 * PI;
    scan.range_max = config.size;
    scan.angle_increment = 2 * PI / ray;
    scan.header.frame_id = frame[Tracker];
    scan.intensities = std::vector<float>(ray, 100);

    /* Initialize FoV */
    fov->header.frame_id = frame[Tracker];
    for(const Eigen::Vector2d& point: simulator.fov())
    {
        geometry_msgs::PoseStamped p;
        p.pose.position.x = point.x();
        p.pose.position.y = point.y();
        p.header = fov->header;
        fov->poses.push_back(p);
    }
    *(fov + 1) = *fov;

    /* Publish the random map */
    sensor_msgs::PointCloud2 cloud;
    pcl::toROSMsg(map.pointcloud(config.height), cloud);
    cloud.header.frame_id = frame[World];
    ros::Publisher mapping = nh.advertise<sensor_msgs::PointCloud2>(
        "/world", 1, true
    );
    mapping.publish(cloud);
    ROS_INFO("[%s] Published the random map.", node);

    /* Main loop */
    double hz;
    nh.getParam("map/hz", hz);
    // Optional benchmark input contains only target poses, one per simulator tick.
    // The tracker still receives the normal detector, laser and odometry streams.
    std::ifstream replay;
    std::ofstream trace;
    std::string replay_file, trace_file;
    Eigen::Vector2d applied = Eigen::Vector2d::Zero();
    if(nh.getParam("replay_file", replay_file))
    {
        replay.open(replay_file);
        nh.getParam("trace_file", trace_file);
        trace.open(trace_file);
        if(!replay || !trace)
        {
            ROS_FATAL("Cannot open target replay or output trace");
            return 1;
        }
        trace << std::setprecision(12)
              << "x,y,yaw,qx,qy,qyaw,v,steer,angle_deg,dist_m,occ,fov,range,lost,wall_m\n";
    }
    ros::Timer loop = nh.createTimer(ros::Duration(1 / hz), [
        &replay, &trace, &applied, &map,
        &simulator, &tracker, &target,
        &transformer, &broadcaster, &frame, &hz, 
        &pose, &fov, &path, &localization, &views, &trajectories
    ](const ros::TimerEvent&){
        /* 1. Move */
        if(replay.is_open())
        {
            Eigen::Vector3d next;
            if(!(replay >> next.x() >> next.y() >> next.z()))
            {
                if(!replay.eof()) ROS_ERROR("Malformed target replay");
                trace.close();
                ros::shutdown();
                return;
            }
            target.control((next - target.pose()) * hz);
        }
        simulator.step(1 / hz);

        /* 2. Publish the pose of the tracker */
        pose[Tracker].pose.position.x = tracker.x();
        pose[Tracker].pose.position.y = tracker.y();
        pose[Tracker].header.stamp = ros::Time::now();
        pose[Tracker].pose.orientation = tracker.quaternion();
        transform(frame[Tracker], &transformer, pose + Tracker, &broadcaster);
        localization->publish(pose[Tracker]);

        /* 3. Publish the pose of the target */
        pose[Target].pose.position.x = target.x();
        pose[Target].pose.position.y = target.y();
        pose[Target].header.stamp = pose->header.stamp;
        pose[Target].pose.orientation = target.quaternion();
        transform(frame[Target], &transformer, pose + Target, &broadcaster);

        /* 4. Visualize the FoV */
        const bool lost = simulator.lost();
        if(trace.is_open())
        {
            // Sample the planning footprint (1.0 x 0.8 m) on the true grid.
            const Eigen::Vector2d f = tracker.trigonometric(), side(-f.y(), f.x());
            double wall = map.width;
            for(int i = -10; i <= 10; ++i)
                for(int j = -8; j <= 8; ++j)
                {
                    const Eigen::Vector2d p = tracker.pos() + 0.05 * (i*f + j*side);
                    wall = std::min(wall, double(map.at(p.x(), p.y())));
                }
            trace << tracker.x() << ',' << tracker.y() << ',' << tracker.yaw() << ','
                  << target.x() << ',' << target.y() << ',' << target.yaw() << ','
                  << applied.x() << ',' << applied.y() << ',' << simulator.ae()*rad2deg
                  << ',' << simulator.td() << ',' << simulator.occ() << ','
                  << (simulator.ae() >= simulator.alpha) << ','
                  << (simulator.td() > simulator.distance) << ',' << lost << ','
                  << wall << std::endl;
        }
        // Report every visible-to-lost transition without changing the detector.
        static bool previously_lost = false;
        if(lost && !previously_lost)
        {
            ROS_WARN("[first_loss] t=%.3f occ=%d fov=%d range=%d angle_deg=%.2f "
                     "half_deg=%.2f dist_m=%.3f max_m=%.3f",
                     ros::Time::now().toSec(), int(simulator.occ()),
                     int(simulator.ae() >= simulator.alpha), int(simulator.td() > simulator.distance),
                     simulator.ae() * 57.29577951308232, simulator.alpha * 57.29577951308232,
                     simulator.td(), simulator.distance);
        }
        previously_lost = lost;
        fov[lost].poses.clear();
        for(int r = 0; r < 2; r++)
            views[r].publish(fov[r]);
        fov[lost] = fov[!lost];
        if(!lost)
            pose[Target].pose.position.z = 0;

        /* 5. Publisher trajectories */
        if(target.update())
            path[Target].poses.push_back(pose[Target]);
        if(tracker.update())
            path[Tracker].poses.push_back(pose[Tracker]);
        trajectories[Target].publish(path[Target]);
        trajectories[Tracker].publish(path[Tracker]);
    });

    /* Target detector */
    double fps;
    nh.getParam("perception/fps", fps);
    ros::Timer detector = nh.createTimer(ros::Duration(1 / fps), [
        &localization, &pose, &scan, &lidar, &tracker, &target, &laser
    ](const ros::TimerEvent&)
    {
        /* Publish the pose of the target */
        localization[Target].publish(pose[Target]);
        pose[Target].pose.position.z = 100;  // FIXME!

        /* Publish laser scan */
        scan.ranges = lidar.scan(
            tracker.pose(), {target.x(), target.y(), target.radius}
        );
        laser.publish(scan);
    });

    /* Tracker controller */
    ros::Subscriber cmd = nh.subscribe<geometry_msgs::Twist>(
        "/cmd_vel", 1, [&tracker, &applied](const geometry_msgs::Twist::ConstPtr& cmd){
            applied << cmd->linear.x, angle(cmd->angular.z);
            tracker.control(applied);
        }
    );

    /* Target Navigation */
    bool random = false;
    std::vector<Eigen::Vector2d> trajectory;
    ros::Publisher plan = nh.advertise<nav_msgs::Path>("/target/plan", 1);
    ros::Subscriber goal = nh.subscribe<geometry_msgs::PoseStamped>(
        "/move_base_simple/goal", 1, [
            &random, &frame, &map, &target, &trajectory, &planner, &path, &plan
        ](const geometry_msgs::PoseStamped::ConstPtr& msg){
            random = false;
            if(msg->header.frame_id != frame[World])
                ROS_ERROR("Invalid frame");
            else
            {
                if(std::fabs(msg->pose.position.x) >= map.width / 2 ||
                   std::fabs(msg->pose.position.y) >= map.height / 2)
                {
                    ROS_WARN("Invalid goal");
                    return;
                }

                target.control(Eigen::Vector3d::Zero());
                trajectory = planner.plan({
                    msg->pose.position.x,
                    msg->pose.position.y,
                    tf::getYaw(msg->pose.orientation)
                });
                if(!trajectory.empty())
                    std::reverse(trajectory.begin(), trajectory.end());
                
                path[World].poses.clear();
                for(const Eigen::Vector2d& p: trajectory)
                {
                    geometry_msgs::PoseStamped pose;
                    pose.pose.position.x = p.x();
                    pose.pose.position.y = p.y();
                    pose.header = path[World].header;
                    path[World].poses.push_back(pose);
                }
                plan.publish(path[World]);
            } 
        }
    );
    ros::Timer control = nh.createTimer(ros::Duration(params.dt), [
        &target, &planner, &trajectory, &path, &plan
    ](const ros::TimerEvent&){
        const unsigned int length = trajectory.size();
        target.control(planner.control(trajectory));
        if(length > trajectory.size() && !path[World].poses.empty())
        {
            path[World].poses.pop_back();
            plan.publish(path[World]);
        }
    });
    planner.plan(target.pose());

    /* Random navigation of the target */
    ros::Subscriber click = nh.subscribe<geometry_msgs::PointStamped>(
        "/clicked_point", 1, 
        [&random](const geometry_msgs::PointStamped::ConstPtr&){
            random = !random;
        }
    );
    ros::Timer rand = nh.createTimer(ros::Duration(1 / fps), [
        &random, &trajectory, &map, &node, &planner, &target, &path, &plan
    ](const ros::TimerEvent&){
        if(random && trajectory.empty())
        {
            cv::Point2d point = map.goal();
            ROS_INFO(
                "[%s] Set a random goal: (%.2f, %.2f)", 
                node, point.x, point.y
            );
            trajectory = planner.plan({
                point.x, point.y,
                std::atan2(point.y - target.y(), point.x - target.x())
            });
            if(!trajectory.empty())
                std::reverse(trajectory.begin(), trajectory.end());
            path[World].poses.clear();
            for(const Eigen::Vector2d& p: trajectory)
            {
                geometry_msgs::PoseStamped pose;
                pose.pose.position.x = p.x();
                pose.pose.position.y = p.y();
                pose.header = path[World].header;
                path[World].poses.push_back(pose);
            }
            plan.publish(path[World]);
        }
    });

    /* Run */
    ROS_INFO("[%s] Launched node.", node);
    return ros::spin(), 0;
}
