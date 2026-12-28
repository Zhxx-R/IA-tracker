/* @author: YueLin */

#include <tf/tf.h>
#include <ros/ros.h>
#include <tf2/utils.h>

#include "std_msgs/Header.h"
#include "sensor_msgs/Image.h"
#include "geometry_msgs/PoseStamped.h"

#include "utils/angle.h"
#include "perception/camera.hpp"
#include "perception/filter.hpp"
#include "perception/detection.hpp"

int main(int argc, char* argv[])
{
    /* Initialize ROS */
    std::string name = "perception";
    ros::init(argc, argv, name);
    ros::NodeHandle nh(name);
    ros::Time::init();
    const char* node = nh.getNamespace().c_str() + 1;
    ROS_INFO("[%s] Initializing node.", node);

    /* Initialize camera */
    ia::CameraConfig config;
    nh.getParam("camera/fps", config.fps);
    nh.getParam("camera/min_depth", config.limit);
    nh.getParam("camera/width", config.size.width);
    nh.getParam("camera/height", config.size.height);
    nh.getParam("camera/offset/x", config.offset.x());
    nh.getParam("camera/offset/y", config.offset.y());
    nh.getParam("camera/offset/z", config.offset.z());
    ia::Camera camera(config);
    ROS_INFO(
        "[%s] Initialized camera with FPS = %d, image size = %dx%d.",
        node, config.fps, config.size.width, config.size.height
    );

    /* Initialize IntentNet */
    nh.getParam("IntentNet/path", name);
    ia::IntentNet predictor(name, camera.intrinsic());
    ROS_INFO("[%s] Initialized IntentNet from %s.", node, name.c_str());

    /* Initialize detector */
    nh.getParam("YOLO/path", name);
    ia::YOLOv11Pose detector(name);
    nh.getParam("YOLO/threshold", detector.threshold);
    ROS_INFO("[%s] Initialized detector from %s.", node, name.c_str());

    /* Initialize filter */
    int fps; nh.getParam("fps", fps);
    ia::Filter filter(config.fps / fps);
    ROS_INFO("[%s] Initialized filter with num = %d.", node, config.fps / fps);

    /* Initialize messages */
    geometry_msgs::PoseStamped pose;
    sensor_msgs::Image color, depth;
    nh.getParam("world", pose.header.frame_id);
    color.width = depth.width = config.size.width;
    color.height = depth.height = config.size.height;
    color.encoding = "bgr8"; depth.encoding = "32FC1";
    ROS_INFO(
        "[%s] Initialized pose message with frame %s.", 
        node, pose.header.frame_id.c_str()
    );

    /* Publishers */
    ros::Publisher fpv = nh.advertise<sensor_msgs::Image>("/fpv", 1);
    ros::Publisher visualizer = nh.advertise<sensor_msgs::Image>("/depth", 1);
    ros::Publisher pub = nh.advertise<geometry_msgs::PoseStamped>("/target", 1);
    
    /* Localization subscriber */
    bool locationd = false;
    Eigen::Vector4d robot; robot.w() = 100;
    ros::Subscriber localization = nh.subscribe<geometry_msgs::PoseStamped>(
        "/pose", 1, 
        [&robot, &locationd, &node](geometry_msgs::PoseStamped::ConstPtr msg)
        {
            robot << msg->pose.position.x, 
                     msg->pose.position.y,
                     msg->pose.position.z,
                     tf2::getYaw(msg->pose.orientation);
            if(!locationd)
            {
                locationd = true;
                ROS_INFO("[%s] Subscribed the pose of the robot.", node);
            }
        }
    );

    /* Visual detection */
    ros::Timer timer = nh.createTimer(ros::Duration(1.0 / config.fps), [
        &node, &camera, &detector, &filter, &robot, &predictor,  // objects
        &pose, &pub, &color, &depth, &visualizer, &fpv           // ROS
    ](const ros::TimerEvent&)
    {
        /* Read frame */
        cv::Mat rgb, d; camera.read(rgb, d);

        /* Detection */
        std::vector<ia::Human> human = detector.inference(rgb);
        if(human.empty())
        {
            filter.add();
            ROS_DEBUG("[%s] No target detected.", node);
        }
        else
        {
            /* Visualize target */
            ROS_DEBUG(
                "[%s] Detected %ld target%s.", 
                node, human.size(), human.size() > 1? "s": ""
            );
            human.begin()->visualize(rgb, 0.25, true, true, true);

            /* Estimate intention */
            Eigen::Vector4d target;
            target.w() = angle(
                robot.w() + predictor.inference(human.begin()->skeleton)
            );
            ROS_DEBUG(
                "[%s] Estimated intention %.1f.", 
                node, rad2deg * angle(target.w() - robot.w())
            );

            /* Solve pose */
            target.head(3) = human.begin()->projection(
                d, predictor.intrinsic, detector.threshold, camera.config.limit
            ).cast<double>();
            ROS_DEBUG(
                "[%s] Detected target at (%.2f, %.2f, %.2f).", 
                node, target.x(), target.y(), target.z()
            );

            /* Transform to world frame */
            Eigen::Matrix2d rotate;
            const double sin = std::sin(robot.w());
            const double cos = std::cos(robot.w());
            rotate << cos, -sin, sin, cos;
            filter.add(rotate * Eigen::Vector2d(
                camera.config.offset.x() + target.x(),
                camera.config.offset.y() + target.y()
            ) + robot.head(2), target.w());
        }

        /* Set message */
        if(filter.full())
        {
            ROS_DEBUG("[%s] The filter is full, publish the message.", node);

            /* If no target detected */
            if(filter.empty())
                pose.pose.position.z = 100;
            
            /* Calculate target's mean pose */
            else
            {
                const Eigen::Vector3d pos = filter.mean();
                pose.pose.position.x = pos.x();
                pose.pose.position.y = pos.y();
                pose.pose.position.z = 0;
                pose.pose.orientation = tf::createQuaternionMsgFromYaw(pos.z());
            }

            /* Publish target's pose */
            pub.publish(pose);
            
            /* Clear filter */
            filter.clear();
        }

        /* Visualize images */
        depth.step = d.step[0];
        color.step = rgb.step[0];
        color.header = depth.header = std_msgs::Header();
        color.data.assign(rgb.datastart, rgb.dataend);
        depth.data.assign(d.datastart, d.dataend);
        visualizer.publish(depth);
        fpv.publish(color);
    });

    /* Spin */
    ROS_INFO("[%s] Spin...", node);
    return ros::spin(), 0;
}
