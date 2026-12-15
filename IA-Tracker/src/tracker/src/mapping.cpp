/* @author: YueLin */

#include <ros/ros.h>
#include <tf2/utils.h>

#include "sensor_msgs/LaserScan.h"
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PoseStamped.h"

#include "mapping/map.hpp"

int main(int argc, char* argv[])
{
    /* Initialize ROS */
    const std::string name = "mapping";
    const char* node = name.c_str();
    ros::init(argc, argv, name);
    ros::NodeHandle nh(name);
    ROS_INFO("[%s] Initializing node.", node);

    /* Initialize message */
    nav_msgs::OccupancyGrid grid;
    nh.getParam("world", grid.header.frame_id);
    ROS_INFO(
        "[%s] Initialized message at %s frame.", 
        node, grid.header.frame_id.c_str()
    );

    /* Initialize hyperparameters */
    nh.getParam("mapping/probabilities/occupied", grid.info.origin.position.x);
    nh.getParam("mapping/probabilities/free", grid.info.origin.position.y);
    nh.getParam("mapping/target/radius", grid.info.origin.position.z);
    nh.getParam("mapping/resolution", grid.info.resolution);

    /* Initialize map */
    ia::Map map(
        grid.info.resolution, grid.info.origin.position.z,
        grid.info.origin.position.x, grid.info.origin.position.y
    );
    grid.data.resize(map.width() * map.height());
    grid.info.origin.position.z = 0;
    grid.info.height = map.height();
    grid.info.width = map.width();
    ROS_INFO(
        "[%s] Initialized map with initial size %dx%d.", 
        node, grid.info.width, grid.info.height
    );

    /* Create the map publisher */
    ros::Publisher publisher = nh.advertise<nav_msgs::OccupancyGrid>("/map", 1);
    
    /* Localization subscriber */
    bool locationd = false;
    Eigen::Vector3d pose = Eigen::Vector3d::Zero();
    ros::Subscriber localization = nh.subscribe<geometry_msgs::PoseStamped>(
        "/pose", 1, 
        [&pose, &node, &locationd](geometry_msgs::PoseStamped::ConstPtr msg)
        {
            pose << msg->pose.position.x, 
                    msg->pose.position.y, 
                    tf2::getYaw(msg->pose.orientation);
            if(!locationd)
            {
                locationd = true;
                ROS_INFO("[%s] Subscribed the pose of the robot.", node);
            }
        }
    );

    /* Target pose subscriber */
    Eigen::Vector3d target(0, 0, 1e3);
    ros::Subscriber detector = nh.subscribe<geometry_msgs::PoseStamped>(
        "/target", 1, [&target](geometry_msgs::PoseStamped::ConstPtr msg)
        {
            target << msg->pose.position.x, 
                      msg->pose.position.y, 
                      msg->pose.position.z;
        }
    );

    /* LiDAR subscriber */
    int updated = 0;
    ros::Subscriber lidar = nh.subscribe<sensor_msgs::LaserScan>("/scan", 1, [
        &locationd, &updated, &map, &pose, &target, &grid, &node, &publisher
    ](sensor_msgs::LaserScan::ConstPtr msg)
    {
        if(locationd)
        {
            /* Update map */
            ROS_DEBUG("[%s] Received laser scan.", node);
            map.update(
                pose, target, msg->ranges, msg->angle_increment, msg->range_max
            );
            updated = true;

            /* If the map is resized */
            if(map.width() * map.height() != grid.data.size())
            {
                const cv::Point2d origin = map.border();
                grid.info.width = map.width();
                grid.info.height = map.height();
                grid.info.origin.position.x = origin.x;
                grid.info.origin.position.y = origin.y;
                grid.data.resize(grid.info.width * grid.info.height);
                ROS_DEBUG(
                    "[%s] Resized map to %dx%d.", 
                    node, grid.info.width, grid.info.height
                );
            }

            /* Publish map */
            ROS_DEBUG("[%s] Assign %ld cells to grid.", node, grid.data.size());
            map.assign(grid.data.data());
            publisher.publish(grid);
        }
        else if(--updated <= -10)
        {
            updated = 0;
            ROS_WARN("[%s] Waiting for localization.", node);
        }
    });
    
    /* Main loop */
    ROS_INFO("[%s] Spin...", node);
    return ros::spin(), 0;
}
