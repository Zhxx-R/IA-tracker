/* @author: YueLin */

#include <ros/ros.h>
#include <tf2/utils.h>

#include "nav_msgs/Path.h"
#include "geometry_msgs/PoseStamped.h"

#include "prediction/predictor.hpp"

int main(int argc, char* argv[])
{
    /* Initialize ROS */
    ros::init(argc, argv, "prediction");
    ros::NodeHandle nh("~");

    /* Initialize hyperparameters */
    int m;
    double hz, tau;
    nh.getParam("m", m);
    nh.getParam("hz", hz);
    nh.getParam("tau", tau);

    /* Initialize Bezier curve */
    ia::Bezier bezier(m << 1, tau);

    /* Initialize trajectory predictor */
    ia::Predictor predictor(&bezier, hz);
    predictor.reset();

    /* Publishers */
    ros::Publisher publisher = nh.advertise<nav_msgs::Path>("/bezier", 1);
    ros::Publisher visualizer = nh.advertise<nav_msgs::Path>("/prediction", 1);

    /* Subscriber */
    ros::Subscriber subscriber = nh.subscribe<geometry_msgs::PoseStamped>(
        "/target", 1, [&](geometry_msgs::PoseStamped::ConstPtr msg)
        {
            /* Initialize message */
            nav_msgs::Path message;
            message.header = msg->header;
            message.header.stamp.nsec = 1e9 * bezier.dt();

            /* If target is lost */
            if(msg->pose.position.z > 1e1)
            {
                predictor.reset();
                visualizer.publish(message);
            }

            /* Trajectory prediction */
            else
            {
                predictor.enqueue(msg->pose.position.x, msg->pose.position.y);
                predictor.predict(tf2::getYaw(msg->pose.orientation));
                geometry_msgs::PoseStamped pose;
                // Retain acquisition time. The path header encodes the knot interval.
                pose.header = msg->header;

                /* Publish control points of Bezier curve */
                for(int p = 0; p <= bezier.order(); p++)
                {
                    pose.pose.position.x = bezier.control(0, p);
                    pose.pose.position.y = bezier.control(1, p);
                    message.poses.push_back(pose);
                }
                publisher.publish(message);

                /* Visualize predicted trajectory */
                message.poses.clear();
                const double dt = 1. / hz;
                const double duration = bezier.duration();
                for(double t = 0; t <= duration; t += dt)
                {
                    Eigen::Vector2d p = bezier.pos(t);
                    pose.pose.position.x = p.x();
                    pose.pose.position.y = p.y();
                    message.poses.push_back(pose);
                }
                visualizer.publish(message);
            }
        }
    );

    /* Main loop */
    return ros::spin(), 0;
}
