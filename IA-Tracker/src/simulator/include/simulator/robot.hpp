/* @author: YueLin */

#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Eigen>

#include "geometry_msgs/Quaternion.h"

#include "simulator/map.hpp"
#include "simulator/angle.h"

namespace simulator
{
    class Robot
    {
        protected:
            Eigen::Vector3d position;
        
        private:
            Eigen::Vector2d previous = Eigen::Vector2d::Zero();
        
        public:
            Robot() = default;

            double x() const noexcept {return position.x();}
            double y() const noexcept {return position.y();}
            double yaw() const noexcept {return position.z();}
            Eigen::Vector3d pose() const noexcept {return position;}
            Eigen::Vector2d pos() const noexcept {return position.head(2);}

            void crop(RandomMap* map)
            {
                position.x() = std::max(
                    std::min(x(), map->width / 2), -map->width / 2
                );
                position.y() = std::max(
                    std::min(y(), map->height / 2), -map->height / 2
                );
                position.z() = angle(yaw());
            }

            geometry_msgs::Quaternion quaternion() const
            {
                const double half = yaw() / 2;
                geometry_msgs::Quaternion msg;
                msg.z = std::sin(half);
                msg.w = std::cos(half);
                return msg;
            }

            bool update()
            {
                if((previous - pos()).squaredNorm() > 1e-2)
                {
                    previous = pos();
                    return true;
                }
                return false;
            }
    };

    class Target: public Robot
    {
        public:
            const double radius;
        
        private:
            Eigen::Vector3d velocity;
        
        public:
            Target(double x, double y, double z, double r): radius(r)
            {
                velocity.setZero();
                position << x, y, angle(deg2rad * z);
            }

            void move(double dt, RandomMap* map)
            {
                position += velocity * dt;
                crop(map);
            }

            void control(const Eigen::Vector3d& vel)
            {
                velocity = vel;
            }
    };

    class Tracker: public Robot
    {
        public:
            const double width, length, wheelbase;
        
        private:
            Eigen::Vector2d ctrl, point;
        
        public:
            Tracker(double x, double y, double z, 
                    double w, double h, double wb): 
                width(w), length(h), wheelbase(wb)
            {
                ctrl.setZero();
                position << x, y, angle(deg2rad * z);
                point = pos() - trigonometric() * (wheelbase / 2);
            }

            Eigen::Vector2d trigonometric() const
            {
                return {std::cos(yaw()), std::sin(yaw())};
            }

            void move(double dt, RandomMap* map)
            {
                dt *= ctrl.x();
                point += dt * trigonometric();
                if(std::fabs(ctrl.y()) < PI / 2)
                    position.z() += dt * std::tan(ctrl.y()) / wheelbase;
                Eigen::Vector2d offset = trigonometric() * (wheelbase / 2);
                position.head(2) = point + offset;
                // crop(map); 
                point = pos() - offset;
            }

            void control(const Eigen::Vector2d& input)
            {
                ctrl = input;
            }
    };
}
