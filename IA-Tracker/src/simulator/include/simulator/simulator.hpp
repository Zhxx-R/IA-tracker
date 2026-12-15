/* @author: YueLin */

#include "simulator/robot.hpp"

namespace simulator
{
    class Simulator
    {
        public:
            const double alpha, distance;

        private:
            Target* target;
            Tracker* tracker;
            RandomMap* world;
        
        public:
            Simulator(double a, double d,
                      Target* robot, Tracker* car, RandomMap* map):
                alpha(deg2rad * a / 2), distance(d),
                target(robot), tracker(car), world(map) {}
        
        public:
            void step(const double dt)
            {
                target->move(dt, world);
                tracker->move(dt, world);
            }

            std::vector<Eigen::Vector2d> fov()
            {
                std::vector<Eigen::Vector2d> points;
                points.push_back(Eigen::Vector2d::Zero());
                for(double a = -alpha; a <= alpha; a += deg2rad)
                    points.emplace_back(
                        distance * std::cos(a),
                        distance * std::sin(a)
                    );
                points.push_back(points.front());
                return points;
            }
        
        /* For benchmarking */
        public:
            double ae() const
            {
                return std::fabs(angle(std::atan2(
                    target->y() - tracker->y(),
                    target->x() - tracker->x()
                ) - tracker->yaw()));
            }

            double td() const
            {
                return (target->pos() - tracker->pos()).norm();
            }

            bool occ() const
            {
                cv::LineIterator line = world->line(
                    world->index(target->x(), target->y()),
                    world->index(tracker->x(), tracker->y())
                );
                for(int p = line.count; p; p--)
                    if(world->at(line++.pos()) <= 0)
                        return true;
                return false;
            }

            Eigen::Vector2d project() const
            {
                const double x = target->x() - tracker->x();
                const double y = target->y() - tracker->y();
                const double sin = std::sin(tracker->yaw());
                const double cos = std::cos(tracker->yaw());
                return {cos * x + sin * y, cos * y - sin * x};
            }

            bool lost() const
            {
                return ae() >= alpha || td() > distance || occ();
            }
    };
}
