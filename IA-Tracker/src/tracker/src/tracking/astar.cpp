/* @author: YueLin */

#include <queue>
#include <limits>
#include <utility>

#include "tracking/astar.hpp"

namespace ia
{
    HybridAStar::HybridAStar(Map* world, Model model, AStarConfig config):
        car(model), map(world),
        size(0), angles(config.angles), 
        dv(model.vel / config.samples),
        da(deg2rad * model.psi / config.samples),
        dt(config.dt), epsilon(config.epsilon * config.epsilon),
        radius(std::tan(deg2rad * model.psi) / model.wheelbase), td(config.td) 
    {}

    Eigen::MatrixXd HybridAStar::track(const Eigen::Matrix2Xd& targets,
                                       Eigen::VectorXd tracker,
                                       const double timeout)
    {
        /* Malloc memory */
        if(!malloc(tracker.size()))
            return tracker;

        /* Planning */
        int n = 0;
        bool visible = false;
        Eigen::Vector3d target;
        target.head(2) = targets.col(0);
        const Eigen::Vector3d start = tracker.head(3);
        while(n < targets.cols() && !visible)
        {
            /* If it is planned for all target's position */
            if(n && (target.head(2) - targets.rightCols(1)).squaredNorm() 
                  < map->scale() * map->scale())
                break;
            
            /* Get the predicted position of the target */
            target.head(2) = targets.col(n++);

            /* Try planning */
            Eigen::MatrixXd path = plan(target, tracker, timeout, &visible);
            if(visible) return path;
        }

        /* If no visible point */
        tracker.head(3) = start;
        return tracker;
    }

    Eigen::MatrixXd HybridAStar::navigate(const Eigen::Vector3d& target,
                                          Eigen::VectorXd tracker,
                                          const double timeout)
    {
        /* Malloc memory */
        if(!malloc(tracker.size()))
            return tracker;

        /* Planning */
        bool navigation = true;
        return plan(target, tracker, timeout, &navigation);
    }

    Eigen::MatrixXd HybridAStar::plan(const Eigen::Vector3d& target,
                                      Eigen::VectorXd tracker,
                                      const double timeout,
                                      bool* nav)
    {
        /* Set planning mode */
        const bool visibility = !*nav;

        /* Initialize the open set and arrays */
        std::priority_queue<std::pair<double, int>> open;
        std::fill_n(g, size, std::numeric_limits<double>::infinity());
        std::fill_n(closed, size, false);

        /* Set the first state */
        const Eigen::Vector3d start = tracker.head(3);
        std::vector<Eigen::VectorXd> path;
        int index = hash(tracker.head(3));
        states.col(index) = tracker;
        parent[index] = -1;
        times[index] = 0; 
        g[index] = 0;

        /* Push the first pose into the open set */
        open.push(std::make_pair(-f(*nav, 0, target, tracker.head(3)), index));

        /* Main loop */
        while(!open.empty())
        {
            /* Dequeue a state */
            index = open.top().second;
            open.pop();

            /* Check timeout and closed */
            if(times[index] > timeout || closed[index])
                continue;
            closed[index] = true;

            /* Check current state */
            tracker = states.col(index);
            *nav = visibility?
            (
                /* Check tracking distance */
                epsilon > std::fabs(td - (
                    tracker.head(2) - target.head(2)
                ).norm()) &&

                /* Check viewing angle */
                std::fabs(angle(tracker.z() - std::atan2(
                    target.y() - tracker.y(), target.x() - tracker.x()
                ))) < car.fov / 2 &&
                
                /* Check occlusion */
                map->visible(tracker.head(2), target.head(2))
            )
            :
            (
                /* Check distance */
                (tracker.head(2) - target.head(2)).squaredNorm() < epsilon 
                                                                 * epsilon && 

                /* Check angle */
                std::fabs(angle(tracker.z() - target.z())) < car.fov / 2
            );

            /* If found a path */
            if(*nav)
            {
                do path.push_back(states.col(index));
                while((index = parent[index]) != -1);
                break;
            }

            /* Expand states */
            car.set(tracker.head(3));
            for(double a = car.limit.y(); a >= -car.limit.y(); a -= da)
            for(double v = car.limit.x(); v >= -car.limit.x(); v -= dv)
            if(dt * std::fabs(v) >= map->scale())
            {
                /* Calculate the next state */
                Car robot = car;
                tracker.head(3) = car.step(dt, Eigen::Vector2d(v, a));
                const int address = hash(tracker.head(3));
                robot.set(tracker.head(3));

                /* Check valid */
                bool push = !closed[address];
                const Eigen::Matrix2Xd points = robot.convex(nullptr);
                for(int p = 0; push && p < points.cols(); p++)
                    push = !map->occupied(map->index(
                        points(0, p), points(1, p)
                    ));

                /* Push the state */
                if(push && !map->occupied(map->index(robot.x(), robot.y())))
                {
                    const double cost = g[index] + dt * (
                        std::fabs(v) + radius * std::fabs(std::tan(a)) + 
                        car.limit.x() * (v * states.col(index).w() < -1e-10)
                    );
                    if(cost < g[address])
                    {
                        g[address] = cost;
                        parent[address] = index;
                        tracker.tail(2) << v, a;
                        states.col(address) = tracker;
                        times[address] = times[index] + dt;
                        open.push(std::make_pair(-f(
                            !visibility, cost, target, tracker.head(3)
                        ), address));
                    }
                }
            }
        }

        /* Convert the path to Eigen matrix */
        if(*nav)
        {
            index = path.size();
            Eigen::MatrixXd trajectory(states.rows(), index);
            for(Eigen::VectorXd& state: path)
                trajectory.col(--index) = state;
            return trajectory;
        }
        tracker.head(3) = start;
        return tracker;
    }

}
