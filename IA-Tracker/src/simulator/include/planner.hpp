/* @author: YueLin */

#include <utility>

#include "simulator/robot.hpp"

namespace simulator
{
    struct PlannerParams
    {
        int past, memory, iters;
        double dt, radius, vm, am, lambda;
        double eps, steps, delta, epsilon, wolfe, armijo;
    };

    class Planner
    {
        private:
            Target* robot;
            RandomMap* map;
            double orientation;
            const double time, r, vm, am;

            /* A-Star */
            double* g;
            int* parent;
            bool* visited;

            /* B-Spline */
            Eigen::Vector3d cp, cv, ca;

            /* L-BFGS */
            const double lambda;
            const int past, mem, iterations;
            Eigen::VectorXd limit, memory, pf;
            const double eps, steps, delta, epsilon, wolfe, armijo;


        public:
            ~Planner();
            Planner(RandomMap* world, Target* target, const PlannerParams& p);

        public:
            Eigen::Vector3d control(std::vector<Eigen::Vector2d>& path);
            std::vector<Eigen::Vector2d> plan(const Eigen::Vector3d& goal);
        
        private:
            int hash(const cv::Point& point)
            {
                return point.x + point.y * map->cols();
            }
            cv::Point decode(int code)
            {
                const int div = code / map->cols(); 
                return {code - div * map->cols(), div};
            }
            double f(double g0, const cv::Point& point, const cv::Point& goal)
            {
                return g0 + std::hypot(point.x - goal.x, point.y - goal.y);
            }
            cv::Point bfs(const cv::Point& start);
            std::vector<cv::Point> expand(const cv::Point& point);

            double cost(const Eigen::VectorXd& var, Eigen::VectorXd& grad);
            bool convergance(const Eigen::VectorXd& x, 
                             const Eigen::VectorXd& grad)
            {
                return epsilon >= grad.cwiseAbs().maxCoeff() / std::max(
                    x.cwiseAbs().maxCoeff(), 1.
                );
            }
    };
}
