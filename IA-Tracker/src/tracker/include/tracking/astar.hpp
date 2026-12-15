/* @author: YueLin */

#include "tracking/car.hpp"
#include "tracking/map.hpp"

namespace ia
{
    struct AStarConfig
    {
        int angles, samples;
        double dt, epsilon, td;
    };

    class HybridAStar
    {
        private:
            Car car;
            Map* map;
            int size, angles;
        
        public:
            const double dv, da, dt, epsilon, radius, td;
        
        private:
            double* g;
            int* parent;
            bool* closed;
            double* times;
            Eigen::MatrixXd states;

        public:
            ~HybridAStar() {free();}
            HybridAStar(Map* world, Model model, AStarConfig config);
            
            Eigen::MatrixXd track(const Eigen::Matrix2Xd& targets,
                                  Eigen::VectorXd tracker,
                                  const double timeout);

            Eigen::MatrixXd navigate(const Eigen::Vector3d& target,
                                     Eigen::VectorXd tracker,
                                     const double timeout);

        private:
            void free()
            {
                if(size)
                {
                    delete[] g;
                    delete[] times;
                    delete[] closed;
                    delete[] parent;
                }
            }

            bool malloc(const int dim)
            {
                int sz = angles * map->cols() * map->rows();
                if(sz && sz > states.cols())
                {
                    free();
                    size = sz;
                    states.resize(dim, size);
                    times = new double[size];
                    closed = new bool[size];
                    parent = new int[size];
                    g = new double[size];
                }
                return size;
            }

            int hash(const Eigen::Vector3d& pose) const
            {
                const cv::Point point = map->index(pose.x(), pose.y());
                const double a = pose.z() >= 0? pose.z(): pose.z() + 2 * PI;
                return (point.x + point.y * map->cols()) * angles + std::floor(
                    angles * a / (2 * PI)
                );
            }

            double f(const bool nav,
                     const double cost,
                     const Eigen::Vector3d& target,
                     const Eigen::Vector3d& tracker) const
            {
                if(nav) return cost + (target.head(2) - tracker.head(2)).norm() 
                                    + std::fabs(angle(tracker.z() - target.z()))
                ; else  return cost + std::fabs(angle(tracker.z() - std::atan2(
                    target.y() - tracker.y(), target.x() - tracker.x()
                ))) + std::fabs((target.head(2) - tracker.head(2)).norm() - td);
            }

            Eigen::MatrixXd plan(const Eigen::Vector3d& target,
                                 Eigen::VectorXd tracker,
                                 const double timeout,
                                 bool* nav);
    };
}
