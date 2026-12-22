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
            int budget=0;
            bool futureFirst=false;
            bool constrained=false;

            // Only A* writes this reference. MPC owns its output separately.
            struct Reference {
                Eigen::MatrixXd path;
                int cursor=0;
            };
            enum class SeedSource { Reused, Searched, Retained, Empty };
            SeedSource initialize(Reference& ref, int consumed, const Eigen::VectorXd& start,
                                  const Eigen::Matrix2Xd& targets, Eigen::MatrixXd& seed,
                                  int& goal, int& steps);

            // Rebuild the remaining controls from the measured rear axle.
            bool reuse(const Eigen::MatrixXd& previous, int consumed,
                       const Eigen::VectorXd& start, const Eigen::Matrix2Xd& targets,
                       Eigen::MatrixXd& seed, bool* safe=nullptr) const;

            // Pad missing optimizer variables only. Keep the measured state
            // in column zero or the valid control prefix, including in reverse.
            static void zeroPad(Eigen::MatrixXd& seed, int horizon)
            {
                const int count = seed.cols();
                if(count > horizon) return;
                seed.conservativeResize(Eigen::NoChange, horizon + 1);
                for(int j=count; j<=horizon; ++j) {
                    seed.col(j).head<3>() = seed.col(count-1).head<3>();
                    seed.col(j).tail<2>().setZero();
                }
            }

            // Constant-input extension retained for R22/R23 offline replay.
            void complete(Eigen::MatrixXd& seed, const Eigen::Matrix2Xd& targets) const;
        
        private:
            int remaining=0;
            std::vector<unsigned char> seen;
            int reserve=0;
            double arrivalLimit=0.;
            std::vector<int> touched;
            bool observes(int index, const Eigen::Vector2d& q, double horizon) const;
            Eigen::MatrixXd pathTo(int index) const;
            void init(int i) {
                if(!budget || seen[i]) return;
                seen[i]=1; touched.push_back(i);
                g[i]=std::numeric_limits<double>::infinity();
                closed[i]=false;
            }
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
                                  const double timeout, int* matchedStep=nullptr);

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
