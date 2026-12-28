/* @author: YueLin */

#include "Eigen/Eigen"

#include "tracking/car.hpp"
#include "tracking/map.hpp"
#include "tracking/visibility.hpp"
#include "tracking/paper.hpp"

namespace ia
{
    enum Cost {Penalty = 0, Smoothness, Angle, Distance, Occlusion, Costs};

    struct Parameters
    {
        int n, kappa;
        double dt, td;
        double lambda[Costs];

        /* For L-BFGS */
        int past, mem, i;
        double eps, steps, delta, epsilon, wolfe, armijo;
    };

    class ModelPredictiveControl
    {
        public:
            /* Map */
            Map* map;

            /* Robot model */
            Car robot;
            CornerPreview corner;
            bool paper = false; Eigen::VectorXd rawControls;
            PaperObjective objective;

            /* Hyperparameters */
            const int n, kappa;
            const double* lambda;
            const double dt, td, l;
            
            /* Motion constraints */
            const double vm, am;
            const Eigen::Vector4d limit2;
        
            /* For optimization */
            int iters;
            Eigen::VectorXd costs;
            Eigen::Matrix<double, 3, 2>* grads;
        
        private:
            /* States */
            Eigen::VectorXd x, sin, cos, tan, sec2;
            Eigen::MatrixXd trajectory, prediction;
            Eigen::Vector3d goal;
            Eigen::Matrix3Xd pos;
            Eigen::Matrix2Xd cmd;
            bool mode;

            /* For gradients propagation */
            Eigen::MatrixXd gx2v, gy2v, gz2v, gx2w, gy2w, gz2w;
            Eigen::Matrix3Xd gradients;
            Eigen::VectorXd grad;

            /* For L-BFGS optimization */
            Eigen::MatrixXd s, y;
            const int past, mem, iterations;
            Eigen::VectorXd x0, g0, limit, memory, pf;
            const double eps, steps, delta, epsilon, wolfe, armijo;
        
        public:
            ~ModelPredictiveControl() {delete[] grads;}

            ModelPredictiveControl(Map* world, Model model, Parameters& params);

            void set(const Eigen::MatrixXd& path,
                     const Eigen::Matrix2Xd& targets);
            
            void set(const Eigen::MatrixXd& path);

            Eigen::MatrixXd ctrl();

            Eigen::MatrixXd ctrl(const Eigen::Vector3d& target)
            {
                goal = target; return ctrl();
            }

        private:
            /* Cost function */
            double cost();

            /* State propagation */
            void propagate();
    };
}