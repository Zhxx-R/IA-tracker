/* @author: YueLin */

#include "utils/bezier.hpp"

namespace ia
{
    class Predictor
    {
        private:
            bool empty;
            Bezier* bezier;
            Eigen::Matrix2Xd queue;
            Eigen::MatrixXd matrix;
            Eigen::VectorXd vector, constraint;
            int m, p, step, observations, stationary;

        public:
            Predictor(Bezier* b, double hz):
                bezier(b), m(b->order() >> 1), step(b->dt() * hz)
            {
                /* Initialize variables */
                int n = b->order();
                const double duration = b->duration();
                observations = 1 + std::round(duration * hz);
                queue = Eigen::Matrix2Xd::Zero(2, observations);

                /* Initialize matrix and vector */
                Eigen::MatrixXd cs = Eigen::MatrixXd::Zero(n + 2, 2 + 2 * n);
                constraint.resize(cs.cols());
                int c = cs.rows() + cs.cols() + 1;
                vector = Eigen::VectorXd::Zero(c);
                matrix = Eigen::MatrixXd::Zero(c, c);

                /* Calculate matrix */
                for(int i = 0; i <= n; i++)
                for(int j = 0; j <= n; j++)
                for(int k = 0; k <= 4; k++)
                {
                    c = 0;
                    for(int p = 0; p < 3; p++)
                        c += combination(2, p)
                           * combination(2, k - p)
                           * combination(n - 2, i - p)
                           * combination(n - 2, j - k + p);
                    if(c)
                        matrix(i, j) += c * (k & 1? -1: 1)
                                          * factorial(i + j - k)
                                          * factorial(2 * n - i - j + k - 4);
                }
                c = n + 1;
                matrix.topLeftCorner(c, c) *= std::pow(n * (n - 1), 2) / (
                    factorial(n * 2 - 3) * std::pow(2 * duration, 3)
                );
                matrix.block(c, c, c, c) = matrix.topLeftCorner(c, c);
                
                /* Intention constraint */
                n >>= 1;
                for(int i = 0; i < c; i++)
                    constraint[i] = (i - n) * combination(n << 1, i);
                constraint.tail(c) = -constraint.head(c);

                /* Position constraints */
                ++n;
                for(int i = 0; i < n; i++)
                    for(int j = 0; j < c; j++)
                        cs(i, j) = b->bernstein(i * b->dt() - duration, j);
                cs.bottomRightCorner(n, c) = cs.topLeftCorner(n, c);
                
                /* Merge constraints to matrix */
                c <<= 1;
                n <<= 1;
                matrix.bottomLeftCorner(n, c) = cs;
                matrix.topRightCorner(c, n) = cs.transpose();
            }

        public:
            void reset()
            {
                empty = true; 
                p = stationary = 0;
            }

            void predict(double intention)
            {
                /* Get observation vector */
                for(int i = m, t = observations; i >= 0; t -= (i--, step))
                {
                    vector[i + m * 4 + 3] = queue(0, (t + p) % observations);
                    vector[i + m * 5 + 4] = queue(1, (t + p) % observations);
                }
                
                /* Calculate constraint */
                int n = constraint.size() >> 1;
                Eigen::VectorXd result = constraint;
                result.head(n) *= std::sin(intention);
                result.tail(n) *= std::cos(intention);

                /* Solve KKT point */
                n <<= 1;
                matrix.block(0, n, n, 1) = result;
                matrix.block(n, 0, 1, n) = result.transpose();
                result = matrix.inverse().topRows(n) * vector;

                /* Set control points */
                bezier->control.row(0) = result.head(n >> 1).transpose();
                bezier->control.row(1) = result.tail(n >> 1).transpose();
            }
            
            void enqueue(double x, double y)
            {
                if(empty)
                {
                    p = 0;
                    empty = false;
                    stationary = observations >> 1;
                }
                else
                {
                    if(std::max(std::fabs(x - queue(0, p)), 
                                std::fabs(y - queue(1, p))) > 5e-2)
                        stationary = 0;
                    else
                        stationary = std::min(
                            stationary + 1, observations >> 1
                        );
                    p = (p + 1) % observations;
                }
                if(stationary == observations >> 1)
                {
                    queue.row(0).setConstant(x);
                    queue.row(1).setConstant(y);
                }
                else
                {
                    queue(0, p) = x; queue(1, p) = y;
                }
            }
    };
}