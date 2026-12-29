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
static const double p2[6][13]={{0.9999999999999999,0.0,0.0,0.0,0.0,0.0,-6.609379359216356e-17,0.0,0.0,0.0,0.0,0.0,3.304689679608178e-17},{-0.5860927152317879,0.0,0.0,0.0,0.0,0.0,2.172185430463576,0.0,0.0,0.0,0.0,0.0,-0.5860927152317881},{-0.5239146431199404,0.0,0.0,0.0,0.0,0.0,1.0478292862398801,0.0,0.0,0.0,0.0,0.0,0.47608535688006093},{0.762693156732891,0.0,0.0,0.0,0.0,0.0,-2.5253863134657806,0.0,0.0,0.0,0.0,0.0,2.7626931567328903},{1.4370860927152305,0.0,0.0,0.0,0.0,0.0,-4.874172185430461,0.0,0.0,0.0,0.0,0.0,4.437086092715231},{0.6530537159676226,0.0,0.0,0.0,0.0,0.0,-2.9727740986019118,0.0,0.0,0.0,0.0,0.0,2.3197203826342894}};
static const double p2h[5]={1.367005316080209e-16,0.2787501319539743,-0.6829093212287548,0.47370421197086404,1.0876385516731761};
static const double h3[6][13]={{0.35358087619942963,0.28479422961196205,0.2200828133550554,0.16033803518638504,0.1064783987947726,0.05944207213935856,0.020178527594423654,-0.010360644337298457,-0.031231583746629835,-0.04150843072789243,-0.04029367752168648,-0.026728147352908696,-0.05477246919497092},{-0.24642090123414584,-0.07955707077267767,0.054034996445942375,0.15409102949571507,0.22118387967510503,0.25684004529499144,0.26365218805811824,0.24538250367972717,0.2070504045806644,0.15499628984244493,0.09691117052785439,0.041819533269527545,-0.36998406886326723},{-0.010003403653099464,-0.12535541057296845,-0.17528646323839372,-0.16574928617698856,-0.10551754814473037,-0.0064998285792975926,0.1159647394135219,0.24284433049927956,0.351204900872744,0.41407706479717016,0.4004287272149209,0.2752794120396993,-0.2113872344718572},{0.11932803689220374,0.13496102622981487,0.1050803449039767,0.036358217571854555,-0.06225075352724288,-0.17932434184220727,-0.3008224796478055,-0.4099884312329294,-0.48732158159650546,-0.510646646776451,-0.45530952340353004,-0.29453636973352004,3.3044725021623416},{0.21481100308693551,0.24572241199729994,0.19517460067563067,0.07236069360526794,-0.10910561451783897,-0.3305059144747097,-0.5672857977168062,-0.7882816284455701,-0.9549131134264699,-1.0203525303191048,-0.9286852742651366,-0.6140809790293174,5.585142142829819},{0.12348500065420938,0.08124257841465063,0.016079684215967508,-0.06738395113100794,-0.1630110999411057,-0.26297432518509706,-0.35758617931730785,-0.4351380945694969,-0.4817553129237876,-0.4812770776727092,-0.415173538459629,-0.262513466183855,2.7060057820991688}};
static const double h3h[5]={0.022641764066702708,-0.021229221167485213,-0.2455525486733055,0.25031387396527627,0.5343349167819663};

                const auto& M = useDense ? h3 : p2;
                const auto& response = useDense ? h3h : p2h;
                Eigen::Matrix<double,2,6> fit = Eigen::Matrix<double,2,6>::Zero();
                for(int i=0;i<13;++i){
                    const auto point=queue.col((p+1+i)%13);
                    for(int k=0;k<6;++k) fit.col(k)+=M[k][i]*point;
                }
                Eigen::Vector2d n(-std::sin(intention),std::cos(intention));
                const Eigen::Vector2d correction=n*n.dot(fit.col(5));
                for(int k=0;k<5;++k) bezier->control.col(k)=fit.col(k)-response[k]*correction;
            }
            bool useDense=false;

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