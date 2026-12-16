/* @author YueLin */

#pragma once

#include <cmath>

#include "Eigen/Eigen"

#include "utils/angle.h"

namespace ia
{
    struct Model
    {
        double width, length, wheelbase, fov;
        double vel, acc, psi, omega;
    };

    class Car
    {
        public:
            const double fov, wb, width, length;
            const Eigen::Vector4d limit;
        
        private:
            double sin = 0, cos = 1;
            Eigen::Vector3d pose = {0, 0, 0};

        public:
            Car(const Model& car): 
                fov(deg2rad * car.fov / 2), 
                wb(car.wheelbase), width(car.width), length(car.length),
                limit(car.vel, deg2rad * car.psi, car.acc, deg2rad * car.omega)
            {}

            double yaw() const noexcept {return pose.z();}
            Eigen::Vector3d state() const noexcept {return pose;}
            double x() const noexcept {return pose.x() + wb * cos * 0.5;}
            double y() const noexcept {return pose.y() + wb * sin * 0.5;}
            Eigen::Vector2d trigonometric() const noexcept {return {cos, sin};}
            
            void set(const double px, const double py, 
                     const double theta, const bool center)
            {
                sin = std::sin(theta);
                cos = std::cos(theta);
                pose << px, py, angle(theta);
                if(center)
                {
                    pose.x() -= wb * cos * 0.5;
                    pose.y() -= wb * sin * 0.5;
                }
            }

            void set(const Eigen::Vector3d& vec)
            {
                set(vec.x(), vec.y(), vec.z(), false);
            }

            Eigen::Vector3d step(const double dt, 
                                 const Eigen::Vector2d cmd) const
            {
                return {
                    dt * cos * cmd.x() + pose.x(),
                    dt * sin * cmd.x() + pose.y(),
                    // angle(dt * std::tan(cmd.y()) / wb + pose.z()) change
                    angle(dt * cmd.x() * std::tan(cmd.y()) / wb + pose.z())
                };
            }

            Eigen::Matrix2Xd convex(Eigen::Matrix<double, 3, 2>* grads) const
            {
                Eigen::Matrix<double, 4, 2> points;
                const double bc = wb * cos * 0.5, bs = wb * sin * 0.5;
                const double wc = width * cos * 0.5, ws = width * sin * 0.5;
                const double lc = length * cos * 0.5, ls = length * sin * 0.5;
                points << pose.x() + bc + lc - ws, pose.y() + bs + wc + ls,
                          pose.x() + bc + lc + ws, pose.y() + bs - wc + ls,
                          pose.x() + bc - lc + ws, pose.y() + bs - wc - ls,
                          pose.x() + bc - lc - ws, pose.y() + bs + wc - ls;
                if(grads != nullptr)
                {
                    for(int i = 0; i < 4; i++)
                        (grads + i)->topRows(2) << 1, 0, 0, 1;
                    grads[0].row(2) << -bs - ls - wc, bc - ws + lc;
                    grads[1].row(2) << -bs - ls + wc, bc + ws + lc;
                    grads[2].row(2) << -bs + ls + wc, bc + ws - lc;
                    grads[3].row(2) << -bs + ls - wc, bc - ws - lc;
                }
                return points.transpose();
            }
    };

    class Corridor
    {
        public:
            const double range;

        private:
            Eigen::MatrixX3d corridor;

        public:
            Corridor(const double distance = 0.0): range(distance) {}

            Eigen::MatrixX3d lines(const Eigen::Matrix2Xd& points)
            {
                const Eigen::Vector2d center = points.rowwise().mean();
                const int n = points.cols();
                corridor.resize(n, 3);
                for(int point = 0; point < n; point++)
                {
                    Eigen::Vector3d line;
                    Eigen::Vector2d p1 = points.col(point);
                    Eigen::Vector2d p2 = points.col((point + 1) % n);
                    line << p2.y() - p1.y(), p1.x() - p2.x(),
                            p2.x() * p1.y() - p1.x() * p2.y();
                    if(line.head(2).dot(center) + line.z() > 0)
                        line *= -1;
                    corridor.row(point) = line.transpose();
                }
                return corridor;
            }

            Eigen::MatrixX3d generate(const Eigen::Matrix2Xd& points,
                                      const Eigen::Matrix2Xd& obstacles)
            {
                /* Calculate the initial feasible convex hull */
                const int n = lines(points).rows();

                /* Calculate the maximum expansion distance */
                const int m = obstacles.cols();
                Eigen::MatrixXd dist(n, std::max(m, 1));
                if(m)
                {
                    dist = (
                        corridor.leftCols(2) * obstacles
                    ).colwise() + corridor.col(2);

                    #pragma omp parallel for
                    for(int obs = 0; obs < m; obs++)
                    {
                        int line;
                        const double d = dist.col(obs).maxCoeff(&line);
                        dist.col(obs).setConstant(range);
                        if(d > 0)
                            dist(line, obs) = d;
                    }
                }
                else
                    dist.setConstant(range);

                /* Expand the convex hull */
                corridor.col(2) -= dist.rowwise().minCoeff().cwiseProduct(
                    corridor.leftCols(2).rowwise().norm()
                );
                return corridor;
            }

            Eigen::Matrix2Xd visualize()
            {
                const int n = corridor.rows();
                Eigen::Matrix2Xd points(2, n);
                for(int c = 0; c < n; c++)
                {
                    const Eigen::RowVector3d& a = corridor.row(c);
                    const Eigen::RowVector3d& b = corridor.row((c + 1) % n);
                    const double det = 1 / (a.x() * b.y() - b.x() * a.y());
                    points.col(c) << (a.y() * b.z() - b.y() * a.z()) * det,
                                     (b.x() * a.z() - a.x() * b.z()) * det;
                }
                return points;
            }
    };
}
