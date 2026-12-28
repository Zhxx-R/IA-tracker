#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

#include "tracking/car.hpp"
#include "tracking/map.hpp"
#include "utils/bezier.hpp"

namespace ia
{
    // Simulation mode E. Search over feasible controls, integrating four
    // simulator ticks per knot. All ESDF terms are soft costs.
    class RolloutMPC
    {
        using Vec = Eigen::Vector2d;
        Vec past = Vec::Zero(), last = Vec::Zero();
        double pastTime = -1, lastTime = -1;

        static double square(double x) {return x * x;}
        static double clip(double x, double limit)
        {
            return std::max(-limit, std::min(limit, x));
        }

        // Use the worst margin violation along the camera ray. The required
        // clearance tapers near the target, which may itself be close to a wall.
        static double sightDeficit(Map& map, const Vec& center, const Vec& ray, double d)
        {
            double deficit = 0;
            const double stride = std::max(double(map.scale()), d / 512.);
            for(double s = .2; s < d; s += stride)
            {
                const double margin = std::min(.55, .10 + .45 * (d - s));
                deficit = std::max(deficit, margin - map.distance(center + ray * (s / d), nullptr));
            }
            return deficit;
        }

        static double bodyClearance(Map& map, const Car& car, const Vec& center, double r)
        {
            // Skip the perimeter far from obstacles. Near a wall, also check
            // edge midpoints since a wall tip can pass between two vertices.
            if(r >= .55 + .5 * std::hypot(car.width, car.length)) return r;
            const Vec f = car.trigonometric(), side(-f.y(), f.x());
            for(int i = -1; i <= 1; ++i)
                for(int j = -1; j <= 1; ++j)
                    if(i || j)
                    {
                        const Vec p = center + i*.5*car.length*f + j*.5*car.width*side;
                        r = std::min(r, double(map.distance(p, nullptr)));
                    }
            return r;
        }

        double stage(Map& map, const Car& car, const Vec& target, const Vec& du) const
        {
            const Vec c(car.x(), car.y()), ray = target - c;
            const double d = ray.norm();
            const double a = std::abs(angle(std::atan2(ray.y(), ray.x()) - car.yaw()));
            const double r = map.distance(c, nullptr);
            const double body = bodyClearance(map, car, c, r);

            // td is referenced to the rear axle. The detector uses the center.
            return angleCost * (1 - std::cos(a)) + 800 * square(std::max(0., a - .60*car.fov))
                + rangeCost * square(d - td + .5*car.wb) + 650 * square(std::max(0., 1.45 - d))
                + reserve * square(std::max(0., 1.55 - r)) + 18000 * square(std::max(0., .30 - body))
                + 1.2 * square(du.x()) + 10 * square(du.y())
                + 1200 * square(sightDeficit(map, c, ray, d));
        }

    public:
        double reserve = 50, angleCost = 100, rangeCost = 18;
        double step = .2, td = 2.5;
        int n = 8;
        bool braking = true;

        bool valid() const
        {
            return n >= 2 && step > 0 && td > 0 && angleCost >= 0 && rangeCost >= 0
                && reserve >= 0 && std::isfinite(step + td + angleCost + rangeCost + reserve);
        }

        Vec project(const Car& car, Vec u, const Vec& desired) const
        {
            for(int k = 0; k < 2; ++k)
            {
                const double du = clip(desired[k] - u[k], step * car.limit[k + 2]);
                u[k] = clip(u[k] + du, car.limit[k]);
            }
            return u;
        }

        // With two consecutive 10 Hz intervals, test forecast displacement
        // against recent measured motion. Large disagreement during a reversal
        // reduces trust in the tangent-constrained curve. Do not bridge losses.
        void forecast(Bezier& b, double stamp, Eigen::Matrix2Xd& target)
        {
            const Vec q = b.pos(0);
            const double dt = stamp - pastTime;
            Vec velocity = Vec::Zero();
            double trust = 1;
            if(dt > .14 && dt < .26 && stamp - lastTime < .16 && stamp > lastTime)
            {
                velocity = (q - past) / dt;
                const double error = (b.pos(.8) - q - .8*velocity).norm();
                trust = std::min(1., std::max(0., (1. - error) / .6));
            }
            past = last;
            pastTime = lastTime;
            last = q;
            lastTime = stamp;

            target.col(0) = q;
            const Vec tangent = b.derivative(b.duration());
            for(int i = 1; i <= n; ++i)
            {
                const double t = i * step;
                const double over = std::max(0., t - b.duration());
                target.col(i) = trust * (b.pos(t) + over * tangent)
                              + (1. - trust) * (q + t * velocity);
            }
        }

        Eigen::MatrixXd plan(Map& map, const Car& car, const Vec& ctrl,
                             const Eigen::Matrix2Xd& target, const Eigen::MatrixXd& seed) const
        {
            double best = std::numeric_limits<double>::infinity();
            Eigen::MatrixXd result(5, n + 1), path(5, n + 1);
            path.col(0) << car.state(), ctrl;

            // Re-integrate every seed from the measured pose and last issued
            // control. Nonnegative costs allow early exit for dominated paths.
            auto evaluate = [&](double speed, double steer, int hold, const Eigen::MatrixXd* input)
            {
                Car sim = car;
                Vec u = ctrl;
                double cost = 0;
                for(int i = 1; i <= n; ++i)
                {
                    const Vec q = target.col(i);
                    Vec desired(speed, steer);
                    if(input) desired = input->col(i).tail(2);
                    else if(i > hold)
                    {
                        const Vec diff = q - sim.state().head(2);
                        const double a = angle(std::atan2(diff.y(), diff.x()) - sim.yaw());
                        desired.x() = (diff.norm() - td) / step;
                        desired.y() = 2 * a * (desired.x() < 0 ? -1 : 1);
                    }
                    const Vec prev = u;
                    u = project(car, u, desired);
                    for(int k = 0; k < 4; ++k) sim.set(sim.step(step * .25, u));
                    cost += stage(map, sim, q, u - prev) * (.5 + .5*i/n);
                    if(braking && i == 1)
                    {
                        // Stress the first command against a target approaching
                        // at 1 m/s while the car reverses its relative speed.
                        const double closing = std::max(0., u.x() + 1.);
                        const double gap = (target.col(0) - Vec(sim.x(), sim.y())).norm();
                        const double stop = square(closing) / (2 * car.limit[2]);
                        cost += 200 * square(std::max(0., 1.10 + stop - gap));
                    }
                    if(cost >= best) return;
                    path.col(i) << sim.state(), u;
                }
                result = path;
                best = cost;
            };

            if(seed.cols() == n + 1) evaluate(0, 0, 0, &seed);
            // Sweep constant commands and two-step prefixes with a pursuit tail.
            for(double v : {-1.5, -.75, 0., .6, 1., 1.5})
                for(double a : {-.57, -.25, 0., .25, .57})
                    for(int hold : {2, n}) evaluate(v, a, hold, nullptr);

            // Refine overlapping blocks of the best sequence at decreasing scales.
            for(double scale : {1., .5, .25, .125})
                for(int i : {1, 3, 5}) if(i <= n)
                    for(int k = 0; k < 2; ++k)
                        for(double sign : {-1., 1.})
                        {
                            Eigen::MatrixXd candidate = result;
                            candidate.row(k + 3).segment(i, std::min(3, n + 1 - i)).array()
                                += sign * scale * step * car.limit[k + 2];
                            evaluate(0, 0, 0, &candidate);
                        }
            return result;
        }
    };
}
