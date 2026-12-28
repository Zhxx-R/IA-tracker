/* @author: YueLin */

#pragma once

#include <cmath>
#include <vector>

#include <Eigen/Eigen>

#include "utils/factorial.h"

namespace ia
{
    class Bezier
    {
        private:
            int n;
            double time;
        
        public:
            Eigen::Matrix2Xd control;

        public:
            Bezier() = default;
            Bezier(int s, double t) {reset(s, t);}

        private:
            double bernstein(double t, int i, int m)  // Bernstein function
            {
                if(i < 0 || i > m)
                    return 0;
                double times = duration();
                return combination(m, i) / std::pow(2 * times, m)
                                         * std::pow(times + t, i)
                                         * std::pow(times - t, m - i);
            }
        
        public:
            void reset(int s, double t)
            {
                n = s;
                time = t;
                control.resize(2, s + 1);
            }

            Eigen::Vector2d pos(double t)  // b(t)
            {
                double tm = duration();
                Eigen::Vector2d point(0, 0);
                t = std::max(std::min(t, tm), -tm);
                for(int p = 0; p <= n; p++)
                    point += control.col(p) * bernstein(t, p);
                return point;
            }

            Eigen::Vector2d derivative(double t)  // b'(t)
            {
                double tm = duration();
                Eigen::Vector2d point(0, 0);
                t = std::max(std::min(t, tm), -tm);
                for(int p = 0; p <= n; p++)
                    point += control.col(p) * (
                        bernstein(t, p - 1, n - 1) - bernstein(t, p, n - 1)
                    );
                return point * (n / (tm * 2));
            }

            int order() const noexcept {return n;}
            double dt() const noexcept {return time;}
            double duration() const noexcept {return time * (n >> 1);}

            double bernstein(double t, int i) {return bernstein(t, i, n);}
    };
}
