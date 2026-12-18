#include <gtest/gtest.h>
#include "tracking/rollout.hpp"

namespace
{
using Vec = Eigen::Vector2d;

TEST(Rollout, ReversalUsesRecentMotionAndGapResetsEstimate)
{
    ia::RolloutMPC mpc;
    ia::Bezier curve(4, .5);
    Eigen::Matrix2Xd target(2, mpc.n + 1);
    // The curve always predicts +1 m/s, despite movement at -1 m/s.
    for(double t : {0., .1, .2, 1.})
    {
        for(int i = 0; i <= 4; ++i)
            curve.control.col(i) << 2. - t + .5 * i, 0.;
        mpc.forecast(curve, 10. + t, target);
        EXPECT_NEAR(target(0, 0), 3. - t, 1e-9);
        const double expected = t == .2 ? -1. : 1.;
        EXPECT_NEAR(target(0, mpc.n), 3. - t + expected * mpc.n * mpc.step, 1e-9);
    }
}

TEST(Rollout, ReintegratesAndProjectsEvenWithInfeasibleSeed)
{
    ia::Model model{.8, 1., .65, 90., 1.5, 3., 33., 45.};
    ia::Car car(model);
    ia::Map map;
    std::vector<int8_t> grid(240 * 240, 0);
    std::fill_n(grid.begin() + 150 * 240, 240, 100);
    map.update(grid.data(), 240, 240, .05, -6., -6.);
    ia::RolloutMPC mpc;
    Eigen::Matrix2Xd target(2, mpc.n + 1);
    for(int i = 0; i <= mpc.n; ++i)
        target.col(i) << 2.5 + .1*i, -.1*i;
    const auto seed = Eigen::MatrixXd::Constant(5, mpc.n + 1, 99.);
    for(bool braking : {false, true})
    {
        mpc.braking = braking;
        ia::Car sim = car;
        const Vec first(-1.4, .54);
        const auto path = mpc.plan(map, car, first, target, seed);
        ASSERT_TRUE(path.allFinite());
        ASSERT_TRUE(path.col(0).tail<2>().isApprox(first));
        for(int i = 1; i <= mpc.n; ++i)
        {
            const Vec u = path.col(i).tail(2);
            const Vec du = u - path.col(i - 1).tail(2);
            for(int k = 0; k < 2; ++k)
            {
                EXPECT_LE(std::abs(u[k]), car.limit[k]);
                EXPECT_LE(std::abs(du[k]), mpc.step * car.limit[k+2] + 1e-12);
            }
            for(int tick = 0; tick < 4; ++tick) sim.set(sim.step(.05, u));
            EXPECT_TRUE(path.col(i).head<3>().isApprox(sim.state()));
        }
    }
}
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
