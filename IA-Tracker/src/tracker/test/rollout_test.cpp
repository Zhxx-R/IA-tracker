#include <gtest/gtest.h>
#include "tracking/rollout.hpp"
#include "tracking/stop_check.hpp"
#include "tracking/footprint.hpp"
#include "tracking/paper.hpp"
#include "tracking/astar.hpp"

namespace
{
using Vec = Eigen::Vector2d;

TEST(PaperControl, SearchDistanceToleranceUsesMetres)
{
    ia::Map map;
    std::vector<int8_t> grid(100*100,0);
    map.update(grid.data(),100,100,.1,-5.,-5.);
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,.5,2.5});
    planner.budget=1;  // Test the root only.
    const Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    Eigen::Matrix2Xd target(2,1);
    int step=-1;
    for(double error : {.4,.6}) {
        target << 2.5+error,0.;
        planner.track(target,car,0.,&step);
        EXPECT_EQ(step,error<.5 ? 0 : -1);
    }
}

TEST(PaperControl, SearchOrderKeepsCarStartAndDistinguishesFailure)
{
    ia::Map map;
    std::vector<int8_t> grid(100*100,0);
    map.update(grid.data(),100,100,.1,-5.,-5.);
    ia::HybridAStar planner(&map, {.8,1.,.65,90.,1.5,3.,33.,45.}, {32,3,.2,1.,2.5});
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    Eigen::Matrix2Xd target(2,3);
    target << 2.5, 3.2, 3.7, 0., 0., 0.;
    int step=-1;
    planner.budget=500;
    EXPECT_EQ(planner.track(target,car,2.4,&step).cols(),1);
    EXPECT_EQ(step,0);
    planner.futureFirst=true;
    const auto path=planner.track(target,car,2.4,&step);
    EXPECT_EQ(step,2);
    ASSERT_GT(path.cols(),1);
    EXPECT_TRUE(path.col(0).isApprox(car));
    // The same budget is shared across all target samples.
    planner.budget=1;
    EXPECT_EQ(planner.track(target,car,2.4,&step).cols(),1);
    EXPECT_EQ(step,-1);
    planner.budget=500;
    EXPECT_EQ(planner.track(target,car,0.,&step).cols(),1);
    EXPECT_EQ(step,1);
}

TEST(PaperControl, RateLimitedSearchChecksTheWholeVehicle)
{
    ia::Map map;
    const ia::Model model{.8,1.,.65,90.,1.5,3.,33.,45.};
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::HybridAStar planner(&map,model,{32,3,.2,1.,2.5});
    planner.budget=500;
    planner.constrained=true;
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(4.,0.);
    int goal;
    auto path=planner.track(target,car,1.2,&goal);
    ASSERT_EQ(goal,0);
    ASSERT_GT(path.cols(),1);
    ASSERT_LE(path.cols(),7);
    ia::Car robot(model);
    for(int i=1;i<path.cols();++i) {
        EXPECT_LE(std::abs(path(3,i)-path(3,i-1)),.6+1.e-9);
        EXPECT_LE(std::abs(path(4,i)-path(4,i-1)),9*deg2rad+1.e-9);
        for(int k=0;k<4;++k) robot.set(robot.step(.05,path.col(i).tail<2>()));
        EXPECT_TRUE(path.col(i).head<3>().isApprox(robot.state(),1.e-10));
    }
    // A wall of cells classified as unknown for sight, occupied for the body.
    for(int i=0;i<200;++i) grid[200*i+120]=50;
    map.update(grid.data(),200,200,.05,-5.,-5.);
    path=planner.track(target,car,1.2,&goal);
    EXPECT_EQ(goal,-1);
    EXPECT_EQ(path.cols(),1);
}

TEST(PaperControl, ShiftSeedFromMeasuredPoseAndRejectBlockedReplay)
{
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    car.x()=.1;
    Eigen::MatrixXd old=Eigen::MatrixXd::Zero(5,7), seed;
    old.row(3).setOnes();
    old(3,1)=-1.;
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(3.72,0.);
    ASSERT_TRUE(planner.reuse(old,1,car,target,seed));
    EXPECT_NEAR(seed(3,1),.6,1.e-10);
    EXPECT_NEAR(seed(3,6),.4,1.e-10);
    EXPECT_NEAR(seed(0,6),1.10,1.e-10);
    EXPECT_FALSE(planner.reuse(old,6,car,target,seed));
    target(0,6)=5.;
    EXPECT_FALSE(planner.reuse(old,1,car,target,seed));
    target(0,6)=3.72;
    grid[100*200+124]=50;
    map.update(grid.data(),200,200,.05,-5.,-5.);
    EXPECT_FALSE(planner.reuse(old,1,car,target,seed));
}

TEST(PaperControl, TwoConsumedCommandsDoNotReenterReverseWarmStart)
{
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    car[3]=-.4;
    Eigen::MatrixXd old=Eigen::MatrixXd::Zero(5,7), seed;
    old.row(3)<<0.,1.5,1.5,-.5,-.6,-.7,-.8;
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(2.,0.);
    ASSERT_TRUE(planner.reuse(old,2,car,target,seed));
    EXPECT_TRUE(seed.col(0).isApprox(car));
    EXPECT_TRUE(seed.block(3,1,2,4).isApprox(old.block(3,3,2,4)));
    EXPECT_NEAR(seed(3,5),-.2,1.e-10);
    EXPECT_TRUE(seed.col(6).tail<2>().isZero());
}

TEST(PaperControl, BrakingTailPreservesPrefixAndIntegratesBothDirections)
{
    ia::Map map;
    const ia::Model model{.8,1.,.65,90.,1.5,3.,33.,45.};
    ia::HybridAStar planner(&map,model,{32,3,.2,1.,2.5});
    for(double sign : {-1.,1.}) for(int steps=0;steps<=6;++steps) {
        Eigen::MatrixXd seed(5,steps+1);
        for(int j=0;j<=steps;++j) seed.col(j)<<.1*j,2.,.01*j,sign*1.5,-sign*33*deg2rad;
        const Eigen::MatrixXd prefix=seed;
        planner.zeroPad(seed,6);
        ASSERT_EQ(seed.cols(),7);
        EXPECT_TRUE(seed.leftCols(steps+1).isApprox(prefix));
        ia::Car car(model);
        car.set(prefix.col(steps).head<3>());
        for(int j=steps+1;j<=6;++j) {
            const int k=j-steps;
            const Vec u(sign*std::max(0.,1.5-.6*k),-sign*std::max(0.,33.-9*k)*deg2rad);
            EXPECT_NEAR((seed.col(j).tail<2>()-u).norm(),0.,1.e-10);
            for(int i=0;i<4;++i) car.set(car.step(.05,u));
            EXPECT_TRUE(seed.col(j).head<3>().isApprox(car.state(),1.e-10));
        }
    }
}

TEST(PaperControl, SearchAndReuseCastTheSameCameraRay)
{
    ia::Map map;
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    planner.constrained=true;
    planner.budget=1;
    const Eigen::VectorXd root=Eigen::VectorXd::Zero(5);
    Eigen::MatrixXd old=Eigen::MatrixXd::Zero(5,2), seed;
    Eigen::Matrix2Xd target(2,2);
    const Vec q(2.5,.95);
    target.colwise()=q;
    for(int row : {108,106}) {
        std::vector<int8_t> grid(200*200,0);
        grid[200*row+120]=100;
        map.update(grid.data(),200,200,.05,-5.,-5.);
        const bool clear=row==108;
        ASSERT_EQ(map.visible(Vec::Zero(),q),!clear);
        ASSERT_EQ(map.visible(Vec(.325,0.),q),clear);
        int goal;
        planner.track(target,root,.2,&goal);
        EXPECT_EQ(goal,clear ? 0 : -1);
        EXPECT_EQ(planner.reuse(old,0,root,target,seed),clear);
    }
}

TEST(PaperControl, ArchivedConstantInputExtension)
{
    ia::Map map;
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(1.,4.);
    Eigen::MatrixXd seed=Eigen::MatrixXd::Zero(5,1);
    seed.col(0).tail<2>()<<.6,9*deg2rad;
    planner.complete(seed,target);
    ASSERT_EQ(seed.cols(),7);
    EXPECT_NEAR(seed(3,1),.6,1.e-10);
    EXPECT_NEAR(seed(4,1),9*deg2rad,1.e-10);
    seed.conservativeResize(5,3);
    planner.complete(seed,target);
    EXPECT_TRUE(seed.col(6).tail<2>().isApprox(seed.col(2).tail<2>()));
    EXPECT_GT(seed(0,6),seed(0,2));
}

TEST(PaperControl, CheckRateLimitedStopInsteadOfRepeatingSpeed)
{
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    grid[100*200+130]=50;
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    planner.constrained=true;
    planner.budget=500;
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    car[3]=1.;
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(2.5,0.);
    int goal;
    auto path=planner.track(target,car,1.2,&goal);
    ASSERT_EQ(goal,0);
    ASSERT_EQ(path.cols(),1);
    // From 1.5 m/s even braking to zero needs 0.24 m after the root.
    grid[100*200+120]=50;
    map.update(grid.data(),200,200,.05,-5.,-5.);
    car[3]=1.5;
    path=planner.track(target,car,1.2,&goal);
    EXPECT_EQ(goal,-1);
    EXPECT_TRUE(path.col(0).isApprox(car));
}

TEST(PaperControl, RestartFromMeasuredRootWithinSharedBudget)
{
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::HybridAStar planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    planner.constrained=true;
    planner.futureFirst=true;
    planner.budget=1;
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    Eigen::Matrix2Xd target(2,3);
    target << 2.5, 3., 4., 0., 0., 0.;
    int goal;
    auto path=planner.track(target,car,.4,&goal);
    EXPECT_EQ(goal,-1); // One expansion cannot start two searches.
    planner.budget=4;
    path=planner.track(target,car,.4,&goal);
    EXPECT_EQ(goal,1);
    planner.budget=1;
    EXPECT_EQ(path.cols(),1);
    EXPECT_TRUE(path.col(0).isApprox(car));
    target.row(0).setConstant(4.);
    planner.track(target,car,.4,&goal);
    EXPECT_EQ(goal,-1);
    // Only the middle sample can be observed after one forward step.
    // A one-node search may not claim that match using the initial pose.
    target(0,1)=3.55;
    planner.track(target,car,.4,&goal);
    EXPECT_EQ(goal,-1);
    planner.budget=32;
    path=planner.track(target,car,.4,&goal);
    EXPECT_EQ(goal,1);
    EXPECT_EQ(path.cols(),2);
}

TEST(PaperControl, RetainOnlySafeUnconsumedAStarReference)
{
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    using Planner=ia::HybridAStar;
    using Source=Planner::SeedSource;
    Planner planner(&map,{.8,1.,.65,90.,1.5,3.,33.,45.},{32,3,.2,1.,2.5});
    planner.constrained=planner.futureFirst=true;
    planner.budget=500;
    Planner::Reference ref;
    Eigen::VectorXd car=Eigen::VectorXd::Zero(5);
    Eigen::Matrix2Xd target(2,7);
    target.colwise()=Vec(4.5,0.);
    Eigen::MatrixXd seed;
    int goal,steps;
    ASSERT_EQ(planner.initialize(ref,-1,car,target,seed,goal,steps),Source::Searched);
    ASSERT_GE(steps,3);
    const auto original=ref.path;
    car=original.col(1);
    seed.setConstant(999.); // The MPC buffer is not the reference.
    ASSERT_EQ(planner.initialize(ref,1,car,target,seed,goal,steps),Source::Reused);
    EXPECT_EQ(ref.cursor,1);
    target.colwise()=Vec(-4.,0.);
    car[3]=-.2; // Actual speed differs from the plan.
    ASSERT_EQ(planner.initialize(ref,0,car,target,seed,goal,steps),Source::Retained);
    EXPECT_TRUE(ref.path.isApprox(original));
    EXPECT_EQ(ref.cursor,1);
    EXPECT_EQ(goal,-1);
    EXPECT_NEAR(seed(3,1),.4,1.e-9);
    EXPECT_TRUE(seed.col(0).isApprox(car));
    ASSERT_EQ(planner.initialize(ref,steps,car,target,seed,goal,steps),Source::Empty);
    EXPECT_EQ(ref.path.cols(),0);
    EXPECT_TRUE(seed.rightCols(6).bottomRows(2).isZero());
    ref.path=original;
    std::fill(grid.begin(),grid.end(),100);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    EXPECT_EQ(planner.initialize(ref,0,car,target,seed,goal,steps),Source::Empty);
    EXPECT_EQ(ref.path.cols(),0);
    ref.path=original;
    EXPECT_EQ(planner.initialize(ref,-1,car,target,seed,goal,steps),Source::Empty);
}

TEST(PaperControl, UnknownCellsAreConservativeForFootprintOnly)
{
    ia::Map map;
    map.separateSight=true;
    std::vector<int8_t> grid(10000,0);
    grid[50*100+50]=50;
    grid[50*100+60]=100;
    map.update(grid.data(),100,100,.05,-2.5,-2.5);
    Vec g;
    EXPECT_LT(map.interpolate(Vec(0,0),g),0.);
    EXPECT_GT(map.interpolate(Vec(0,0),g,true),.4);
    EXPECT_LT(map.interpolate(Vec(.5,0),g,true),0.);
}

TEST(PaperControl, FootprintCatchesObstacleBetweenProbes)
{
    ia::Map map;
    std::vector<int8_t> grid(10000,0);
    grid[58*100+55]=100; // x=.25, y=.4, between side centre and front corner
    map.update(grid.data(),100,100,.05,-2.5,-2.5);
    Vec g;
    for(double x : {-.5,0.,.5}) for(double y : {-.4,0.,.4})
        EXPECT_GT(map.interpolate(Vec(x,y),g),.20);
    EXPECT_TRUE(map.boxBlocked(Vec::Zero(),Vec(1,0),.5,.4,0.));
    std::vector<Vec> points;
    map.localBoundary(Vec::Zero(),1.,points);
    ASSERT_EQ(points.size(),1u);
    EXPECT_NEAR((points[0]-Vec(.25,.4)).norm(),0.,1e-6);
    grid[58*100+55]=0;
    grid[50*100+59]=50;
    map.update(grid.data(),100,100,.05,-2.5,-2.5);
    map.localBoundary(Vec::Zero(),1.,points);
    ASSERT_EQ(points.size(),1u);
    EXPECT_TRUE(map.boxBlocked(Vec::Zero(),Vec(1,0),.5,.4,0.));
    EXPECT_FALSE(map.boxBlocked(Vec::Zero(),Vec(0,1),.5,.4,0.));
}

TEST(PaperControl, FootprintIndexKeepsNeighboursAndRefreshesWithMap)
{
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    ia::Footprint body;
    body.configure(car,1.2);
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    // The cell is in the positive x bin, the approaching centre in the negative one.
    for(double cell : {.05,.04}) {
        const int offset=int(std::round(.6/cell));
        grid[100*200+100+offset]=100;
        map.update(grid.data(),200,200,cell,-100*cell,-100*cell);
        body.prepare(map,Vec::Zero(),.2);
        Eigen::Vector3d g;
        const Eigen::Vector3d pose(-.325-.01,0.,0.);
        EXPECT_GT(body.cost(pose,g),0.);
        EXPECT_GT(g.x(),0.);
        EXPECT_GT(body.cost({-.325+.01,0.,0.},g),0.);
        EXPECT_EQ(body.cost({20.,0.,0.},g),0.);
        EXPECT_TRUE(g.isZero());
        grid[100*200+100+offset]=0;
        map.update(grid.data(),200,200,cell,-100*cell,-100*cell);
        body.prepare(map,Vec::Zero(),.2);
        EXPECT_EQ(body.cost(pose,g),0.);
        EXPECT_TRUE(g.isZero());
    }
}

TEST(PaperControl, BrakingSuffixChecksBothDirections)
{
    ia::Map map;
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    std::vector<int8_t> empty(10000,0);
    map.update(empty.data(),100,100,.05,-2.5,-2.5);
    car.set(1.9,0,0,true);
    EXPECT_FALSE(ia::Footprint::stoppingClear(map,car,Vec(.6,0),.2));
    car.set(0,0,0,true);
    for(double sign : {-1.,1.}) {
        std::vector<int8_t> grid(10000,0);
        for(int j=0;j<100;++j) grid[100*j+int(50+sign*20)]=100;
        map.update(grid.data(),100,100,.05,-2.5,-2.5);
        EXPECT_FALSE(ia::stoppingClear(map,car,Vec(sign*1.5,0),.2));
        EXPECT_TRUE(ia::stoppingClear(map,car,Vec(sign*.6,0),.2));
        EXPECT_TRUE(ia::stoppingClear(map,car,Vec(-sign*1.5,0),.2));
        EXPECT_FALSE(ia::Footprint::stoppingClear(map,car,Vec(sign*1.5,0),.2));
        EXPECT_TRUE(ia::Footprint::stoppingClear(map,car,Vec(sign*.6,0),.2));
        EXPECT_TRUE(ia::Footprint::stoppingClear(map,car,Vec(-sign*1.5,0),.2));
    }
}

TEST(PaperControl, LocalFieldsPreserveCellCentresAndBothThresholds)
{
    ia::Map global, local;
    global.separateSight=local.separateSight=true;
    std::vector<int8_t> grid(200*200,0);
    grid[98*200+96]=50;
    grid[100*200+105]=100;
    global.update(grid.data(),200,200,.05,-5,-5);
    for(const Vec& centre : {Vec(0.,0.),Vec(.17,-.15)}) {
        local.updateLocal(grid.data(),200,200,.05,-5,-5,centre,2.);
        ASSERT_LT(local.cols(),global.cols());
        for(bool ray : {false,true})
            for(const Vec& p : {Vec(-.18,-.07),Vec(.24,.01),Vec(.03,.18)}) {
                Vec g,h;
                const double d=global.interpolate(p,g,ray);
                EXPECT_NEAR(d,local.interpolate(p,h,ray),1e-8);
                EXPECT_LT((g-h).norm(),1e-6);
            }
        EXPECT_TRUE(local.boxBlocked(Vec::Zero(),Vec(1,0),.5,.4,0));
        EXPECT_FALSE(local.visible(Vec::Zero(),Vec(.5,0)));
    }
}

TEST(PaperControl, FirstHoldDelayCanExhaustBrakingDistance)
{
    ia::Map map;
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    for(double sign : {-1.,1.}) {
        std::vector<int8_t> grid(10000,0);
        for(int j=0;j<100;++j) grid[100*j+int(50+sign*16)]=100;
        map.update(grid.data(),100,100,.05,-2.5,-2.5);
        car.set(0.,0.,0.,true);
        const Vec u(sign*.8,0.);
        EXPECT_TRUE(ia::Footprint::stoppingClear(map,car,u,.2));
        EXPECT_FALSE(ia::Footprint::stoppingClear(map,car,u,.2,.1));
        EXPECT_TRUE(ia::Footprint::stoppingClear(map,car,-u,.2,.1));
    }
}

TEST(PaperControl, TerminalClearanceGradientInForwardAndReverse)
{
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    ia::Map map;
    ia::PaperObjective obj;
    obj.softControls=obj.sweptBody=obj.cumulativeSight=true;
    obj.footprint.configure(car,2.4);
    for(double sign : {-1.,1.}) {
        std::vector<int8_t> grid(200*200,0);
        // Off-axis obstacle only in the continuation of the terminal pose.
        grid[110*200+(sign>0 ? 145 : 68)]=100;
        map.update(grid.data(),200,200,.05,-5.,-5.);
        obj.footprint.prepare(map,Vec::Zero(),.2);
        Eigen::Matrix2Xd q(2,6);
        for(int i=0;i<6;++i) q.col(i)=Vec(2.5+sign*.2*(i+1),0.);
        Eigen::VectorXd x=Eigen::VectorXd::Zero(12),g(12),base(12),tmp(12);
        x.head(6).setConstant(sign*.65);
        auto value=[&](const Eigen::VectorXd& u,Eigen::VectorXd& grad) {
            Eigen::Matrix3Xd poses=Eigen::Matrix3Xd::Zero(3,7);
            Eigen::Matrix2Xd cmd=Eigen::Matrix2Xd::Zero(2,7);
            cmd(0,0)=sign*.65;
            return obj.evaluate(map,car,q,.2,2.5,u,grad,poses,cmd);
        };
        obj.terminalClearance=false;
        const double before=value(x,base);
        obj.terminalClearance=true;
        const double after=value(x,g);
        EXPECT_GT(after-before,.5*3.64*.35*.35);
        EXPECT_GT((g-base).tail(6).norm(),1.e-3);
        for(int k=0;k<x.size();++k) {
            const Eigen::VectorXd h=1.e-6*Eigen::VectorXd::Unit(12,k);
            const double plus=value(x+h,tmp);
            const double minus=value(x-h,tmp);
            EXPECT_NEAR(g[k],(plus-minus)/2.e-6,1.e-5);
        }
    }
}

TEST(PaperControl, FeasibleControlsPropagateSlewAndGradient)
{
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    ia::Map map;
    std::vector<int8_t> grid(200*200,0);
    map.update(grid.data(),200,200,.05,-5.,-5.);
    ia::PaperObjective obj;
    obj.terminalClearance=obj.softControls=obj.feasibleControls=true;
    obj.sweptBody=obj.cumulativeSight=true;
    obj.footprint.configure(car,2.4);
    obj.footprint.prepare(map,Vec::Zero(),.2);
    Eigen::Matrix2Xd q(2,6);
    for(int i=0;i<6;++i) q.col(i)=Vec(2.5-.1*i,.25);
    Eigen::VectorXd x(12),g(12),tmp(12);
    x << .45,-.3,-.95,-1.56,-1.55,-1.5,-.46,-.29,-.26,-.42,-.59,-.58;
    auto value=[&](const Eigen::VectorXd& u,Eigen::VectorXd& grad) {
        Eigen::Matrix3Xd poses=Eigen::Matrix3Xd::Zero(3,7);
        Eigen::Matrix2Xd cmd=Eigen::Matrix2Xd::Zero(2,7);
        cmd.col(0)=Vec(1.338,-.29);
        double cost=obj.evaluate(map,car,q,.2,2.5,u,grad,poses,cmd);
        EXPECT_NEAR(cmd(0,2),.138,1.e-9);
        for(int j=1;j<=6;++j) for(int k=0;k<2;++k) {
            EXPECT_LE(std::abs(cmd(k,j)),car.limit[k]+1.e-12);
            EXPECT_LE(std::abs(cmd(k,j)-cmd(k,j-1)),.2*car.limit[k+2]+1.e-12);
        }
        return cost;
    };
    value(x,g);
    for(int k=0;k<x.size();++k) {
        const Eigen::VectorXd h=1.e-7*Eigen::VectorXd::Unit(12,k);
        const double plus=value(x+h,tmp);
        const double minus=value(x-h,tmp);
        EXPECT_NEAR(g[k],(plus-minus)/2.e-7,1.e-4);
    }
}

TEST(PaperControl, TerminalRangeUsesRelativeMotionAndSensorOrigin)
{
    ia::Car car({.8,1.,.65,90.,1.5,3.,33.,45.});
    Eigen::MatrixXd path=Eigen::MatrixXd::Zero(5,7);
    Eigen::Matrix2Xd q=Eigen::Matrix2Xd::Zero(2,7);
    for(double sign : {-1.,1.}) {
        for(int j=0;j<=6;++j) {
            path(0,j)=sign*.2*j;
            q(0,j)=path(0,j)+2.5;
        }
        EXPECT_NEAR(0.,ia::PaperObjective::terminalRangeCost(car,path,q,2.5),1e-12);
        path(0,5)=path(0,6);
        EXPECT_NEAR(.72,ia::PaperObjective::terminalRangeCost(car,path,q,2.5),1e-12);
    }
}

TEST(PaperControl, SightTangentChoosesOpenSideAndResets)
{
    ia::Map map;
    ia::SightTangent edge;
    std::vector<int8_t> grid(120*120,0);
    Eigen::Matrix2Xd target(2,3);
    target<<1.,1.,1.,1.,0.,1.;
    Vec c(-1.,0.);
    // Short end of the vertical wall above the sightline. A second,
    // disconnected group further up must not hide the gap between them.
    for(int j=30;j<=62;++j) grid[j*120+60]=100;
    for(int j=81;j<=83;++j) grid[j*120+60]=100;
    map.update(grid.data(),120,120,.05,-3.,-3.);
    edge.prepare(map,c,target,.15);
    Vec g=Vec::Zero();
    const double v=edge.cost(0,c,target.col(1),g);
    EXPECT_GT(v,0.);
    EXPECT_LT(g.y(),0.);
    EXPECT_DOUBLE_EQ(edge.cost(1,c,target.col(2),g),0.);
    EXPECT_DOUBLE_EQ(edge.cost(0,Vec(-1.,.8),target.col(1),g),0.);
    for(int i=0;i<2;++i) {
        const Vec d=1e-6*Vec::Unit(i);
        Vec temp=Vec::Zero();
        double hi=edge.cost(0,c+d,target.col(1),temp);
        double lo=edge.cost(0,c-d,target.col(1),temp);
        EXPECT_NEAR((hi-lo)/2e-6,g[i],1e-7);
    }
    // A forecast which crosses this wall itself must not produce a side choice.
    target.col(0)=c;
    edge.prepare(map,c,target,.15);
    EXPECT_DOUBLE_EQ(edge.cost(0,c,target.col(1),g),0.);
    target.col(0)=target.col(2);
    std::fill(grid.begin(),grid.end(),50);
    map.update(grid.data(),120,120,.05,-3.,-3.);
    edge.prepare(map,c,target,.15);
    EXPECT_DOUBLE_EQ(edge.cost(0,c,target.col(1),g),0.);
}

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
