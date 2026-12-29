extern int count69,failed69;
/* @author: YueLin */

#include "tracking/mpc.hpp"

namespace ia
{
    ModelPredictiveControl::ModelPredictiveControl(Map* world,
                                                   Model model,
                                                   Parameters& params):
        
        map(world),
        robot(model), 
        n(params.n),
        kappa(params.kappa),
        lambda(params.lambda),
        dt(params.dt), td(params.td), 
        l(params.dt / model.wheelbase), vm(model.vel), 
        am(deg2rad * model.psi), limit2(Car(model).limit.cwiseAbs2()),

        /* For L-BFGS */
        past(params.past), mem(params.mem), iterations(params.i), 
        eps(params.eps), steps(params.steps), delta(params.delta), 
        epsilon(params.epsilon), wolfe(params.wolfe), armijo(params.armijo)
    {
        objective.footprint.configure(robot,n*dt);

        /* Initialize costs */
        costs = Eigen::VectorXd::Zero(Costs);

        /* Initialize trigonometrics */
        sin.resize(params.n);
        cos.resize(params.n);
        tan.resize(params.n);
        sec2.resize(params.n);

        /* Initialize states */
        trajectory.resize(5, params.n + 1);
        prediction.resize(2, params.n);
        pos.resize(3, params.n + 1);
        cmd.resize(2, params.n + 1);
        x.resize(params.n << 1);

        /* Initialize gradients */
        grad.resize(params.n << 1);
        gradients.resize(3, params.n);
        gx2v = Eigen::MatrixXd::Zero(params.n, params.n);
        gy2v = Eigen::MatrixXd::Zero(params.n, params.n);
        gz2v = Eigen::MatrixXd::Zero(params.n, params.n);
        gx2w = Eigen::MatrixXd::Zero(params.n, params.n);
        gy2w = Eigen::MatrixXd::Zero(params.n, params.n);
        gz2w = Eigen::MatrixXd::Zero(params.n, params.n);
        grads = new Eigen::Matrix<double, 3, 2>[robot.convex(nullptr).cols()];

        /* For L-BFGS */
        x0.resize(params.n << 1);
        g0.resize(params.n << 1);
        pf = Eigen::VectorXd::Zero(params.past);
        limit = Eigen::VectorXd::Zero(params.mem);
        memory = Eigen::VectorXd::Zero(params.mem);
        s = Eigen::MatrixXd::Zero(params.n << 1, params.mem);
        y = Eigen::MatrixXd::Zero(params.n << 1, params.mem);
    }

    void ModelPredictiveControl::set(const Eigen::MatrixXd& path, 
                                     const Eigen::Matrix2Xd& targets)
    {
        /* Initialize */
        mode = true;
        prediction = targets;
        const int length = path.cols() - 1;
        robot.set(path.topLeftCorner(pos.rows(), 1));

        /* If no path */
        if(!length)
        {
            pos.col(0) = path.topLeftCorner(pos.rows(), 1);
            cmd.col(0) = path.bottomLeftCorner(cmd.rows(), 1);
            for(int i = 0; i < n; pos.col(i) = robot.step(dt, cmd.col(i)))
            {
                robot.set(pos.col(i));
                Eigen::Vector2d d = targets.col(i++) - robot.state().head(2);
                const double diff = std::atan2(d.y(), d.x()) - robot.yaw();
                cmd.col(i) << vm * std::tanh(d.norm() - td), am * std::tanh(
                    2 * std::atan2(std::sin(diff), std::cos(diff))
                );
                if(cmd.col(i).x() < 0)
                    cmd.col(i).y() *= -1;
            }
            trajectory.topRows(pos.rows()) = pos;
            trajectory.bottomRows(cmd.rows()) = cmd;
        }

        /* If the path is too short */
        else if(length < n)
        {
            trajectory.leftCols(length + 1) = path;
            trajectory.topRightCorner(pos.rows(), n - length) = 
                path.topRightCorner(pos.rows(), 1).replicate(1, n - length);
            trajectory.bottomRightCorner(cmd.rows(), n - length).setZero();
        }

        /* If the path is long enough */
        else
            trajectory = path.leftCols(n + 1);
    }

    void ModelPredictiveControl::set(const Eigen::MatrixXd& path)
    {
        /* Initialize */
        mode = false;
        const int length = path.cols() - 1;
        robot.set(path.topLeftCorner(pos.rows(), 1));

        /* If the path is too short */
        if(length < n)
        {
            trajectory.leftCols(length + 1) = path;
            trajectory.topRightCorner(pos.rows(), n - length) = 
                path.topRightCorner(pos.rows(), 1).replicate(1, n - length);
            trajectory.bottomRightCorner(cmd.rows(), n - length).setZero();
        }

        /* If the path is long enough */
        else
            trajectory = path.leftCols(n + 1);
    }

    Eigen::MatrixXd ModelPredictiveControl::ctrl()
    {
        /* Initialize variables */
        pos = trajectory.topRows(pos.rows());
        cmd = trajectory.bottomRows(cmd.rows());
        x.head(n) = cmd.topRightCorner(1, n).transpose();
        x.tail(n) = cmd.bottomRightCorner(1, n).transpose();

        /* Initialize the limited memory */
        s.setZero(); y.setZero(); limit.setZero(); memory.setZero();

        /* Evaluate the function value and its gradient */
        iters = 0;
        double fx = pf.x() = cost(); 
        Eigen::VectorXd d = -grad;
        double convergance = grad.cwiseAbs().maxCoeff() 
                           / std::max(x.cwiseAbs().maxCoeff(), 1.);
        if(convergance > epsilon)
        {
            int iter = 1, end = 0, bound = 0;
            double step = 1. / d.norm();
            while(++iters && (!paper || iters<=iterations))
            {
                /* Store the current position and gradient vectors */
                x0 = x; g0 = grad;

                /* Check step length */
                if(step >= steps) step = steps * 0.5;

                /* Lewis-Overton line search */
                const double gd = g0.dot(d);
                bool search = gd <= 0;
                if(search)
                {
                    int iteration = 0;
                    const double value = fx;
                    const double w = wolfe * gd;
                    const double a = armijo * gd;
                    double min = 0.0, max = steps;
                    bool ac = false, touched = false;

                    /* Line search */
                    while(search)
                    {
                        /* Evaluate the function and gradient values */
                        x = x0 + step * d; ++count69; fx = cost();
                        if(std::isinf(fx) || std::isnan(fx))
                        {
                            failed69=1; search = false; break;
                        }
                        
                        /* Check the Armijo condition */
                        if(step * a < fx - value)
                        {
                            max = step; ac = true;
                        }
                        /* Check the waek Wolfe condition */
                        else if(w > grad.dot(d))
                            min = step;
                        else
                            break;
                        
                        /* Check failure */
                        if(++iteration >= iterations)
                        {
                            failed69=1; search = false; break;
                        }
                        if(ac && (max - min) < max * 1e-16)
                        {
                            failed69=1; search = false; break;
                        }

                        /* Update step */
                        if(ac)
                            step = (min + max) / 2;
                        else 
                            step *= 2;
                        if(step < 1. / steps)
                        {
                            failed69=1; search = false;
                            break;
                        }
                        if(step > steps)
                        {
                            if(touched) 
                            {
                                failed69=1; search = false;
                                break;
                            }
                            touched = true;
                            step = steps;
                        }
                    }
                }
                if(!search)
                {
                    x = x0; grad = g0; break;
                }

                /* Convergance test */
                convergance = grad.cwiseAbs().maxCoeff() 
                            / std::max(x.cwiseAbs().maxCoeff(), 1.);
                if(convergance <= epsilon)
                    break;

                /* Test for stopping criterion */
                if(iter >= past && 
                    std::fabs(pf[iter % past] - fx) / 
                    std::max(std::fabs(fx), 1.) < delta) break;
                pf[iter++ % past] = fx;

                /* L-BFGS update */
                d = -grad;
                s.col(end) = x - x0;
                y.col(end) = grad - g0;

                /* Cautious update */
                const double yty = y.col(end).squaredNorm();
                const double yts = memory[end] = y.col(end).dot(s.col(end));
                if(yts > eps * s.col(end).squaredNorm() * g0.norm())
                {
                    int e = end = (end + 1) % mem;
                    int b = bound = std::min(mem, bound + 1);
                    while(b--)
                    {
                        e = (e + mem - 1) % mem;
                        limit[e] = s.col(e).dot(d) / memory[e];
                        d -= limit[e] * y.col(e);
                    }
                    for(d *= yts / yty; ++b < bound; e = (e + 1) % mem)
                        d += s.col(e) * (
                            limit[e] - y.col(e).dot(d) / memory[e]
                        );
                }
                step = 1;
            }
        }

        /* Update the control commands */
        if(paper && mode) {
            // Reintegrate and compare only commands that the car can execute.
            if(objective.mapped){
                cost();
                x.head(n)=cmd.topRightCorner(1,n).transpose();
                x.tail(n)=cmd.bottomRightCorner(1,n).transpose();
            }
            rawControls=x; const bool soft=objective.softControls;
            if(soft) {
                objective.softControls=false;
                cost();
                x.head(n)=cmd.topRightCorner(1,n).transpose();
                x.tail(n)=cmd.bottomRightCorner(1,n).transpose();
            }
            cost();
            objective.softControls=soft;
        }
        else propagate();
        trajectory.topRows(pos.rows()) = pos;
        trajectory.bottomRows(cmd.rows()) = cmd;
        return trajectory;
    }

    double ModelPredictiveControl::cost()
    {
        if(paper && mode) {
            costs.setZero();
            if(objective.mapped && objective.softControls)
                return costs[Angle]=objective.evaluateR30(*map,robot,prediction,dt,td,x,grad,pos,cmd);
            if(objective.rect)return costs[Angle]=objective.evaluateTerms(*map,robot,prediction,dt,td,x,grad,pos,cmd);
            return costs[Angle]=objective.evaluate(*map,robot,prediction,dt,td,x,grad,pos,cmd);
        }
        /* Initialize */
        propagate();
        costs.setZero();
        gradients.setZero();

        /* Calculate gradients of states w.r.t. control commands */
        for(int i = 0; i < n; i++)
        {
            /* Calculate gradients of position w.r.t. control commands */
            double vs = 0, vc = 0;
            for(int j = i; j >= 0; j--)
            {
                /* Calculate gradients of position w.r.t. velocity */
                gx2v(i, j) = dt * cos[j] - (dt * l) * tan[j] * vs;
                gy2v(i, j) = dt * sin[j] + (dt * l) * tan[j] * vc;

                /* Calculate gradients of position w.r.t. steering angle */
                gx2w(i, j) = -(x[j] * dt * l) * sec2[j] * vs;
                gy2w(i, j) = (x[j] * dt * l) * sec2[j] * vc;

                /* Summation */
                vs += x[j] * sin[j];
                vc += x[j] * cos[j];
            }

            /* Calculate gradients of angle w.r.t. control commands */
            gz2v.row(i).head(i + 1) = l * tan.head(i + 1).transpose();
            gz2w.row(i).head(i + 1) = l * x.head(i + 1).cwiseProduct(
                sec2.head(i + 1)
            ).transpose();
        }

        /* Calculate visibility costs */
        if(mode) for(int i = 0; i < n; i++)
        {
            /* Calculate weight */
            const double weight = (i + 1.) / n;

            /* Set the pose of the robot */
            robot.set(pos.col(i + 1));

            /* Tracking distance cost */
            Eigen::Vector2d diff = prediction.col(i) - robot.state().head(2);
            double distance = diff.norm();
            costs[Distance] += weight * lambda[Distance] * (
                (distance - td) * (distance - td) / distance
            );

            /* Gradient of tracking distance cost */
            gradients.col(i).head(2) += weight * lambda[Distance] * (
                td * td - distance * distance
            ) / (distance * distance * distance) * diff;

            // Freeze corner geometry before the solve. Reuse the original
            // state-to-control Jacobians below for both additional terms.
            if(!corner.active() || !corner.view)
            {
                /* Viewing angle cost */
                double a = robot.yaw() - std::atan2(diff.y(), diff.x());
                costs[Angle] += weight * lambda[Angle] * (1 - std::cos(a));

                /* Gradient of angle cost */
                distance *= distance;
                gradients.col(i) += weight * lambda[Angle] * Eigen::Vector3d(
                    // diff.y() / distance, -diff.x() / distance, 1 change
                    -diff.y() / distance, diff.x() / distance, 1
                ) * std::sin(a);
            }
            if(corner.active())
            {
                Eigen::Vector3d added = Eigen::Vector3d::Zero();
                costs[Angle] += weight * corner.stage(
                    robot, prediction.col(i), lambda[Angle], added
                );
                gradients.col(i) += weight * added;
            }

            /* Occlusion cost and its gradient */
            for(int k = 1; k <= kappa; k++)
            {
                Eigen::Vector2d point = (
                    k * robot.state().head(2) + (kappa - k) * prediction.col(i)
                ) / kappa;
                if((distance = map->distance(point, &diff)) <= 0)
                {
                    costs[Occlusion] += weight 
                                      * lambda[Occlusion] 
                                      * distance * distance;
                    gradients.col(i).head(2) += 2 * lambda[Occlusion]
                                                  * weight * k / kappa
                                                  * distance
                                                  * diff;
                }
            }
        }

        /* Goal cost */
        else
        {
            /* Set the pose of the robot */
            robot.set(pos.col(n));
            Eigen::Vector3d diff = robot.state() - goal;

            /* Distance cost */
            costs[Distance] += lambda[Distance] * diff.head(2).squaredNorm();
            gradients.col(n - 1).head(2) += 2 * lambda[Distance] * diff.head(2);

            /* Angle cost */
            costs[Angle] += lambda[Angle] * (1 - std::cos(diff.z()));
            gradients.col(n - 1).z() +=lambda[Angle] * std::sin(diff.z());
        }

        /* Safety cost */
        const double clearance = 0.2;
        for(int i = 0; i < n; i++)
        {
            Eigen::Vector2d diff;
            robot.set(pos.col(i + 1));
            Eigen::Matrix2Xd points = robot.convex(grads);
            for(int k = 0; k < points.cols(); k++)
            {
                const double distance = map->distance(points.col(k), &diff);
                if(distance <= clearance)
                {
                    const double violation = clearance - distance;
                    costs[Penalty] += lambda[Penalty] * violation * violation;
                    gradients.col(i) -= 2 * lambda[Penalty] 
                                          * violation
                                          * grads[k]
                                          * diff;
                }
            }
        }

        /* Propagate gradients */
        grad.head(n) = (gradients.row(0) * gx2v).transpose()
                     + (gradients.row(1) * gy2v).transpose()
                     + (gradients.row(2) * gz2v).transpose();
        grad.tail(n) = (gradients.row(0) * gx2w).transpose()
                     + (gradients.row(1) * gy2w).transpose()
                     + (gradients.row(2) * gz2w).transpose();

        /* Kinematic constraints */
        Eigen::Matrix2Xd diff = cmd.cwiseAbs2().colwise() - limit2.head(2);
        //change before: <n
        for(int i = 1; i <= n; i++)
            for(int c = 0; c < 2; c++)
                if(diff(c, i) > 0)
                {
                    costs[Penalty] += lambda[Penalty] * diff(c, i);
                    grad[c * n + i - 1] += 2 * lambda[Penalty] * cmd(c, i);
                }
        Eigen::Matrix2Xd d = (cmd.rightCols(n) - cmd.leftCols(n));
        diff = d.cwiseAbs2().colwise() - dt * dt * limit2.tail(2);
        for(int i = 0; i < n; i++)
            for(int c = 0; c < 2; c++)
                if(diff(c, i) > 0)
                {
                    costs[Penalty] += lambda[Penalty] * diff(c, i);
                    const double g = 2 * lambda[Penalty] * d(c, i);
                    if(i) grad[c * n + i - 1] -= g;
                    grad[c * n + i] += g;
                }
        
        /* Smoothness cost */
        d = (d.rightCols(n - 1) - d.leftCols(n - 1)).eval();
        costs[Smoothness] = lambda[Smoothness] * d.squaredNorm();

        /* Gradient of smoothness cost */
        d *= 2 * lambda[Smoothness];
        grad.head(n - 2) += d.topRightCorner(1, n - 2).transpose();
        grad.head(n - 1) -= 2 * d.row(0).transpose();
        grad.segment(1, n - 1) += d.row(0).transpose();
        grad.segment(n, n - 2) += d.bottomRightCorner(1, n - 2).transpose();
        grad.segment(n, n - 1) -= 2 * d.row(1).transpose();
        grad.tail(n - 1) += d.row(1).transpose();

        /* Sum all costs */
        return costs.sum();
    }

    void ModelPredictiveControl::propagate()
    {
        cmd.topRightCorner(1, n) = x.head(n).transpose();
        cmd.bottomRightCorner(1, n) = x.tail(n).transpose();
        for(int i = 0; i < n; i++)
        {
            robot.set(pos.col(i));
            cos[i] = robot.trigonometric().x();
            sin[i] = robot.trigonometric().y();
            tan[i] = std::tan(cmd.col(i + 1).y());
            pos.col(i + 1) = robot.step(dt, cmd.col(i + 1));
        }
        sec2 = tan.array().square() + 1;
    }
}
