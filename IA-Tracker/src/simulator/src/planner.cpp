/* @author: YueLin */

#include <queue>
#include <limits>
#include <algorithm>

#include <Eigen/Eigen>

#include "planner.hpp"

namespace simulator
{
    Planner::~Planner()
    {
        delete[] g;
        delete[] parent;
        delete[] visited;
    }

    Planner::Planner(RandomMap* world, Target* target, const PlannerParams& p):
        robot(target), map(world), orientation(target->yaw()), time(p.dt), 
        r(2 * p.radius), vm(p.vm), am(p.am), lambda(p.lambda), past(p.past), 
        mem(p.memory), iterations(p.iters), eps(p.eps), steps(p.steps), 
        delta(p.delta), epsilon(p.epsilon), wolfe(p.wolfe), armijo(p.armijo)
    {
        /* For A-Star */
        const int size = world->rows() * world->cols();
        visited = new bool[size];
        parent = new int[size];
        g = new double[size];

        /* For B-Spline */
        cp << 1, 4, 1; cp /= 6;
        cv << -1, 0, 1; cv /= 2 * p.dt;
        ca << 1, -2, 1; ca /= p.dt * p.dt;

        /* For L-BFGS */
        pf = Eigen::VectorXd::Zero(p.past);
        limit = Eigen::VectorXd::Zero(p.memory);
        memory = Eigen::VectorXd::Zero(p.memory);
    }

    Eigen::Vector3d Planner::control(std::vector<Eigen::Vector2d>& path)
    {
        const double max_step = vm * time;
        while(!path.empty() && (path.back() - robot->pos()).norm() < max_step * 0.25)
            path.pop_back();

        /* Get next waypoint */
        Eigen::Vector3d ctrl = Eigen::Vector3d::Zero();
        if(path.empty())
        {
            const double yaw = angle(orientation - robot->yaw());
            ctrl.z() = std::copysign(std::min(std::fabs(yaw) / time, 2 * vm), yaw);
            return ctrl;
        }

        /* Calculate bounded velocity */
        const Eigen::Vector2d diff = path.back() - robot->pos();
        const double distance = diff.norm();
        const double yaw = angle(std::atan2(diff.y(), diff.x()) - robot->yaw());
        ctrl.z() = std::copysign(std::min(std::fabs(yaw) / time, 2 * vm), yaw);
        if(distance <= max_step)
        {
            ctrl.head(2) = diff / time;
            path.pop_back();
        }
        else
            ctrl.head(2) = diff / distance * vm;
        return ctrl;
    }

    std::vector<Eigen::Vector2d> Planner::plan(const Eigen::Vector3d& goal)
    {
        /* ============== Step 1: A-star path searching ============== */

        /* Initialize A-star algorithm */
        cv::Point point = map->index(robot->x(), robot->y());
        cv::Point target = map->index(goal.x(), goal.y());
        std::vector<Eigen::Vector2d> path;
        std::vector<cv::Point> points;
        orientation = goal.z();

        /* Check obstacle */
        Eigen::Vector2d destination = goal.head(2);
        if(map->at(point) <= r) point = bfs(point);
        if(map->at(target) <= r)
        {
            target = bfs(target);
            destination = map->position(target);
        }

        /* Initialize arrays */
        int index = hash(point);
        int n = map->cols() * map->rows();
        std::fill_n(g, n, std::numeric_limits<double>::infinity());
        std::fill_n(visited, n, false);
        std::fill_n(parent, n, -1);
        g[index] = 0;

        /* Push the first point into the queue */
        std::priority_queue<std::pair<double, int>> queue;
        queue.push(std::make_pair(-f(g[index], point, target), index));

        /* A-star main loop */
        while(!queue.empty())
        {
            /* Dequeue a point */
            index = queue.top().second;
            point = decode(index);
            queue.pop();

            /* Check visited */
            if(visited[index])
                continue;
            visited[index] = true; 

            /* If found a path */
            if(point == target)
            {
                do points.push_back(decode(index));
                while((index = parent[index]) != -1);
                std::reverse(points.begin(), points.end());
                break;
            }

            /* Expand the point */
            for(const cv::Point& neighbor: expand(point))
            {
                n = hash(neighbor);
                if(!visited[n] && map->at(neighbor) > r)
                {
                    /* Calculate cost value */
                    const double g0 = f(g[index], point, neighbor);

                    /* Update the point */
                    if(g0 < g[n])
                    {
                        g[n] = g0;
                        parent[n] = index;
                        queue.push(std::make_pair(-f(g0, neighbor, target), n));
                    }
                }
            }
        }

        /* Check size of the path */
        n = points.size();
        if(n <= 1)
            return path;

        /* ============== Step 2: Path pruning ============== */

        /* Get keypoints */
        std::vector<int> keypoints;
        keypoints.push_back(0);
        if(n > 3)
        {
            cv::Point d[2] = {points[1] - points[0], points[2] - points[1]};
            for(int p = 2; ++p <= n; d[p & 1] = points[p] - points[p - 1])
                if(d[0].x * d[1].y - d[0].y * d[1].x)
                    keypoints.push_back(p - 2);
        }
        keypoints.push_back(n - 1);
        n = keypoints.size();

        /* Construct a graph */
        Eigen::MatrixXd graph = -Eigen::MatrixXd::Ones(n, n);
        for(int u = 0; u < n; u++)
            for(int v = u + 1; v < n; v++)
            {
                *visited = true;
                cv::LineIterator line = map->line(
                    points[keypoints[u]], points[keypoints[v]]
                );
                for(int p = line.count; p && *visited; --p)
                    if(map->at(line++.pos()) <= r)
                        *visited = false;
                if(*visited)
                    graph(u, v) = std::hypot(
                        points[keypoints[u]].x - points[keypoints[v]].x,
                        points[keypoints[u]].y - points[keypoints[v]].y
                    );
            }
        
        /* Initialize arrays of Dijkstra's algorithm */
        std::fill_n(g, n, std::numeric_limits<double>::infinity());
        std::fill_n(visited, n, false);
        std::fill_n(parent, n, -1);
        std::vector<int> indexes;

        /* Initialize priority queue */
        queue = std::priority_queue<std::pair<double, int>>();
        queue.push(std::make_pair(*g = 0, 0));

        /* Run Dijkstra's algorithm */
        while(!queue.empty())
        {
            /* Dequeue a point */
            int u = queue.top().second;
            visited[u] = true;
            queue.pop();

            /* If found a path */
            if(u == n - 1)
            {
                do indexes.push_back(u);
                while((u = parent[u]) != -1);
                std::reverse(indexes.begin(), indexes.end());
                break;
            }

            /* Expand the point */
            for(int v = u + 1; v < n; v++)
                if(!visited[v] && graph(u, v) > 0)
                {
                    const double g0 = g[u] + graph(u, v);
                    if(g0 < g[v])
                    {
                        g[v] = g0;
                        parent[v] = u;
                        queue.push(std::make_pair(-g0, v));
                    }
                }
        }

        /* Sample points evenly spaced along the path */
        n = indexes.size();
        if(n <= 1)
            return path;

        const double step = vm * time;
        double accumulated = 0;
        Eigen::Vector2d p1 = robot->pos();
        path.push_back(p1);
        for(index = 1; index < n; index++)
        {
            Eigen::Vector2d p2 = map->position(points[keypoints[indexes[index]]]);
            double distance = (p2 - p1).norm();
            while(accumulated + distance >= step && distance > 1e-6)
            {
                const double ratio = (step - accumulated) / distance;
                p1 = (1 - ratio) * p1 + ratio * p2;
                path.push_back(p1);
                accumulated = 0;
                distance = (p2 - p1).norm();
            }
            accumulated += distance;
            p1 = p2;
        }
        if((path.back() - destination).norm() > step * 0.25)
            path.push_back(destination);
        
        /* ============== Step 3: Parameterized as B-spline ============== */
        n = path.size();
        Eigen::MatrixX2d pts = Eigen::MatrixX2d::Zero(n + 4, 2);
        pts.topRows(n) = Eigen::Map<
            Eigen::Matrix<double, -1, 2, Eigen::RowMajor>
        >(reinterpret_cast<double*>(path.data()), n, 2);
        Eigen::MatrixXd c = Eigen::MatrixXd::Zero(n + 4, n + 2);
        for(int p = 0; p < 3; p++)
            c.diagonal(p).head(n).setConstant(cp[p]);
        c.block(n, 0, 1, 3) = cv.transpose();
        c.block(n + 2, 0, 1, 3) = ca.transpose();
        c.block(n + 1, n - 1, 1, 3) = cv.transpose();
        c.block(n + 3, n - 1, 1, 3) = ca.transpose();
        Eigen::Matrix2Xd ctrl = c.colPivHouseholderQr().solve(pts).transpose();

        /* ============== Step 4: Trajectory optimization ============== */
        if(ctrl.cols() > 6)
        {
            /* Prepare intermediate variables */
            const int num = ctrl.size();
            Eigen::VectorXd grad(num), x0(num), g0(num);
            Eigen::VectorXd x = Eigen::Map<Eigen::VectorXd>(ctrl.data(), num);

            /* Initialize the limited memory */
            limit.setZero(); memory.setZero();
            Eigen::MatrixXd s = Eigen::MatrixXd::Zero(num, mem);
            Eigen::MatrixXd y = Eigen::MatrixXd::Zero(num, mem);

            /* Evaluate the function value and its gradient */
            double fx = pf.x() = cost(x, grad); 
            Eigen::VectorXd d = -grad;
            if(!convergance(x, grad))
            {
                int iter = 1, end = 0, bound = 0;
                double step = 1. / d.norm();
                while(true)
                {
                    /* Store the current position and gradient vectors */
                    x0 = x; g0 = grad;

                    /* Check step length */
                    if(step >= steps) step = steps * 0.5;

                    /* Lewis-Overton line search */
                    const double gd = g0.dot(d);
                    bool search = (gd <= 0);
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
                            fx = cost(x = x0 + step * d, grad);
                            if(std::isinf(fx) || std::isnan(fx))
                            {
                                search = false; break;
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
                                search = false; break;
                            }
                            if(ac && (max - min) < max * 1e-16)
                            {
                                search = false; break;
                            }

                            /* Update step */
                            if(ac)
                                step = (min + max) / 2;
                            else 
                                step *= 2;
                            if(step < 1. / steps)
                            {
                                search = false;
                                break;
                            }
                            if(step > steps)
                            {
                                if(touched) 
                                {
                                    search = false;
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
                    if(convergance(x, grad))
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
            ctrl = Eigen::Map<Eigen::Matrix2Xd>(x.data(), 2, num >> 1);
        }
        Eigen::Map<Eigen::Matrix2Xd>(path.front().data(), 2, n) = (
            ctrl.leftCols(n) + 
            ctrl.rightCols(n) +
            ctrl.middleCols(1, n) * 4
        ) / 6.;
        return path;
    }

    cv::Point Planner::bfs(const cv::Point& start)
    {
        /* Initialize arrays */
        int index = map->cols() * map->rows();
        std::fill_n(visited, index, false);

        /* Push the first point into the queue */
        std::queue<int> queue;
        index = hash(start);
        queue.push(index);
        visited[index] = true;

        /* Main loop */
        while(!queue.empty())
        {
            /* Dequeue a point */
            index = queue.front(); queue.pop();
            
            /* Expand the point */
            for(const cv::Point& point: expand(decode(index)))
            {
                const int idx = hash(point);
                if(!visited[idx])
                {
                    if(map->at(point) > r)
                        return point;
                    visited[idx] = true;
                    queue.push(idx);
                }
            }
        }
        return start;
    }

    std::vector<cv::Point> Planner::expand(const cv::Point& point)
    {
        std::vector<cv::Point> points;
        for(int dx = -1; dx <= 1; dx++)
        {
            int x = point.x + dx;
            if(x >= 0 && x < map->cols())
                for(int dy = -1; dy <= 1; dy++)
                {
                    int y = point.y + dy;
                    if(y >= 0 && y < map->rows() && (dx || dy))
                        points.emplace_back(x, y);
                }
        }
        return points;
    }

    double Planner::cost(const Eigen::VectorXd& var, Eigen::VectorXd& grad)
    {
        /* Initialize */
        grad.setZero();
        Eigen::Vector2d gd;
        int n = var.size() >> 1;
        Eigen::Map<Eigen::Matrix2Xd> gradient(grad.data(), 2, n);
        Eigen::Map<const Eigen::Matrix2Xd> ctrl(var.data(), 2, n);

        /* Calculate velocity and acceleration */
        --n; Eigen::Matrix2Xd vel = ctrl.rightCols(n) - ctrl.leftCols(n);
        --n; Eigen::Matrix2Xd acc = vel.rightCols(n) - vel.leftCols(n);
        
        /* Calculate smoothness cost */
        double value = acc.squaredNorm();
        gradient.leftCols(n) += 2 * acc;
        gradient.rightCols(n) += 2 * acc;
        gradient.middleCols(1, n) -= 4 * acc;

        /* Calculate acceleration cost */
        const double t4 = ca.x() * ca.x();
        for(int t = 0; t < n; t++)
            if((*g = acc.col(t).squaredNorm() * t4 - am * am) > 0)
            {
                value += *g;
                gd = acc.col(t) * t4;
                gradient.col(t) += gd;
                gradient.col(t + 2) += gd;
                gradient.col(t + 1) -= 2 * gd;
            }

        /* Calculate velocity cost */
        ++n;
        for(int t = 0; t < n; t++)
            if((*g = vel.col(t).squaredNorm() * ca.x() - vm * vm) > 0)
            {
                value += *g;
                gd = vel.col(t) * ca.x();
                gradient.col(t) -= gd;
                gradient.col(t + 1) += gd;
            }

        /* Calculate safety cost */
        n -= 2;
        for(int t = 3; t < n; t++)
        {
            /* Linear interpolation */
            gd = map->index(ctrl.col(t));
            const cv::Point p11(gd.x(), gd.y());
            const cv::Point p22(p11.x + 1, p11.y + 1);
            const cv::Point p12(p11.x, p22.y), p21(p22.x, p11.y);
            const double u = gd.x() - p11.x, v = gd.y() - p11.y;
            const double u_ = 1 - u, v_ = 1 - v;
            *g = u * v * map->at(p22)
               + u * v_ * map->at(p21)
               + u_ * v * map->at(p12)
               + u_ * v_ * map->at(p11);

            /* Calculate gradient */
            if((*g = r - *g) > 0)
            {
                value += lambda ** g ** g;
                grad[t * 2] += 2 * lambda ** g * (
                    + v * map->at(p12) + v_ * map->at(p11)
                    - v * map->at(p22) - v_ * map->at(p21)
                );
                grad[t * 2 + 1] += 2 * lambda ** g * (
                    + u * map->at(p21) + u_ * map->at(p11)
                    - u * map->at(p22) - u_ * map->at(p12)
                );
            }
        }

        grad.head(6).setZero();
        grad.tail(6).setZero();
        return value;
    }
}
