/* @author: YueLin */

#include <array>
#include <map>
#include <queue>
#include <limits>
#include <utility>

#include "tracking/astar.hpp"
#include "tracking/footprint.hpp"

namespace ia
{
    HybridAStar::HybridAStar(Map* world, Model model, AStarConfig config):
        car(model), map(world),
        size(0), angles(config.angles), 
        dv(model.vel / config.samples),
        da(deg2rad * model.psi / config.samples),
        dt(config.dt), epsilon(config.epsilon),
        radius(std::tan(deg2rad * model.psi) / model.wheelbase), td(config.td) 
    {}

    namespace {
        Eigen::Vector2d bounded(const Car& car, double dt, const Eigen::Vector2d& last,
                                const Eigen::Vector2d& desired)
        {
            const Eigen::Vector2d rate = dt * car.limit.tail<2>();
            const Eigen::Vector2d limit = car.limit.head<2>();
            return desired.cwiseMin(last+rate).cwiseMax(last-rate).cwiseMin(limit).cwiseMax(-limit);
        }

        // A zero initial guess cannot stop or straighten the car instantly.
        // Both search and reuse check the motion implied by output rate limits.
        bool zeroTail(const Map& map, Car& robot, Eigen::Vector2d prev, int count, double dt)
        {
            for(int j=0;j<count;++j) {
                prev=bounded(robot,dt,prev,Eigen::Vector2d::Zero());
                if(!Footprint::advance(map,robot,prev,dt)) return false;
                if(prev.isZero(0.)) break;
            }
            return true;
        }
    }

    void HybridAStar::zeroPad(Eigen::MatrixXd& seed, int horizon) const
    {
        const int count=seed.cols();
        if(count>horizon) return;
        Car tail=car;
        tail.set(seed.col(count-1).head<3>());
        const int sub=std::max(1,int(std::round(dt/.05)));
        seed.conservativeResize(Eigen::NoChange,horizon+1);
        for(int j=count;j<=horizon;++j) {
            const auto u=bounded(tail,dt,seed.col(j-1).tail<2>(),Eigen::Vector2d::Zero());
            for(int i=0;i<sub;++i) tail.set(tail.step(dt/sub,u));
            seed.col(j)<<tail.state(),u;
        }
    }

    bool HybridAStar::inView(const Car& from, const Eigen::Vector2d& q) const
    {
        // Keep the rear-axle search tolerances. Cast the ray from the camera.
        const Eigen::Vector2d rear=from.state().head<2>(), d=q-rear;
        const Eigen::Vector2d eye=constrained && !rearRay ? Eigen::Vector2d(from.x(),from.y()) : rear;
        return std::abs(d.norm()-td)<epsilon &&
               std::abs(angle(from.yaw()-std::atan2(d.y(),d.x())))<car.fov/2 &&
               map->visible(eye,q);
    }

    bool HybridAStar::reuse(const Eigen::MatrixXd& previous, int consumed,
                            const Eigen::VectorXd& start, const Eigen::Matrix2Xd& targets,
                            Eigen::MatrixXd& seed, bool* safe) const
    {
        if(safe) *safe=false;
        if(consumed<0 || consumed+1>=previous.cols() || targets.cols()<2) return false;
        Car from=car;
        from.set(start.head<3>());
        const int count=std::min<int>(targets.cols(),previous.cols()-consumed);
        seed.resize(5,count);
        seed.col(0)=start;
        for(int j=1;j<count;++j) {
            const int k=consumed+j;
            const auto u=bounded(from,dt,seed.col(j-1).tail<2>(),previous.col(k).tail<2>());
            if(!u.allFinite() || !Footprint::advance(*map,from,u,dt)) return false;
            seed.col(j)<<from.state(),u;
        }
        Car tail=from;
        if(!zeroTail(*map,tail,seed.col(count-1).tail<2>(),targets.cols()-count,dt)) return false;
        if(safe) *safe=true;
        zeroPad(seed,targets.cols()-1);
        const Car& end=vis.sync()?tail:from;
        if(vis.active()){
            Guide::Score score;
            return vis.candidate(*map,end,targets.rightCols<1>(),0.,count>1,score)>0;
        }
        return inView(end,targets.rightCols<1>());
    }

    HybridAStar::SeedSource HybridAStar::initialize(
        Reference& ref, int consumed, const Eigen::VectorXd& start,
        const Eigen::Matrix2Xd& targets, Eigen::MatrixXd& seed, int& goal, int& steps)
    {
        Car origin=car;
        origin.set(start.head<3>());
        vis.prepare(*map,{origin.x(),origin.y()},targets);
        goal=-1;
        steps=0;
        const int horizon=targets.cols()-1;
        if(consumed<0 || ref.cursor+consumed+1>=ref.path.cols()) ref=Reference{};
        else ref.cursor+=consumed;
        bool safe=false;
        if(ref.path.cols()) {
            const bool visible=reuse(ref.path,ref.cursor,start,targets,seed,&safe);
            if(safe) steps=std::min<int>(horizon,ref.path.cols()-1-ref.cursor);
            if(visible) return SeedSource::Reused;
        }

        // A visibility miss requests replanning. It does not invalidate a
        // collision-free prefix. Do not overwrite it until search succeeds.
        Eigen::MatrixXd candidate=track(targets,start,horizon*dt,&goal);
        if(goal<0 && safe) return SeedSource::Retained;
        ref=Reference{};
        if(goal>=0) ref.path=candidate;
        steps=candidate.cols()-1;
        seed=std::move(candidate);
        zeroPad(seed,horizon);
        return goal>=0 ? SeedSource::Searched : SeedSource::Empty;
    }

    void HybridAStar::complete(Eigen::MatrixXd& seed, const Eigen::Matrix2Xd& targets) const
    {
        // One constant-input extension for every length, including a zero-edge
        // result. The root carries the last published command, not a chase guess.
        const int count=seed.cols();
        if(count>=targets.cols()) return;
        Car from=car;
        from.set(seed.col(count-1).head<3>());
        seed.conservativeResize(Eigen::NoChange,targets.cols());
        const int sub=std::max(1,int(std::round(dt/.05)));
        for(int j=count;j<seed.cols();++j) {
            const Eigen::Vector2d u=seed.col(j-1).tail<2>();
            for(int k=0;k<sub;++k) from.set(from.step(dt/sub,u));
            seed.col(j)<<from.state(),u;
        }
    }

    bool HybridAStar::observes(int index, const Eigen::Vector2d& q, double horizon) const
    {
        const auto z=states.col(index);
        Car tail=car;
        tail.set(z.head<3>());
        if(!inView(tail,q)) return false;
        if(!constrained) return true;
        return zeroTail(*map,tail,z.tail<2>(),std::lround((horizon-times[index])/dt),dt);
    }

    Eigen::MatrixXd HybridAStar::pathTo(int index) const
    {
        int length=0;
        for(int i=index;i!=-1;i=parent[i]) ++length;
        Eigen::MatrixXd path(states.rows(),length);
        for(int i=index;i!=-1;i=parent[i]) path.col(--length)=states.col(i);
        return path;
    }

    // Adapt DiffTrack proposal() to the rear-axle coordinates of IA.
    // The heuristic only ranks OPEN. The original visibility and Ackermann
    // motion tests still decide which nodes are admissible.
    bool HybridAStar::propose(const Eigen::Vector2d& q, const Eigen::Vector3d& rear)
    {
        ++proposals;
        const Eigen::Vector2d ray=rear.head<2>()-q;
        const double base=ray.squaredNorm()>1.e-12 ? std::atan2(ray.y(),ray.x()) : rear.z()+PI;
        for(int i=0;i<360;++i) {
            const int offset=(i%2 ? 1 : -1)*((i+1)/2);
            const double theta=base+offset*deg2rad;
            const Eigen::Vector2d p=q+td*Eigen::Vector2d(std::cos(theta),std::sin(theta));
            if(!map->visible(p,q)) continue;
            observation<<p,angle(theta+PI);
            rotations+=(i!=0);
            return true;
        }
        ++skips;
        return false;
    }

    Eigen::MatrixXd HybridAStar::track(const Eigen::Matrix2Xd& targets,
                                       Eigen::VectorXd tracker,
                                       const double timeout, int* matchedStep)
    {
        used=attempts=0; proposals=rotations=skips=0;
        if(matchedStep) *matchedStep = -1;
        if(!targets.cols() || !malloc(tracker.size()))
            return tracker;

        remaining=budget;
        const int last=targets.cols()-1;
        const bool timed=constrained && futureFirst;
        // Reserve expansions for shorter deadlines. Each search gets a
        // share proportional to its depth, plus unused work from prior tries.
        const int totalDepth=std::max(1,last*(last+1)/2);
        for(int k=0;k<=last && (!budget || remaining>0);++k) {
            const int step=futureFirst ? last-k : k;
            arrivalLimit=timed ? std::min(timeout,step*dt) : timeout;
            reserve=0;
            if(timed && budget>1 && step>0)
                reserve=1+(budget-1)*(step*(step-1)/2)/totalDepth;
            vis.k=step;
            ++vis.log.attempts;
            vis.log.guided+=vis.mode!=Guide::F1 && !vis.rays[step].n.isZero(0.);
            bool visible=false;
            Eigen::Vector3d target(targets(0,step),targets(1,step),0.);
            if(guide && !propose(target.head<2>(),tracker.head<3>())) continue;
            ++attempts; Eigen::MatrixXd path = plan(target, tracker, timeout, &visible);
            if(visible) {
                if(matchedStep) *matchedStep=step;
                return path;
            }
        }
        return tracker;
    }

    Eigen::MatrixXd HybridAStar::navigate(const Eigen::Vector3d& target,
                                          Eigen::VectorXd tracker,
                                          const double timeout)
    {
        /* Malloc memory */
        if(!malloc(tracker.size()))
            return tracker;

        remaining=budget;
        reserve=0;
        arrivalLimit=timeout;
        /* Planning */
        bool navigation = true;
        return plan(target, tracker, timeout, &navigation);
    }

    Eigen::MatrixXd HybridAStar::plan(const Eigen::Vector3d& target,
                                      Eigen::VectorXd tracker,
                                      const double timeout,
                                      bool* nav)
    {
        /* Set planning mode */
        const bool visibility = !*nav;
        const bool directed=visibility && guide;
        const Eigen::Vector3d& waypoint=directed ? observation : target;

        /* Initialize the open set and arrays */
        std::priority_queue<std::pair<double, int>> open;
        if(budget) {
            seen.resize(size);
            for(int i : touched) seen[i]=0;
            touched.clear();
        } else {
            std::fill_n(g, size, std::numeric_limits<double>::infinity());
            std::fill_n(closed, size, false);
        }

        // A stationary change of steering or speed changes reachable successors.
        // Use sparse control bins instead of multiplying the full map allocation.
        std::map<std::array<int,3>,int> bins;
        const auto addressOf=[&](const Eigen::VectorXd& z) {
            const int cell=hash(z.head<3>());
            if(!constrained) return cell;
            const std::array<int,3> key{{cell, int(std::round(z[3]/(dt*car.limit[2]))),
                                               int(std::round(z[4]/(dt*car.limit[3])))}};
            return bins.emplace(key,int(bins.size())).first->second;
        };

        /* Set the first state */
        const Eigen::VectorXd trackerStart = tracker;
        int index = addressOf(tracker);
        init(index);
        states.col(index) = tracker;
        parent[index] = -1;
        times[index] = 0; 
        g[index] = 0;

        /* Push the first pose into the open set */
        open.push(std::make_pair(-f(*nav || directed, 0, waypoint, tracker.head(3)), index));

        int best=-1;
        Guide::Score bestScore{};
        /* Main loop */
        while(!open.empty())
        {
            /* Dequeue a state */
            index = open.top().second;
            open.pop();

            /* Check timeout and closed */
            if(times[index] > arrivalLimit+(constrained?1.e-9:0.) || closed[index])
                continue;
            if(budget) {
                if(remaining<=reserve) break;
                --remaining; ++used; ++expanded;
            }
            closed[index] = true;

            /* Check current state */
            tracker = states.col(index);
            if(visibility && (vis.sync() || vis.active())) {
                Car at=car; at.set(tracker.head<3>());
                const int j=std::lround(times[index]/dt);
                const int horizon=std::lround(timeout/dt);
                Eigen::Vector2d cmd=tracker.tail<2>();
                int missed=0;
                // Same zero-seeking bounds and 50 ms substeps as zeroPad.
                // 'at' and 'cmd' are carried through both segments.
                auto advanceTo=[&](int begin,int end){
                    for(int t=begin+1;t<=end;++t){
                        cmd=bounded(at,dt,cmd,Eigen::Vector2d::Zero());
                        if(!Footprint::advance(*map,at,cmd,dt))return false;
                        if(vis.mode==Guide::Path && t<vis.k)missed+=vis.lost(*map,at,t);
                        if(vis.mode!=Guide::Path && cmd.isZero(0.))break;
                    }
                    return true;
                };
                const int match=vis.sync()?vis.k:j;
                if(advanceTo(j,match)){
                    Guide::Score score{};
                    int tier=vis.active()?vis.candidate(*map,at,target.head<2>(),g[index],j>0,score)
                                         :(inView(at,target.head<2>())?2:0);
                    if(tier && advanceTo(match,horizon)){
                        if(vis.mode==Guide::Path && vis.k>1){
                            for(int a=index,t=j;t>0;--t,a=parent[a]){
                                if(t==vis.k)continue;
                                Car point=car;point.set(states.col(a).head<3>());
                                missed+=vis.lost(*map,point,t);
                            }
                            score.loss+=double(missed)/(vis.k-1);
                            if(missed)tier=1;
                        }
                        if(vis.active())++vis.log.candidates;
                        if(tier==2){*nav=true;return pathTo(index);}
                        if(!j)++vis.log.root;
                        if(best<0 || score.better(bestScore,vis.unified())){best=index;bestScore=score;}
                    }
                }
            } else
            *nav = visibility ? observes(index,target.head<2>(),timeout) :
            (
                /* Check distance */
                (tracker.head(2) - target.head(2)).squaredNorm() < epsilon 
                                                                 * epsilon && 

                /* Check angle */
                std::fabs(angle(tracker.z() - target.z())) < car.fov / 2
            );

            if(*nav) return pathTo(index);

            /* Expand states */
            if(constrained && times[index]+dt>arrivalLimit+1.e-9) continue;
            car.set(tracker.head(3));
            const Eigen::Vector2d prev=tracker.tail<2>();
            const double av=constrained?1.:car.limit.x(), aa=constrained?1.:car.limit.y();
            for(double a=aa;a>=-aa;a-=constrained?1.:da)
            for(double v=av;v>=-av;v-=constrained?1.:dv)
            {
                Car robot=car;
                Eigen::Vector2d u(v,a);
                if(constrained) {
                    u=bounded(car,dt,prev,prev+dt*car.limit.tail<2>().cwiseProduct(u));
                    if(!Footprint::advance(*map,robot,u,dt)) continue;
                } else {
                    if(dt*std::abs(v)<map->scale()) continue;
                    robot.set(car.step(dt,u));
                    const Eigen::Matrix2Xd points=robot.convex(nullptr);
                    bool blocked=map->occupied(map->index(robot.x(),robot.y()));
                    for(int p=0;!blocked && p<points.cols();++p)
                        blocked=map->occupied(map->index(points(0,p),points(1,p)));
                    if(blocked) continue;
                }
                tracker<<robot.state(),u;
                const int address=addressOf(tracker);
                if(address>=size) continue;
                init(address);
                if(!closed[address])
                {
                    const double cost = g[index] + dt * (
                        std::fabs(u.x()) + radius * std::fabs(std::tan(u.y())) +
                        car.limit.x() * (u.x() * states.col(index).w() < -1e-10)
                    );
                    if(cost < g[address])
                    {
                        g[address] = cost;
                        parent[address] = index;
                        states.col(address) = tracker;
                        times[address] = times[index] + dt;
                        const double orig=f(!visibility || directed, cost, waypoint, tracker.head(3));
                        const double rank=visibility ? vis.rank(tracker,target.head<2>(),cost,orig) : orig;
                        open.push(std::make_pair(-rank,address));
                    }
                }
            }
        }

        if(best>=0) {
            *nav=true; ++vis.log.backup;
            vis.log.bestMargin=bestScore.m;
            vis.log.bestAngle=bestScore.beta/deg2rad;
            vis.log.wide=vis.log.bestAngle>=45.;
            return pathTo(best);
        }
        return trackerStart;
    }

}
