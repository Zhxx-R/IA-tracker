// Gazebo Classic experiment. A dynamic box under planar velocity control.
// Kinematic reference target. No target future or global map goes to ROS.
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/Contact.hh>
#include <gazebo/common/Events.hh>
#include <ros/ros.h>
#include <rosgraph_msgs/Clock.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <fstream>
#include <iomanip>
#include <cmath>

namespace gazebo {
using V=ignition::math::Vector3d;
struct Sample {double x,y,a;};
class Sim: public WorldPlugin {
    physics::WorldPtr world;
    physics::ModelPtr car, target;
    physics::RayShapePtr ray;
    event::ConnectionPtr conn;
    std::unique_ptr<ros::NodeHandle> node;
    ros::Publisher pose,detector,laser,clock;
    ros::Subscriber control;
    std::string root;
    std::ofstream trace;
    std::vector<Sample> path;
    int k=0, hits=0, touch=0, commands=0;
    bool seen=false,done=false;
    double v=0,d=0;
    double cast(double x,double y,double a,double length,double z){
        ray->SetPoints(V(x,y,z),V(x+length*std::cos(a),y+length*std::sin(a),z));
        double dist;std::string name;
        ray->GetIntersection(dist,name);
        return name.empty()?INFINITY:dist;
    }
    geometry_msgs::PoseStamped message(double x,double y,double a,ros::Time stamp){
        geometry_msgs::PoseStamped p;
        p.header.frame_id="world";p.header.stamp=stamp;
        p.pose.position.x=x;p.pose.position.y=y;
        p.pose.orientation.z=std::sin(.5*a);p.pose.orientation.w=std::cos(.5*a);
        return p;
    }
    void tick(){
        if(done)return;
        auto now=world->SimTime();
        ros::Time stamp(now.sec,now.nsec);
        rosgraph_msgs::Clock msg;msg.clock=stamp;clock.publish(msg);
        ros::Time::setNow(stamp);
        const int it=int(std::llround(now.Double()/.005));
        // Warm up ROS handshakes, only start if all sensor streams are connected.
        if(it<200 || (k==0 && (pose.getNumSubscribers()<2 || detector.getNumSubscribers()<2 ||
           !laser.getNumSubscribers() || !control.getNumPublishers()))){ros::spinOnce();return;}
        auto cm=world->Physics()->GetContactManager();
        for(unsigned j=0;j<cm->GetContactCount();j++){
            auto t=cm->GetContact(j);
            auto l=t->collision1->GetModel()->GetName(), r=t->collision2->GetModel()->GetName();
            if(r=="tracker")std::swap(l,r);
            if(l=="tracker"){if(r=="target")touch=1;else hits=1;}
        }
        int index=k/10;
        const auto &q=path[index],&prev=path[std::max(0,index-1)];
        double b=.1*(k%10+1);
        target->SetWorldPose({prev.x+b*(q.x-prev.x),prev.y+b*(q.y-prev.y),.3,0,0,
                              prev.a+b*std::remainder(q.a-prev.a,2*M_PI)});
        auto p=car->WorldPose();
        double x=p.Pos().X(),y=p.Pos().Y(),a=p.Rot().Yaw();
        // Planar vehicle. Suppress out-of-plane motion after impacts while
        // retaining the ODE-resolved horizontal pose and heading.
        if(std::abs(p.Pos().Z()-.3)>1e-9 || std::abs(p.Rot().Roll())>1e-9 ||
           std::abs(p.Rot().Pitch())>1e-9){
            p=ignition::math::Pose3d(x,y,.3,0,0,a);
            car->SetWorldPose(p);
        }
        if(k%10==9){
            const double theta=std::atan2(q.y-y,q.x-x), dist=std::hypot(q.y-y,q.x-x);
            const double angle=std::abs(std::remainder(theta-a,2*M_PI))*180./M_PI;
            bool occ=cast(x,y,theta,dist,.74)<dist-1e-7;
            bool lost=occ || angle>=58.75 || dist>5.;
            pose.publish(message(x,y,a,stamp));
            seen|=!lost;
            int returns=0;
            if(index%2==1){
                auto obs=message(q.x,q.y,q.a,stamp);
                obs.pose.position.z=seen?0:100;
                detector.publish(obs);
                seen=false;
                sensor_msgs::LaserScan scan;
                scan.header.frame_id="tracker";scan.header.stamp=stamp;
                scan.angle_max=2*M_PI;scan.angle_increment=2*M_PI/720;
                scan.range_max=30;scan.ranges.resize(720);
                for(int j=0;j<720;j++){
                    double r=cast(x,y,a+j*(2*M_PI/720),30.,.6);
                    scan.ranges[j]=r;returns+=std::isfinite(r);
                }
                laser.publish(scan);
            }
            trace<<x<<','<<y<<','<<a<<','<<q.x<<','<<q.y<<','<<q.a<<','<<v<<','<<d<<','
                 <<angle<<','<<dist<<','<<occ<<','<<(angle>=58.75)<<','<<(dist>5.)<<','<<lost
                 <<','<<hits<<','<<touch<<','<<commands<<','<<returns<<','<<stamp.toSec()<<','
                 <<p.Pos().Z()<<','<<p.Rot().Roll()<<','<<p.Rot().Pitch()<<std::endl;
            hits=touch=0;
        }
        // Angular.z is a front wheel angle. Convert the rear axle bicycle
        // command to the twist of the body centre. ODE resolves contacts.
        ros::spinOnce();
        double omega=v*std::tan(d)/.65;
        car->SetLinearVel(V(v*std::cos(a)-.325*omega*std::sin(a),
                            v*std::sin(a)+.325*omega*std::cos(a),0));
        car->SetAngularVel(V(0,0,omega));
        if(++k==int(path.size())*10){
            done=true; trace.close();std::ofstream(root+"/complete")<<k<<"\n";
            world->SetPaused(true);
        }
    }
public:
    void Load(physics::WorldPtr w,sdf::ElementPtr) override {
        world=w;car=w->ModelByName("tracker");target=w->ModelByName("target");
        w->Physics()->GetContactManager()->SetNeverDropContacts(true);
        ray=boost::dynamic_pointer_cast<physics::RayShape>(
            w->Physics()->CreateShape("ray",physics::CollisionPtr()));
        int argc=0;char** argv=nullptr;
        ros::init(argc,argv,"replay",ros::init_options::NoSigintHandler);
        node.reset(new ros::NodeHandle);
        pose=node->advertise<geometry_msgs::PoseStamped>("/pose",1);
        detector=node->advertise<geometry_msgs::PoseStamped>("/target",1);
        laser=node->advertise<sensor_msgs::LaserScan>("/scan",1);
        clock=node->advertise<rosgraph_msgs::Clock>("/clock",2);
        control=node->subscribe<geometry_msgs::Twist>("/cmd_vel",1,[this](const geometry_msgs::Twist::ConstPtr& m){
            v=m->linear.x;d=m->angular.z; commands++;
        });
        root=std::getenv("IA_DIR");
        std::ifstream f(root+"/target.txt");
        Sample q;
        while(f>>q.x>>q.y>>q.a)path.push_back(q);
        trace.open(root+"/trace.csv");
        trace<<std::setprecision(14)<<"x,y,yaw,qx,qy,qyaw,v,steer,angle_deg,dist_m,occ,fov,range,lost,contact_wall,contact_target,commands,returns,stamp,z,roll,pitch\n";
        conn=event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&){tick();});
    }
};
GZ_REGISTER_WORLD_PLUGIN(Sim)
}
