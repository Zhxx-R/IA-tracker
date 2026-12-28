from pathlib import Path
import os,shlex,subprocess,shutil
from concurrent.futures import ThreadPoolExecutor
o=Path(__file__).resolve().parent
os.chdir(o)
i=o/'inputs'
c=o/'current'
shutil.copytree('base',c,dirs_exist_ok=True)
p=c/'include/tracking/map.hpp'
s=p.read_text();k=s.index('            double interpolate(')
p.write_text(s[:k]+(i/'field.inc').read_text()+s[k:])
p=c/'include/tracking/paper.hpp'
s=p.read_text().replace('bool rect=false,mapped=false;', 'bool rect=false,mapped=false;\n    bool directional=false; V revision[6];')
k=s.index('const double e=sightClearance-map.interpolate(c+(1-t)*r,normal,true);',s.index('double evaluateR30'))
j=s.index('\n',s.index('if(e>0.)',k))
s=s[:k]+'if(directional){\n                        '+(i/'ray.inc').read_text().replace('delta69[j]','revision[j]')+'                        } else {\n                        '+s[k:j]+'\n                        }'+s[j:]
p.write_text(s)
p=c/'src/tracking.cpp'
s=p.read_text()
def edit(a,b):
 global s
 assert s.count(a)==1,a
 s=s.replace(a,b)
edit('    /* Pose subscriber */','''    double poseStamp73=0., mapRx73=0., historyStamp=-1.;
    Eigen::Matrix<double,2,7> history73[2];
    int sequence=0;
    std::string sightMode;
    nh.param<std::string>("paper/sight_mode",sightMode,"A0");
    if(sightMode!="A0" && sightMode!="S71" && sightMode!="B1")return 73;
    mpc.objective.directional=(sightMode=="S71");
    if(sightMode=="B1")mpc.objective.sightClearance=.30;
    ROS_INFO("R73 sight=%s G3-tail=%d B7=%d M3=%d",sightMode.c_str(),int(planner.vis.mode==ia::Guide::Tail),b7,mpc.objective.terminalClearance);
    /* Pose subscriber */''')
edit('[&robot, &signal, &node]', '[&robot, &signal, &node, &poseStamp73]')
edit('            robot.set(', '            poseStamp73=msg->header.stamp.toSec();\n            robot.set(')
edit('&mapMs, &robot, localRadius','&mapMs, &robot, localRadius, &mapRx73')
edit('const auto mapStart =','mapRx73=ros::Time::now().toSec();\n        const auto mapStart =')
edit('&mapMs, multi, terminalRange','&mapMs, multi, terminalRange, &sequence,&history73,&historyStamp,&poseStamp73,&mapRx73')
edit('            CallbackTime timer(', '            const double lastStart73=ros::Time::now().toSec();\n            CallbackTime timer(')
edit('            mpc.set(initial, target.rightCols(mpc.n));',(o/'update.inc').read_text()+'            mpc.set(initial, target.rightCols(mpc.n));')
edit('            // stamp, solve count', (o/'probe.inc').read_text()+'            // stamp, solve count')
p.write_text(s)
p=o/'gen/prediction.cpp'
s=(i/'prediction.cpp').read_text()
edit('pose.header = msg->header;', 'pose.header = msg->header;\n                pose.pose.orientation=msg->pose.orientation;')
p.write_text(s)
def compile(src):
 obj='gen/'+src.stem+'.o'
 args=['g++','-O3','-std=c++14','-fopenmp','-DROS_PACKAGE_NAME="ia_tracker"','-DROSCONSOLE_BACKEND_LOG4CXX','-DROS_BUILD_SHARED_LIBS=1','-Icurrent/include','-Iinputs','-I/opt/ros/noetic/include','-I/opt/ros/noetic/include/xmlrpcpp','-isystem','/usr/include/opencv4','-c',str(src),'-o',obj]
 subprocess.run(args,check=True)
 return obj
files=[c/'src/tracking.cpp',o/'gen/prediction.cpp']+[c/f'src/tracking/{k}.cpp' for k in ['mpc','map','astar']]
with ThreadPoolExecutor(4) as pool:objs=list(pool.map(compile,files))
for k in ['tracking','prediction']:
 l=shlex.split((i/(k+'.link')).read_text())
 output=('current-build/devel/' if k=='tracking' else '')+'lib/ia_tracker/'+k
 subprocess.run(['g++','-O3','-rdynamic']+([objs[0]]+objs[2:] if k=='tracking' else [objs[1]])+['-o',output]+l[l.index('-o')+2:],check=True)
