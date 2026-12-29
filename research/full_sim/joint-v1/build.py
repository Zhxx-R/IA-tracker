from pathlib import Path
import os,shlex,subprocess,shutil
from concurrent.futures import ThreadPoolExecutor
o=Path(__file__).resolve().parent
os.chdir(o)
i=o/'inputs'
c=o/'current'
def compile(src):
 obj='gen/'+src.stem+'.o'
 args=['g++','-O3','-std=c++14','-fopenmp','-DROS_PACKAGE_NAME="ia_tracker"','-DROSCONSOLE_BACKEND_LOG4CXX','-DROS_BUILD_SHARED_LIBS=1','-Icurrent/include','-Iinputs','-I/opt/ros/noetic/include','-I/opt/ros/noetic/include/xmlrpcpp','-isystem','/usr/include/opencv4','-c',str(src),'-o',obj]
 subprocess.run(args,check=True)
 return obj
files=[c/'src/tracking.cpp']+[c/f'src/tracking/{k}.cpp' for k in ['mpc','map','astar']]
with ThreadPoolExecutor(4) as pool:objs=list(pool.map(compile,files))
for k in ['tracking']:
 l=shlex.split((i/(k+'.link')).read_text())
 output=('current-build/devel/' if k=='tracking' else '')+'lib/ia_tracker/'+k
 subprocess.run(['g++','-O3','-rdynamic']+(objs if k=='tracking' else [objs[1]])+['-o',output]+l[l.index('-o')+2:],check=True)
