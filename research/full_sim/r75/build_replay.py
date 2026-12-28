import os,sys,shlex,subprocess
from pathlib import Path
h=Path(__file__).resolve().parent
p=Path(sys.argv[1]).resolve();o=Path(sys.argv[2]).resolve()
args=shlex.split((p/'inputs/tracking.link').read_text())
subprocess.run(['g++','-O3','-std=c++14','-fopenmp','-Icurrent/include','-Iinputs','-I/opt/ros/noetic/include','-I/opt/ros/noetic/include/xmlrpcpp','-isystem','/usr/include/opencv4',str(h/'replay.cpp'),str(h/'probe.cpp'),'gen/mpc.o','gen/map.o','gen/astar.o','-o',str(o/'replay')]+args[args.index('-o')+2:],cwd=p,check=True)
