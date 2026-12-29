from pathlib import Path
import os,time,sys
E=Path(__file__).resolve().parent
root=E
E=root/'validation'
R=E
os.environ['T']=str(root/'native')
sys.path.insert(0,str(root/'runtime'))
import aroll as a,numpy as np,pandas as pd
from multiprocessing import Pool
pred=a.o.bind(a.b,'pred',a.I,a.T,a.T)
nav=a.o.bind(a.b,'nav',a.T,a.T)
guard=a.o.bind(a.b,'guard53',a.T,a.T,a.T)
def load(seed):
 m=R/'maps';q=np.loadtxt(m/f'{seed}.target');a.walls=np.loadtxt(m/f'{seed}.txt')
 a.Q=q[:,:2].copy();a.qt=np.array([np.interp(np.arange(10*len(q)+450)/10,np.arange(len(q)),qq) for qq in a.Q.T]).T.copy()
 a.mode(7);a.o.begin();a.o.restart()
 pred(0,q[0],q[0])
 return q
def scan(k,s,seen):
 a.o.scan(a.walls,len(a.walls),s,a.Q[k],0. if seen else 100.,a.meta,a.cells.ctypes.data)
 a.change(a.meta,a.cells.ctypes.data)
def vis(h):return (h[...,5]>0)&(h[...,6]>0)&(h[...,7]>=0)
setup=a.o.bind(a.b,'setup69',a.I)
record=a.o.bind(a.b,'record69',a.T)
def config(case):
 setup({'joint':2,'split':3}[case])
def run(seed,ms,case):
 out=E/f'logs/{seed}_{ms}_{case}.npz'
 if out.exists():return
 os.chdir(os.environ['T']);config(case)
 timing=[]
 q=load(seed);s=np.zeros(5);used=-1;detect=False;hist=[];log=[];extra=[]
 h=a.sim(0,np.zeros((1,2)),0,s)[:11];hist.append(h.copy())
 for k in range(1,3731,2):
  if k==1:scan(1,s,True)
  else:scan(k-2,prev,seen)
  prev=s.copy();sent=k%4==3;seen=bool(vis(h[-11::10]).any());pt=np.zeros((25,2));pred(int(seen),q[k],pt)
  fr=np.zeros(4);r=np.zeros(10);kind='cache';cpu=0.
  if seen:
   ini=np.zeros((7,5));tic=time.process_time_ns()
   a.front(a.rear(s),pt[::4].copy(),used if detect else -1,ini,fr)
   scores,p=a.decision(pt,ini,int(fr[1]),0);path=p[1]
   cpu=(time.process_time_ns()-tic)/1e6
   diag=np.zeros(35);record(diag);timing.append([k/20,fr[2]*.001,scores[7]*.001,scores[8]*.001,scores[9],cpu,*diag])
   used=0;detect=True;kind='mpc'
   if sent:extra.append(np.r_[k,pt.ravel(),path[1:,3:].ravel(),ini[1:,3:].ravel(),r,fr,cpu])
  cmd=s[3:].copy();b=np.zeros(1)
  if sent:
   if used==6 and detect:
    detect=False;path=np.zeros((7,5));nav(a.rear(s),path);used=0;kind='nav'
   if 0<=used<6:
    used+=1;cmd=np.clip(path[used,3:],s[3:]-[.6,np.pi/20],s[3:]+[.6,np.pi/20])
    cmd=np.clip(cmd,[-1.5,-np.radians(33)],[1.5,np.radians(33)])
    if kind=="mpc" and not case.startswith('TEB'):
     assert abs(cmd-path[used,3:]).max()<1e-6
     cmd=path[used,3:].copy()
    guard(a.rear(s),cmd,b)
    if b[0]:cmd=np.array([np.clip(0,s[3]-.6,s[3]+.6),s[4]])
   else:cmd=np.array([np.clip(0,s[3]-.6,s[3]+.6),s[4]]);kind='stop'
   assert np.all(abs(cmd)<=[1.500001,np.radians(33)+1e-6]) and np.all(abs(cmd-s[3:])<=[.600001,np.pi/20+1e-6])
   log.append([k/20,*s,*cmd,b[0],kind,*fr[:2]])
  h=a.sim(k,cmd[None,:],ms//5 if sent else 0,s)[:21];hist.append(h[1:]);s=np.r_[h[-1,:3],cmd]
  if h[:,3:5].min()<=0:break
 H=np.vstack(hist);assert np.isfinite(H).all();df=pd.DataFrame(log,columns='t x y yaw prev_v prev_d v d brake kind src n'.split());ex=np.array(extra)
 tt=np.array(timing)
 np.savez_compressed(out,H=H,cmd=df.drop(columns='kind').values,kind=df.kind.values.astype('U6'),extra=ex,timing=tt)
 print(time.strftime("%H%M%S"),out.stem,len(H),round(np.quantile(tt[:,1:4].sum(axis=1),.95),3),np.argmax(~vis(H))/200,flush=True)
if __name__=='__main__':
 (E/'logs').mkdir(exist_ok=True)
 tasks=[(seed,ms,case) for seed in range(86001,86006) for ms in [10,20] for case in ['joint','split']]
 with Pool(1,maxtasksperchild=1) as pool:
  pool.starmap(run,tasks,chunksize=1)
