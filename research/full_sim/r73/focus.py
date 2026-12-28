"""Use planned poses, then true target at the same instant, then the real pose.
No future information is sent to the controller."""
from score import *
from latency import detect
focus={2029:[56.95,57.55],72014:[109.55],72008:[140.15,140.55,140.75],72005:[29.55,77.15]}
def angle(x,y,q):
 r=q-x
 return np.angle(np.exp(-1j*y)*complex(*r),deg=True)
def blocked(p,q,walls):
 low=0.;high=1.
 for x,y,X,Y in walls:
  low=0.;high=1.
  for a,b,c,d in [(x,X,p[0],q[0]),(y,Y,p[1],q[1])]:
   if abs(d-c)<1e-12:
    if not a<=c<=b:high=-1.
   else:
    v=(a-c)/(d-c);w=(b-c)/(d-c);low=max(low,min(v,w));high=min(high,max(v,w))
  if low<=high:return 1
 return 0
def evaluate(m,s,r):
 p=path(m,s,r); t=pd.read_csv(p/'trace.csv')
 start=t.stamp.iloc[0]
 a=np.fromfile(p/'ms.csv.bin','<f8').reshape(-1,53);k=np.rint((a[:,0]-start)*20).astype(int)
 q=a[:,4:18].reshape(-1,7,2);u=a[:,18:].reshape(-1,7,5)
 diag=np.loadtxt(p/'sight.csv',delimiter=',')
 bc=pd.read_csv(p/'planning.csv.brake')
 cmd=np.loadtxt(p/'ms.csv.cmd')
 z=detect(p)
 walls=np.loadtxt(o/f'inputs/{s}.txt')
 rows=[]
 for event in focus[s]:
  i=round(event*20)
  gt=t[['qx','qy']].values[i];car=t[['x','y']].values[i]
  for j in range(6,0,-1):
   idx=np.where(k==i-4*j)[0]
   if not len(idx):continue
   n=idx[0];sol=u[n,j];yaw=sol[2]
   c=sol[:2]+.325*np.array([np.cos(yaw),np.sin(yaw)])
   forecast=q[n,j]
   applied=np.flatnonzero((abs(cmd[:,1]-a[n,0])<1e-6)&(cmd[:,2]==1)&(cmd[:,3]==1))
   lag=z.loc[abs(z.pred-a[n,0])<1e-6,'delayMS']
   rows.append(dict(method=m,seed=s,repeat=r,time=k[n]/20,event=event,lead=.2*j,used=int(len(applied)>0),
     brake=int(bc.trigger.iloc[applied[0]]) if len(applied) else None,delay=lag.iloc[0] if len(lag) else None,
     planned=abs(angle(c,yaw,forecast)),trueQ=abs(angle(c,yaw,gt)),actual=t.angle_deg[i],occPred=blocked(c,forecast,walls),occQ=blocked(c,gt,walls),occ=t.occ[i],
     posErr=np.linalg.norm(c-car),yawErr=abs(np.angle(np.exp(1j*(yaw-t.yaw[i])),deg=True)),predErr=np.linalg.norm(gt-forecast),
     requested_v=u[n,1,3],requested_d=np.rad2deg(u[n,1,4]),sol_v=sol[3],sol_d=np.rad2deg(sol[4]),v=t.v[i],steer=np.rad2deg(t.steer[i]),
     shift=diag[n,3],indicator=diag[n,5],minDist=diag[n,6],jump=diag[n,7]))
 return rows
if __name__=='__main__':
 rows=[]
 for m in methods:
  for s in seeds:
   for r in (1,2):
    if (path(m,s,r)/'elapsed.txt').exists():rows+=evaluate(m,s,r)
 save(pd.DataFrame(rows),'focus')
