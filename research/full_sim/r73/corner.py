"""A single-step kinematic check on the logged 72008 transition at 140.35 s.
No new planner or closed-loop replay. Same previous command, same measured pose and target."""
from focus import *
rows=[]
for r in [1,2]:
 p=path('S71',72008,r);t=pd.read_csv(p/'trace.csv')
 raw=np.fromfile(p/'ms.csv.bin','<f8').reshape(-1,53)
 body=np.fromfile(p/'ms.csv.body','<f8').reshape(-1,38)[:,3:].reshape(-1,7,5)
 plan=raw[:,18:].reshape(-1,7,5)
 k=np.rint((raw[:,0]-t.stamp[0])*20).astype(int)
 i=int(round(140.35*20))
 if not np.any(k==i) or not np.any(k==i-4):continue
 j=np.where(k==i)[0][0];pre=np.where(k==i-4)[0][0]
 walls=np.loadtxt(o/'inputs/72008.txt')
 st=t.iloc[i];lag=detect(p)
 delay=lag.loc[np.abs(lag.pred-raw[j,0])<1.e-6,'delayMS']
 if not len(delay) or not 0<=delay.iloc[0]<=50:continue
 delay=delay.iloc[0]
 z=pd.read_csv(p/'planning.csv')
 for typ,cmd in [('plannedSecond',plan[pre,2,3:]),('seed',body[j,1,3:]),('optimized',plan[j,1,3:])]:
  v,d=cmd
  pos=np.array([st.x,st.y,st.yaw])
  pts=[pos.copy()]
  for step in range(40):
   speed,steer=(st.v,st.steer) if step<round(delay/5) else (v,d)
   w=speed*np.tan(steer)/.65; a=pos[2]
   pos+=np.r_[.005*(speed*np.cos(a)-.325*w*np.sin(a)),.005*(speed*np.sin(a)+.325*w*np.cos(a)),2*np.arctan(.0025*w)]
   if step%10==9:pts.append(pos.copy())
  part=t.iloc[i:i+5].copy();part[['x','y','yaw']]=np.array(pts)
  gap,wall,oc,_=geometry(part,walls)
  q=t[['qx','qy']].values[i+4]
  xy=raw[j,4:18].reshape(7,2)[1]
  rows.append(dict(repeat=r,command=typ,prevV=st.v,prevD=np.degrees(st.steer),v=v,deg=np.degrees(d),iters=z.iters.iloc[j],delayMS=delay,forecastAngle=abs(angle(pos[:2],pos[2],xy)),trueAngle=abs(angle(pos[:2],pos[2],q)),actualAngle=t.angle_deg[i+4],gapMin=gap.min(),wallMin=wall.min(),occluded=int(oc.sum())))
d=pd.DataFrame(rows);save(d,'corner')
print(d.round(3).to_string(index=False))
