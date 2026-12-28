"""Estimate target-to-command effect delay from actual Gazebo motion, not a ROS timing stamp."""
from score import *
def detect(p):
 t=pd.read_csv(p/'trace.csv')
 end=np.flatnonzero(np.r_[t.contact_wall.values|t.contact_target.values,1])[0]
 i=np.where(t.commands.diff().values[:end]==1)[0]
 # command strength in linear + yaw-equivalent velocity; exclude unidentifiable changes
 v,w=t.v.values,t.v.values*np.tan(t.steer.values)/.65
 strength=np.hypot(v[i]-v[i-1],.325*(w[i]-w[i-1]))
 i=i[strength>.01]
 cmd=np.loadtxt(p/'ms.csv.cmd')
 # Unique time/command match for a fresh first action (no fallback).
 ix=np.searchsorted(cmd[:,0],t.stamp.values[i]+1e-6)-1
 z=cmd[ix]
 ok=(ix>=0)&(z[:,2]==1)&(z[:,3]==1)&(np.max(abs(z[:,4:]-t[['v','steer']].values[i]),axis=1)<1e-7)&(z[:,0]>=t.stamp.values[i-1]-1e-6)
 i=i[ok];z=z[ok]
 x,y,a=t.x.values,t.y.values,t.yaw.values
 # Fit the switch step among the ten 5 ms physics updates between observed poses.
 h=.005;grid=np.arange(11)
 X=x[i-1,None];Y=y[i-1,None];A=a[i-1,None]
 for k in range(10):
  j=i[:,None]-(k<grid).astype(int)
  X=X+h*(v[j]*np.cos(A)-.325*w[j]*np.sin(A))
  Y=Y+h*(v[j]*np.sin(A)+.325*w[j]*np.cos(A))
  A=A+2*np.arctan(.5*h*w[j])
 error=np.sqrt((X-x[i,None])**2+(Y-y[i,None])**2+(.325*np.angle(np.exp(1j*(A-a[i,None]))))**2)
 k=np.argmin(error,axis=1)
 err=error.min(axis=1)
 at=t.stamp.values[i-1]+k*h
 return pd.DataFrame(dict(time=t.stamp.values[i-1]-t.stamp.iloc[0],cmd=z[:,0],pred=z[:,1],delayMS=np.round((at-z[:,1])*1000,4),error=err))
if __name__=='__main__':
 frames=[]
 for s in seeds:
  for r in [1,2]:
   for m in methods:
    p=path(m,s,r)
    if not (p/'elapsed.txt').exists():continue
    df=detect(p)
    frames.append(df.assign(seed=s,repeat=r,method=m))
 if not frames:sys.exit(0)
 d=pd.concat(frames,ignore_index=True);save(d,'lag_fit')
 if d.empty:sys.exit(0)
 print(d.groupby('method').error.describe().round(7))
 u=d[d.error<1e-5]
 print(u.groupby('method').delayMS.describe(percentiles=[.5,.95,.99]))
 print(pd.crosstab(u.method,u.delayMS).iloc[:,:10])
