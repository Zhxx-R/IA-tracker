"""Audit braking at the grid edge separately from physical obstacles and LOS."""
import sys, json
sys.path.insert(0,sys.argv[1])
from score import *
meta=json.loads((o/'maps/index.json').read_text())
rows=[]
for p in sorted((o/'runs').rglob('elapsed.txt')):
 d=p.parent
 _,s,_,r=d.name.split('_')
 g=meta[s];lo=np.array(g['originCentre']);hi=lo+(g['width']-1)*.05
 t=pd.read_csv(d/'trace.csv')
 b=pd.read_csv(d/'planning.csv.brake')
 cmd=np.loadtxt(d/'ms.csv.cmd')
 assert len(b)==len(cmd)
 a=t.yaw.to_numpy()
 c=np.abs(np.cos(a));u=np.abs(np.sin(a))
 # boxBlocked includes half a cell of expansion plus half-cell margin
 xy=t[['x','y']].to_numpy()
 gap=(np.minimum(xy-lo,hi-xy)-np.c_[.5*c+.4*u,.5*u+.4*c]-.05).min(1)
 # Pair each published command with the preceding truth sample.
 tc=cmd[:,0]-t.stamp.iloc[0]
 idx=np.searchsorted(t.stamp,cmd[:,0],side='right')-1
 mask=(b.trigger.values>0)&(idx>=0)
 guards=idx[mask]
 wall=geometry(t,np.loadtxt(o/f'inputs/{s}.txt'))[1]
 def min_or_nan(x):
  return x.min() if len(x) else np.nan
 h=(t.stamp-t.stamp.iloc[0]).between(90.,97.)
 rows.append(dict(seed=int(s),repeat=int(r),method=d.relative_to(o/'runs').parts[0],
  sideM=g['width']*.05,minBoxGridGap=gap.min(),guard=len(guards),firstGuard=min_or_nan(tc[mask]),
  minWallGapAtGuard=min_or_nan(wall[guards]),minGridGapAtGuard=min_or_nan(gap[guards]),
  guards90to97=((tc>=90)&(tc<=97)&mask).sum(),minX90to97=xy[h,0].min(),
  minWallGap90to97=wall[h].min(),lost90to97=t.lost[h].sum()/20))
save(pd.DataFrame(rows),'grid_edge')
