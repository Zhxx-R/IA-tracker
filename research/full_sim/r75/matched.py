"""Exact historical inputs and outputs, with no rounding of archived arrays."""
from pathlib import Path
import sys,numpy as np,pandas as pd
d=Path(sys.argv[1])
out=Path(sys.argv[2]);out.mkdir(exist_ok=True,parents=True)
rows=[]
for s in [2029,72005,72008,72014]:
 for m in ['A0','S71','B1']:
  p=d/'runs'/m/'B7/G3-tail/H/future_first'
  def load(r):
   x=p/f'gz_{s}_sum_{r}'
   a=pd.read_csv(x/'planning.csv',float_precision='round_trip')
   y=pd.read_csv(x/'prediction.csv',float_precision='round_trip');y=y.set_index(y.stamp.round(6)).drop(columns='stamp').reindex(a.stamp.round(6))
   b=np.fromfile(x/'ms.csv.body').reshape(-1,38)
   t=np.fromfile(x/'ms.csv.bin').reshape(-1,53)
   lag=np.vstack([np.zeros((2,14)),t[:-2,4:18]])
   diag=np.loadtxt(x/'sight.csv',delimiter=',')
   lag[diag[:,2]<3]=0.
   u=np.c_[b[:,3:],t[:,4:18],y.values[:,4:],lag,y.yaw,diag[:,2]>=3]
   assert np.isfinite(u).all() and u.shape[1]==75
   z=np.c_[u,t[:,18:],a.iters]
   if r==1 and m=='A0' and s==2029:
    z.tofile(out/'source.bin')
   return a,z
  a,u=load(1);b,v=load(2)
  f=pd.DataFrame({'i':np.arange(len(a)),'k':a.stamp}).merge(pd.DataFrame({'j':np.arange(len(b)),'k':b.stamp}),on='k',validate='1:1')
  # Compare the two runs at the same time, including the 35-state seed, q, P2 controls,
  # previous P2 curve used for directional revision, returned trajectory and iteration count.
  good=(u[f.i]==v[f.j]).all(axis=1)
  i,j=f.i[good].values,f.j[good].values
  h=pd.DataFrame(dict(seed=s,method=m,k=f.k[good].values,iters=a.iters.values[i],solve1=a.solve_ms.values[i],solve2=b.solve_ms.values[j],total1=a.total_ms.values[i],total2=b.total_ms.values[j]))
  rows.append(h)
g=pd.concat(rows,ignore_index=True);g['ratio']=g.solve2/g.solve1
g.to_csv(out/'identical.csv',index=False)
print(g.groupby('method').agg({'k':'size','solve1':'median','solve2':'median','ratio':'median'}))
print(g.groupby(['seed','method']).ratio.agg(['size','median']).round(3))
