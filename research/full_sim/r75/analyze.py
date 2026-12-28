import sys
from pathlib import Path
sys.path.insert(0,sys.argv[1])
from score import *
runs=pd.read_csv(out/'runs.csv')
plan=pd.read_csv(out/'plans.csv.gz')
lag=pd.read_csv(out/'lag_fit.csv')
edge=pd.read_csv(out/'grid_edge.csv')
maps=pd.read_csv(out/'map_audit.csv')
assert (maps.sideM==40).all() and (maps.maxDistanceChange==0).all()
assert maps.groupby('seed').sha256.nunique().max()==1
assert not runs.duplicated(['seed','method']).any()
assert (runs['repeat']==1).all()
assert set(runs.seed)<=set(range(72001,72009))
print(len(runs),'complete, min grid gap',edge.minBoxGridGap.min())
ids=runs.groupby('seed').size().loc[lambda a:a==3].index
d=runs[runs.seed.isin(ids)].copy()
records=[]
for r in runs.itertuples():
 p=path(r.method,r.seed,1)
 t=pd.read_csv(p/'trace.csv')
 k=round(20*r.prefix)
 cause='pass' if k>=len(t) else '+'.join(c for c in ['occ','fov','range','contact_target','contact_wall'] if t[c][k])
 a=plan[(plan.method==r.method)&(plan.seed==r.seed)&plan.live]
 raw=np.fromfile(p/'ms.csv.bin').reshape(-1,53)[:,18:].reshape((-1,7,5))
 xy=raw[:,:,:2]+.325*np.stack([np.cos(raw[:,:,2]),np.sin(raw[:,:,2])],axis=2)
 gap=np.minimum(xy+20,19.95-xy).min()
 records.append(dict(seed=r.seed,method=r.method,first=cause,planCenterGap=gap,preActive=(a.active>1e-7).sum(),preOcc=t.occ[:r.until].sum()/20,preFov=t.fov[:r.until].sum()/20,angle95=np.percentile(t.angle_deg[:r.until],95),preRange=t.range[:r.until].sum()/20))
v=runs.merge(pd.DataFrame(records)).merge(edge).sort_values(['seed','method'])
save(v,'detail')
z=v[v.seed.isin(ids)]
print(z['seed method strict safe prefix first hit guard plan95'.split()].round(3).to_string(index=False))
rows=[];pair=[];omit=[]
for m in methods:
 a=z[z.method==m]
 q=plan[(plan.method==m)&(plan.seed.isin(ids))&plan.live]
 l=lag[(lag.method==m)&(lag.seed.isin(ids))&(lag.error<1e-5)]
 rows.append(dict(method=m,n=len(a),passed=a.strict.sum(),safeS=a.safe.sum(),pct=a.safe.mean()/1.866,first=a.prefix.mean(),
 lost=a.preLoss.sum(),contacts=a.hit.sum(),target=(a.ode_target_ticks>0).sum(),wall=(a.ode_wall_ticks>0).sum(),delay95=pct(l.delayMS),delayMax=l.delayMS.max(),p50iter=q.iters.median(),**timed(q)))
 if m=='S71':continue
 for seed in ids:
  s=z[z.seed==seed].set_index('method')
  pair.append(dict(seed=seed,ref=m,**{k:round(s.at['S71',k]-s.at[m,k],6) for k in ['strict','safe','prefix','preLoss','hit','plan95']}))
 for omitseed in ids:
  c=z[z.seed!=omitseed].groupby('method').agg({'strict':'sum','safe':'mean','prefix':'mean','hit':'sum'})
  delta=c.loc['S71']-c.loc[m]
  omit.append(dict(seed=omitseed,ref=m,strict=delta.strict,pct=delta.safe/1.866,first=delta.prefix,hit=delta.hit))
save(pd.DataFrame(rows),'totals');save(pd.DataFrame(pair),'deltas');save(pd.DataFrame(omit),'omit')
print(pd.DataFrame(rows)['method n passed safeS pct first contacts target wall plan50 plan95 solve95 delay95'.split()].round(4).to_string(index=False))
print('min plan centre clearance to edge',v.planCenterGap.min(),'m')
# Post-hoc readings of the two gains in strict passage and the one regression vs A0.
angles=[]
for s,lo,hi in [(72002,71,75),(72007,177,182),(72008,138,142)]:
 for m in methods:
  if s not in ids:continue
  t=pd.read_csv(path(m,s,1)/'trace.csv')
  x=t.iloc[lo*20:hi*20+1]
  a=plan[(plan.method==m)&(plan.seed==s)&(plan.time>=lo-1.2)&(plan.time<=hi)]
  angles.append(dict(seed=s,method=m,lo=lo,hi=hi,peak=x.angle_deg.max(),lost=x.lost.sum()/20,occ=x.occ.sum()/20,activeInLead=((a.active>1e-7)&a.used).sum(),peakRevision=a.rev.max()))
save(pd.DataFrame(angles),'angles')
