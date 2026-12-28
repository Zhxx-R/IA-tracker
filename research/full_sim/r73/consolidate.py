from score import *
d=pd.read_csv(out/'runs.csv')
p=pd.read_csv(out/'plans.csv.gz')
l=pd.read_csv(out/'lag_fit.csv')
w=pd.read_csv(out/'windows.csv')
smooth=pd.read_csv(out/'smooth.csv')
bucket=[];audit=[]
def fmt(x):
 return str(round(x,3)) if np.isfinite(x) else '—'
for name,ss in [('all',seeds),('turns',seeds[:3]),('edge',[72005])]:
 for m in methods:
  v=d[(d.method==m)&d.seed.isin(ss)]
  if not len(v):continue
  u=p[(p.method==m)&p.seed.isin(ss)&p.live]
  f=l[(l.method==m)&l.seed.isin(ss)&(l.error<1e-5)]
  bucket.append(dict(group=name,method=m,n=len(v),passed=v.strict.sum(),prefix=v.prefix.mean(),goodS=v.safe.sum(),pct=v.safe.mean()/1.866,visible=v.visible_pct.mean(),lost=v.lost_s.sum(),preLoss=v.preLoss.sum(),occ=v.occ_s.sum(),fov=v.fov_s.sum(),contact=v.hit.sum(),wall=(v.ode_wall_ticks>0).sum(),target=(v.ode_target_ticks>0).sum(),guard=v.guard.sum(),maxCase95=v.plan95.max(),delay50=pct(f.delayMS,50),delay95=pct(f.delayMS),delay99=pct(f.delayMS,99),delayMax=f.delayMS.max(),late=(f.delayMS>20).sum(),fitted=len(f),cap=(u.iters>100).sum(),**timed(u)))
for m in methods:
 for s in seeds:
  z=d[(d.method==m)&(d.seed==s)].sort_values('repeat')
  b=w[(w.method==m)&(w.seed==s)&(w.window!='slot')&(w.window!='approach')].sort_values('repeat')
  if not len(z):continue
  audit.append(dict(method=m,seed=s,passed=int(z.strict.sum()),n=len(z),lost='/'.join(map(fmt,z.lost_s)),beforeContactLost='/'.join(map(fmt,z.preLoss)),firstEvent='/'.join(map(fmt,z.prefix)),peak='/'.join(map(fmt,b.peak)),occ='/'.join(map(fmt,b.occ)),fov='/'.join(map(fmt,b.fov)),hit='/'.join(map(str,z.hit)),p95='/'.join(map(fmt,z.plan95)),angle=b.peak.mean(),firstContact='/'.join(map(fmt,z.first_contact_s))))
a=pd.DataFrame(bucket);b=pd.DataFrame(audit)
save(a,'totals');save(b,'scenes')
print(a['group method n passed pct prefix preLoss contact guard plan95 plan99 callback95 solve95 map95 delay95 late cap'.split()].round(4).to_string(index=False))
print(b['method seed passed lost peak occ hit firstContact'.split()].sort_values(['seed','method']).to_string(index=False))
print('Maximum yaw & revision errors',d.yawError.max(),d.revisionError.max(),'raycast disagreement frames',d.occ_disagreement.sum(),'over100ms',d.gt100.sum(),'predDrop',d.predDrop.sum(),'lag max.error',l.error.max())
