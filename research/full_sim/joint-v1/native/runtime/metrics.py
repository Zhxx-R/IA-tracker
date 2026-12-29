from pathlib import Path
import numpy as np,pandas as pd
E=Path(__file__).resolve().parent;D=E.parent/'r55'
critical={55001,55002,55006}
seeds=[*range(52001,52007),*range(55001,55015)]
def first(y):return np.argmax(y) if y.any() else len(y)
def describe(y):
 return '+'.join(np.array(['wall','target','los','fov','range'])[y]) if y.any() else 'ok'
def spans(y):return np.flatnonzero(np.diff(np.r_[0,y,0])).reshape(-1,2)
def one(path):
 seed,ms,case=path.stem.split('_');seed=int(seed);ms=int(ms)
 l=np.load(path);h=l['H'];z=l['cmd'];kind=l['kind'];u=l['extra']
 assert np.isfinite(h).all()
 assert (np.abs(z[:,6:8])<=[1.500001,np.radians(33)+1e-6]).all()
 assert (np.abs(z[:,6:8]-z[:,4:6])<=[.600001,np.pi/20+1e-6]).all()
 y=np.c_[h[:,3:7]<=0,h[:,7]<0];bad=y[:,2:].any(1)
 c=first(y[:,:2].any(1));f=first(bad);j=min(c,f);N=len(h)
 assert N==37311 or c<N
 fail=c<N;end=c/200 if fail else 186.55
 k=min(c,37310);now=z[:,0]+ms/1000<end
 lost=bad[:k];events=spans(lost)
 hold=(kind[now]=='stop')&(abs(z[now,6])<1e-6)
 seen=u[:,0]/20<end
 m=dict(seed=seed,ms=ms,case=case,focus=seed in critical,source='R55' if path.parent.parent==D else 'R60',
  strict=int(j==N),prefix=min(j/200,186.55),cause=describe(y[j]) if j<N else 'ok',
  hit=int(fail),target=int(fail and y[c,1]),wall=int(fail and y[c,0]),contact=end if fail else np.nan,
  firstLoss=f/200 if f<c else np.nan,lost=lost.sum()/200,episodes=len(events),recovered=sum(b<len(lost) for a,b in events),
  lossMax=max([0]+[(b-a)/200 for a,b in events]),goodTime=(~lost).sum()/200,wallMin=h[:c+1,3].min(),targetMin=h[:c+1,4].min(),
  stopCmd=hold.sum(),guard=int(z[now,8].sum()),plans=seen.sum(),atHit=kind[now][-1] if fail else '-',
  vLast=z[now][-1,6],degLast=np.degrees(z[now][-1,7]),revCmd=int(sum(z[now,6]<-.05)),
  zeroEdge=int((z[now & (kind=='mpc'),10]==0).sum()))
 if path.parent.parent==E:
  ex=u[seen];m.update(p95=np.quantile(ex[:,-1],.95),p50=np.median(ex[:,-1]))
  if case.startswith('TEB'):
   cmd=z[np.rint((ex[:,0]-3)/4).astype(int)]
   assert np.allclose(cmd[:,0],ex[:,0]/20)
   diff=abs(ex[:,51:53]-cmd[:,4:6])
   m.update(ok=int(ex[:,75].sum()),dyn=int((ex[:,76]>0).sum()),short=int((ex[:,81]<.2).sum()),dt50=np.median(ex[:,81]),vClip=int((diff[:,0]>.6+1e-6).sum()),dClip=int((diff[:,1]>np.pi/20+1e-6).sum()))
   raw=ex[:,51:53];lim=np.clip(np.clip(raw,cmd[:,4:6]-[.6,np.pi/20],cmd[:,4:6]+[.6,np.pi/20]),[-1.5,-np.radians(33)],[1.5,np.radians(33)])
   assert np.max(abs(lim[cmd[:,8]==0]-cmd[cmd[:,8]==0,6:8]))<1e-7
 return m
def summarize(x,group):
 rows=[]
 for case,d in x.groupby('case',sort=False):
  hit=d.hit==1
  rows.append(dict(group=group,case=case,n=len(d),passAll=d.strict.sum(),both=d.groupby('seed').strict.min().sum(),safe60=sum(d.prefix>=60),
    collisions=d.hit.sum(),target=d.target.sum(),wall=d.wall.sum(),firstHit=sum(d.firstLoss.isna()&hit),afterLoss=sum(d.firstLoss.notna()&hit),
    avg=d.prefix.mean(),median=d.prefix.median(),avgGood=d.goodTime.mean(),percent=100*d.goodTime.mean()/186.55,good60=sum(d.goodTime>=60),
    episodes=d.episodes.sum(),recovered=d.recovered.sum(),guard=d.guard.sum(),plans=d.plans.sum(),stops=d.stopCmd.sum(),p95median=d.p95.median()))
 return rows
if __name__=='__main__':
 files=[]
 for s in seeds:
  for m in (10,20):
   for a in (['A0','HA','TEB','TEBfix'] if s in critical else ['A0','HA','TEB']):
    name=f'{s}_{m}_{a}.npz';p=E/'logs'/name
    if not p.exists() and a in ['A0','HA']:p=D/'logs'/name
    if p.exists():files.append(p)
 r=pd.DataFrame([one(p) for p in files]);r.to_csv(E/'runs.csv',index=False)
 print(r.query('focus')[['seed','ms','case','contact','cause','wallMin','vLast','degLast','p95']].round(3).to_string(index=False))
 old=pd.read_csv(D/'runs.csv');y=r.merge(old,on=['seed','ms','case'])
 assert np.allclose(y.prefix_x,y.prefix_y) and np.allclose(y.contact_x,y.contact_y,equal_nan=True) and (y.cause_x==y.cause_y).all()
 r=r.query('case!="TEBfix"')
 b=r.query('case=="TEB"');print('TEB',b[['plans','ok','dyn','short','dClip','vClip']].sum().to_dict())
 if len(b)<40:print('pending',40-len(b));quit()
 assert len(r)==120 and len(y)==80
 rows=[];pairs=[];ev=[]
 for group,x in [('all',r),('other',r[~r.focus]),('focus',r[r.focus]),('520xx',r[r.seed<55000]),('550xx',r[r.seed>55000])]:
  rows+=summarize(x,group)
  for metric in ('prefix','goodTime'):
   tab=x.pivot(index=['seed','ms'],columns='case',values=metric)
   if group=='all':tab.to_csv(E/f'{metric}.csv')
   for c in ['HA','TEB']:
    diff=tab.A0-tab[c];byMap=diff.groupby('seed').mean()
    pairs.append(dict(group=group,metric=metric,other=c,mean=diff.mean(),median=diff.median(),wins=sum(diff>1),ties=sum(abs(diff)<=1),losses=sum(diff<-1),mapsWin=sum(byMap>1),mapsLoss=sum(byMap<-1),mapsTie=sum(abs(byMap)<=1)))
 s=pd.DataFrame(rows);s.to_csv(E/'summary.csv',index=False);print(s.head(6).round(3).to_string(index=False))
 p=pd.DataFrame(pairs);p.to_csv(E/'paired.csv',index=False);print(p.head(8).round(3).to_string(index=False))
 pd.crosstab(r.case,r.cause).to_csv(E/'cause.csv')
 print(pd.crosstab(r.case,r.cause))
 print('TEB collisions');print(b.query('hit==1')[['seed','ms','firstLoss','contact','cause','atHit']].to_string(index=False))
