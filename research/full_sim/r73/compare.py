from score import *
d=pd.read_csv(out/'runs.csv')
pl=pd.read_csv(out/'plans.csv.gz')
lag=pd.read_csv(out/'lag_fit.csv')
# Match actual time instants, require both endpoints visible in all arms.
# Track total variation at 20 Hz including held command intervals; unlike RMS this is invariant to holds.
sm=[];seg=[];diag=[]
for (s,r),df in d.groupby(['seed','repeat']):
 for label,arms in [('pair',methods[:2]),('all',methods)]:
  if not set(arms)<=set(df.method):continue
  traces={m:pd.read_csv(path(m,s,r)/'trace.csv') for m in arms}
  stop=df[df.method.isin(arms)].until.min()
  common=np.arange(3732)<stop
  for m,t in traces.items():common&=~t.lost.values.astype(bool)
  # A 200 ms interval is retained only if every 50 ms sample was visible to all.
  valid=np.convolve(common.astype(int),np.ones(5,dtype=int),mode='valid')==5
  for m,t in traces.items():
   f=pl[(pl.seed==s)&(pl['repeat']==r)&(pl.method==m)]
   z=lag[(lag.seed==s)&(lag['repeat']==r)&(lag.method==m)&(lag.error<1e-5)]
   key=dict(group=label,seed=s,repeat=r,method=m)
   tick=(np.arange(4,3732)%4==0)&valid
   dv=(t.v.values[4:]-t.v.values[:-4])[tick]
   dd=np.rad2deg(t.steer.values[4:]-t.steer.values[:-4])[tick]
   w=t.v.values*np.tan(t.steer.values)/.65
   dw=(w[4:]-w[:-4])[tick]
   sm.append(dict(**key,n=len(dv),v2=dv@dv,d2=dd@dd,w2=dw@dw,absV=abs(dv).sum(),absD=abs(dd).sum(),rmsV=rms(dv),rmsD=rms(dd),rmsW=rms(dw),vTV=5*abs(dv).mean(),dTV=5*abs(dd).mean(),satD=(abs(dd)>8.99).sum()))
   if label!='pair' and m!='B1': continue
   for name,left,right in windows[s]:
    mask=(f.time>=left)&(f.time<=right)
    q=f[mask]; l=z[(z.time>=left)&(z.time<=right)]
    prev=t.iloc[:round(right*20)+1]
    loss=np.flatnonzero(prev.lost.values & (np.arange(len(prev))>=round(20*left)))
    first=loss[0]/20 if len(loss) else np.nan
    cutoff=first if len(loss) else right
    pre=q[q.time<cutoff];lat=l[l.time<cutoff]
    idx=pre[pre.used&(pre.active>1e-7)]
    jump=q[q.jump>.05]
    seg.append(dict(**key,window=name,firstLoss=first,firstActive=idx.time.min(),lastActive=idx.time.max(),usedActive=len(idx),
       firstJump=jump.time.min(),maxJumpPre=pre.jump.max(),plan95=pct(pre.total_ms),overCap=(pre.iters>100).sum(),n=len(pre),
       delay95=pct(lat.delayMS),delayMax=lat.delayMS.max(),over20ms=(lat.delayMS>20).sum(),minLOS=pre.minClear.min()))
   if s==72005:
    p=path(m,s,r)
    cmd=np.loadtxt(p/'ms.csv.cmd')
    b=pd.read_csv(p/'planning.csv.brake')
    assert len(cmd)==len(b)
    start=t.stamp.iloc[0]
    pre=f[f.time<29.55];brakes=cmd[b.trigger==1,0]-start
    j=t.iloc[591]
    diag.append(dict(**key,firstDelay=z.delayMS.iloc[0],firstCmd=cmd[0,4],activeBefore=(pre.active>1e-7).sum(),shiftMax=pre.rev.max(),firstGuard=brakes[0] if len(brakes) else np.nan,firstLagged=z.loc[z.delayMS>10,'time'].min(),v2955=j.v,d2955=np.rad2deg(j.steer),angle2955=j.angle_deg,dist2955=j.dist_m))
smooth=pd.DataFrame(sm)

if smooth.empty:
 print("No complete A0/S71 pair yet.")
 sys.exit(0)
save(smooth,"common_intervals");save(pd.DataFrame(seg),"pre_event");save(pd.DataFrame(diag),"approach")
summ=[]
for (label,m),x in smooth.groupby(['group','method']):
 for group,slice in [('all',x),('turns',x[x.seed!=72005])]:
  if not len(slice):continue
  a=slice.sum(numeric_only=True)
  summ.append(dict(match=label,scenes=group,method=m,n=a.n,vRMS=np.sqrt(a.v2/a.n),dRMS=np.sqrt(a.d2/a.n),omegaRMS=np.sqrt(a.w2/a.n),vTV=a.absV*5/a.n,dTV=a.absD*5/a.n,satD=100*a.satD/a.n))
h=pd.DataFrame(summ);save(h,'smooth')
print(h.round(4).to_string(index=False))
print(pd.DataFrame(diag).round(3).to_string(index=False))
