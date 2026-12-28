"""Check live ROS traces, independently reconstruct S71 and compare matched cases."""
from pathlib import Path
import sys,os,yaml,math
import numpy as np,pandas as pd
o=Path(__file__).resolve().parent
sys.path.insert(0,os.environ['F'])
from evaluate import geometry,metrics,intervals
out=o/'results'
out.mkdir(exist_ok=True)
seeds=[2029,72014,72008,72005];methods=['A0','S71','B1']
windows={2029:[('bend',53.55,58.95),('slot',167.95,176.55)],72014:[('bend',105.,113.)],72008:[('los',136.,144.)],72005:[('turn',26.,34.),('approach',72.,80.)]}
def path(m,s,r):return o/'runs'/m/'B7/G3-tail/H/future_first'/f'gz_{s}_sum_{r}'
def read_cfg(p):
 cfg=yaml.safe_load(p.read_text())
 for k in ('trace_file','replay_file'):cfg['simulator'].pop(k)
 cfg['simulator']['map'].pop('seed');cfg['planning'].pop('exp_stats')
 return cfg
original=read_cfg(o/'inputs/r48.yaml')
def pct(x,q=95):
 return np.nanpercentile(x,q) if len(x) else np.nan
def rms(x):return np.mean(np.square(x))**.5 if len(x) else np.nan
def motion(t,stop):
 # Observe the actual command applied in Gazebo including stops, once per command.
 change=t.commands.diff().to_numpy()==1
 selected=(np.arange(len(t))<stop)&change
 dv=t.v.diff().to_numpy()[selected]
 dd=np.rad2deg(t.steer.diff().to_numpy()[selected])
 om=(t.v*np.tan(t.steer)/.65).diff().to_numpy()[selected]
 return dict(steps=len(dv),rms_dv=rms(dv),rms_dd=rms(dd),rms_dw=rms(om),p95_dv=pct(abs(dv)),p95_dd=pct(abs(dd)),tv_v=abs(dv).sum(),tv_d=abs(dd).sum(),saturated_d=(abs(dd)>8.99).sum(),saturated_v=(abs(dv)>.599).sum())
def timed(a):
 return dict(calls=len(a),plan50=pct(a.total_ms,50),plan95=pct(a.total_ms),plan99=pct(a.total_ms,99),planMax=a.total_ms.max(),over5=(a.total_ms>5).sum(),over100=(a.total_ms>100).sum(),callback95=pct(a.callback),front95=pct(a.init_ms),solve95=pct(a.solve_ms),map95=pct(a.map_ms),age95=pct(a.age_ms),mapLag95=pct(a.mapLag),poseLag95=pct(a.poseLag),shift95=pct(a["shift"]),shiftMax=a['shift'].max(),active=(a.active>1e-7).sum(),nearJump05=(a.jump>.05).sum(),nearJumpMax=a.jump.max())
def audit(m,s,r):
 p=path(m,s,r)
 key=dict(method=m,seed=s,repeat=r)
 cfg=read_cfg(p/'settings.yaml')
 assert cfg['planning']['paper'].pop('sight_mode')==m and cfg==original
 assert f'sight={m} G3-tail=1 B7=1 M3=1' in (p/'tracking.log').read_text()
 t=pd.read_csv(p/'trace.csv')
 assert len(t)==3732 and (p/'complete').read_text().strip()=='37320'
 truth=np.loadtxt(o/f'inputs/{s}.target')
 assert np.max(abs(t[['qx','qy']].values-truth[:,:2]))<1.e-6
 walls=np.loadtxt(o/f'inputs/{s}.txt')
 ms=np.loadtxt(p/'ms.csv',delimiter=',')
 a=pd.read_csv(p/'planning.csv')
 b=pd.read_csv(p/'planning.csv.brake')
 cmds=np.loadtxt(p/'ms.csv.cmd')
 guide=np.loadtxt(p/'ms.csv.guide')
 raw=np.fromfile(p/'ms.csv.bin','<f8').reshape(-1,53)
 q=raw[:,4:18].reshape(-1,7,2)
 sol=raw[:,18:].reshape(-1,7,5)
 assert np.isfinite(raw).all()
 diag=pd.read_csv(p/'sight.csv',names='stamp yaw seq rev corr active minClear jump mapRx poseStamp rx'.split())
 for x in [ms,guide,raw,diag.values]:np.testing.assert_allclose(a.stamp,x[:,0],atol=1e-6,rtol=0)
 assert (raw[:,1]==1).all() and (guide[:,1]==1).all() and not guide[:,2].any()
 assert (guide[:,17]==3).all() and guide[:,11].max()<=500 and (a.n==6).all()
 assert np.max(t.commands.diff())==1
 for u in [sol[:,:,3:],t[['v','steer']].values]:
  assert (abs(u)<=[1.500001,np.deg2rad(33.0001)]).all()
  assert (abs(np.diff(u,axis=-2))<=[.600001,np.deg2rad(9.0001)]).all()
 k=np.rint((raw[:,0]-t.stamp.iloc[0])*20).astype(int)
 pred=pd.read_csv(p/'prediction.csv')
 ind=pd.Index(pred.stamp.round(6)).get_indexer(raw[:,0].round(6))
 assert min(ind)>=0
 logged=pred.iloc[ind]
 yaw=logged.yaw.values
 errYaw=np.max(abs(np.angle(np.exp(1j*(yaw-diag.yaw)))))
 assert errYaw<1e-9
 u=np.linspace(.5,1,7)
 mat=np.stack([math.comb(4,i)*u**i*(1-u)**(4-i) for i in range(5)],1)
 assert np.max(abs(mat@logged.iloc[:,5:].values.reshape(-1,5,2)-q))<1e-8
 n=np.stack([-np.sin(yaw),np.cos(yaw)],axis=1)
 shift=np.zeros(len(a))
 ok=(np.diff(k)[:-1]==2)&(np.diff(k)[1:]==2)
 shift[2:]=np.max(abs(np.einsum('ijk,ik->ij',q[2:,1:6]-q[:-2,2:7],n[2:])),axis=1)*ok
 errShift=np.max(abs(diag.rev-(shift if m=='S71' else 0)))
 assert errShift<1e-9 and (ok==(diag.seq.values[2:]>2)).all()
 data,loss=metrics(t,ms,walls,'gz')
 gap,wall,occ,tw=geometry(t,walls)
 assert data['scan_count']==1866
 # R48 simulator truth is ODE contact. Keep independently measured geometry too.
 contact=(t.contact_target|t.contact_wall).to_numpy(bool)
 end=np.flatnonzero(np.r_[contact,True])[0]
 lost=t.lost.to_numpy(bool)
 first=np.flatnonzero(np.r_[lost|contact,True])[0]
 a=pd.concat([a,diag.drop(columns='stamp')],axis=1)
 a['callback']=ms[:,1];a['shift']=a.rev;a['mapLag']=(a.stamp-a.mapRx)*1000;a['poseLag']=(a.stamp-a.poseStamp)*1000
 a['time']=k/20;a['frame']=k
 a['intended']=shift
 a['live']=k<end
 # Effective target-to-publish age, only when a fresh first action was applied.
 chosen=cmds[(cmds[:,2]==1)&(cmds[:,3]==1)]
 age=(chosen[:,0]-chosen[:,1])*1000
 age=age[chosen[:,0]<t.stamp.iloc[0]+end/20]
 sel=a.stamp.round(6).isin(chosen[:,1].round(6));a['used']=sel
 data.update(key,strict=int(first==len(t)),prefix=first/20,safe=(~lost[:end]).sum()/20,hit=int(end<len(t)),until=end,preLoss=lost[:end].sum()/20,
    core=(p/'cores.txt').read_text().strip(),rtf=186.6/float((p/'elapsed.txt').read_text()),guard=b.trigger.sum(),yawError=errYaw,revisionError=errShift,
    detAge50=pct(age,50),detAge95=pct(age),detAgeMax=max(age),over50=(age>50).sum(),samples=len(age),uses=sel.sum(),predDrop=len(pred)-len(a),
    **timed(a[a.live]),**motion(t,end))
 for z in loss:z.update(key)
 for kind in ['wall','target']:
  for i,j in intervals(t['contact_'+kind].to_numpy(bool)):
   loss.append(dict(**key,cause='contact_'+kind,start_s=i/20,end_s=j/20,duration_s=(j-i)/20,gap=gap[i],wall=wall[i],v=t.v.iloc[i]))
 win=[]
 for tag,start,finish in windows[s]:
  i=round(20*start);j=round(20*finish)+1
  seg=t.iloc[i:j];f=a[(a.frame>=i)&(a.frame<j)]
  win.append(dict(**key,window=tag,start=start,stop=finish,hit=contact[i:j].any(),preContact=int(j<=end),
    loss=seg.lost.sum()/20,occ=seg.occ.sum()/20,fov=seg.fov.sum()/20,far=seg.range.sum()/20,peak=seg.angle_deg.max(),minWall=wall[i:j].min(),gap=gap[i:j].min(),
    minLOS=f.minClear.min(),jump=f.jump.max(),jump05=(f.jump>.05).sum(),shiftMax=f.rev.max(),active=(f.active>1e-7).sum(),
    preMoves=(f[f.used].active>1e-7).sum(),maxCorr=f['corr'].max(),lag95=pct(f.mapLag),peakPlan=f.total_ms.max(),poseLag95=pct(f.poseLag)))
 return data,t,a.assign(**key),loss,win
def save(df,k):
 df.to_csv(out/(k+'.csv'),index=False,float_format='%.10g')
def summarize():
 traces={};a=[];runs=[];windows=[];events=[]
 for r in (1,2):
  for seed in seeds:
   for m in methods:
    p=path(m,seed,r)
    if not (p/'elapsed.txt').exists() or not (p/'complete').exists():continue
    data,t,f,loss,w=audit(m,seed,r)
    traces[m,seed,r]=t;a.append(f);runs.append(data);windows+=w;events+=loss
 if not runs:return
 d=pd.DataFrame(runs)
 for k,df in [('runs',d),('windows',pd.DataFrame(windows)),('events',pd.DataFrame(events))]:save(df,k)
 keep=['method','seed','repeat','strict','prefix','safe','lost_s','occ_s','fov_s','hit','plan95','callback95','detAge95','rms_dv','rms_dd','active','nearJump05','guard']
 print(d[keep].round(3).to_string(index=False))
 f=pd.concat(a,ignore_index=True)
 f.to_csv(out/'plans.csv.gz',index=False,float_format='%.10g')
 summary=[];motionRows=[];paired=[]
 for label,arms in [('pair',methods[:2]),('all',methods)]:
  valid=[(s,r) for s in seeds for r in [1,2] if all((m,s,r) in traces for m in arms)]
  if not valid:continue
  for s,r in valid:
   z=d[(d.seed==s)&(d.repeat==r)&d.method.isin(arms)].set_index('method')
   stop=z.until.min()
   common=np.ones(stop,dtype=bool)
   for m in arms:common&=~traces[m,s,r].lost.values[:stop].astype(bool)
   for m in arms:
    t=traces[m,s,r]
    x=t.iloc[:stop][common];v=motion(t,stop)
    motionRows.append(dict(group=label,method=m,seed=s,repeat=r,stop=stop/20,common_s=len(x)/20,angle=x.angle_deg.mean(),distMAE=abs(x.dist_m-2.175).mean(),**v))
   for ref in set(arms)-{'S71'}:
    diff=z.loc['S71', ['strict','safe','prefix','hit']]-z.loc[ref,['strict','safe','prefix','hit']]
    paired.append(dict(group=label,ref=ref,seed=s,repeat=r,**diff.to_dict()))
  for m in arms:
   z=d[(d.method==m)&d.apply(lambda x:(x.seed,x['repeat']) in valid,axis=1)]
   g=f[(f.method==m)&f.live&f.set_index(['seed','repeat']).index.isin(valid)]
   mm=pd.DataFrame([x for x in motionRows if x['method']==m and x['group']==label])
   summary.append(dict(group=label,method=m,n=len(z),strict=z.strict.sum(),hit=z.hit.sum(),guard=z.guard.sum(),prefix=z.prefix.mean(),visible=z.visible_pct.mean(),safe=z.safe.mean()*100/186.6,firstLoss=z.first_loss_s.mean(),lost=z.lost_s.sum(),preLoss=z.preLoss.sum(),occ=z.occ_s.sum(),fov=z.fov_s.sum(),rtf=z.rtf.mean(),
    rms_dv=rms(mm.rms_dv),rms_dd=rms(mm.rms_dd),rms_dw=rms(mm.rms_dw),tv_v=mm.tv_v.sum(),tv_d=mm.tv_d.sum(),ang=mm.angle.mean(),distMAE=mm.distMAE.mean(),**timed(g)))
 if summary:
  h=pd.DataFrame(summary)
  save(h,'summary');save(pd.DataFrame(motionRows),'motion');save(pd.DataFrame(paired),'paired')
  print(h['group method n strict hit prefix visible safe rms_dv rms_dd plan95 callback95'.split()].round(4).to_string(index=False))
if __name__=='__main__':summarize()
