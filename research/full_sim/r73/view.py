"""Package synchronized 20 Hz Gazebo traces with the R38 viewer."""
import json,re
from score import *
f=Path(os.environ['F'])
d=pd.read_csv(out/'runs.csv')
maps={}
for seed in seeds:
 scene=maps[seed]=dict(walls=np.loadtxt(o/f'inputs/{seed}.txt').round(5).tolist(),target=np.loadtxt(o/f'inputs/{seed}.target')[:,:2].round(5).tolist(),runs={})
 for rep in (1,2):
  sub=d[(d.seed==seed)&(d['repeat']==rep)]
  if len(sub)!=3:continue
  row=scene['runs'][rep]={}
  for x in sub.itertuples():
   p=path(x.method,seed,rep);t=pd.read_csv(p/'trace.csv')
   mask=t.occ+2*t.fov+4*t.range+8*t.contact_wall+16*t.contact_target
   gap,wall,_,_=geometry(t,np.array(scene['walls']))
   a=pd.read_csv(p/'planning.csv')
   g=np.loadtxt(p/'ms.csv.guide')
   cmd=np.loadtxt(p/'ms.csv.cmd')
   diag=np.loadtxt(p/'sight.csv',delimiter=',')
   b=pd.read_csv(p/'planning.csv.brake')
   sent=cmd[(cmd[:,2]==1)&(cmd[:,3]==1),1].round(5)
   raw=np.fromfile(p/'ms.csv.bin','<f8').reshape(-1,53)
   q=raw[:,4:18].reshape(-1,7,2)
   u=raw[:,18:].reshape(-1,7,5)
   camera=u[:,:,:2]+.325*np.stack([np.cos(u[:,:,2]),np.sin(u[:,:,2])],axis=2)
   plan={}
   for j,k in enumerate(np.rint((a.stamp-t.stamp[0])*20).astype(int)):
    plan[int(k)]=[int(g[j,13]),int(a.seed_steps[j]),int(g[j,11]),int(round(a.stamp[j],5) in sent),round(a.total_ms[j],3),round(diag[j,3],3),q[j].round(3).tolist(),camera[j].round(3).tolist(),int(diag[j,5]>1.e-7)]
   for ts in cmd[b.trigger==1,0]:
    j=int(np.ceil((ts-t.stamp[0])*20-1e-6))
    if 0<=j<len(t):mask.iloc[j]+=32
   v=t[['x','y','yaw','v','steer','angle_deg','dist_m']].values
   row[x.method]=dict(trace=np.c_[v.round(5),mask,gap.round(4),wall.round(4)].tolist(),contact=int(x.until),pct=round(100*x.safe/186.6,3),lost=x.lost_s,plan=plan)
tpl=(f/'r38/viewer.tpl').read_text()
tpl=tpl.replace('R38','R73').replace('三种前端的闭环轨迹与近人间隙','同一场景下的通视、控制与接触').replace('人车间隙','目标净间隙').replace('回到墙角','回到关键段').replace('rep==2','rep==1')
tpl=re.sub(r'names=\{.*?\},keys=',"names={A0:'A0',S71:'S71',B1:'B1'},keys=",tpl)
tpl=re.sub(r'starts=\{.*?\};','starts={2029:56.75,72014:109.5,72008:140.15,72005:29.65};',tpl)
tpl=re.sub(r'let pts=\{.*?\};','''let pts={2029:[53.55,55.95,56.55,56.75,57.55,168.15,171.35,174.5],72014:[107.15,108.15,108.55,108.95,109.5,110.1],72008:[137.15,138.55,139.35,140.1,140.15,140.5,141.15],72005:[27.55,28.75,29.65,30.55,74.15,75.95,76.85,77.15,78.55]};''',tpl)
tpl=tpl.replace('进度以 20 Hz 真值帧为准。','进度以 20 Hz 真值帧为准。紫色和深蓝虚线分别表示当次 P2 预测和规划车心轨迹。修订量为 S71 使用的最大横向修订，激活标记按求解后轨迹估计。安全可见率只累计至首次接触，失跟秒数按全程统计。')
tpl=tpl.replace('全程可见','安全可见').replace('仅在对应的观测时刻显示','显示最近 50 ms 的观测')
tpl=tpl.replace(" c.fillStyle='#db7719'", """ let plan=a.plan[frame]||a.plan[frame-1];
 if(plan){c.setLineDash([.08,.06]);line(plan[6],'#a032ad',.045);line(plan[7],'#164579',.04);c.setLineDash([])}
 c.fillStyle='#db7719'""")
tpl=tpl.replace('let plan=a.plan[frame],mark=', 'let mark=').replace(' if(m&32)mark+=',""" if(plan) mark+='<br>规划 '+plan[4].toFixed(2)+' ms'+(key==='S71'?' · 修订 '+plan[5].toFixed(3)+' m'+(plan[8]?' · 激活':''):'');
 if(m&32)mark+=""")
tpl=tpl.replace('for(let t of pts[seed])',"""for(let key of keys){let tr=r[key].trace;
 for(let j=0;j<tr.length;j++) if((tr[j][7]&31) && (!j || !(tr[j-1][7]&31))) pts[seed].push(j/20)}
 for(let t of Array.from(new Set(pts[seed])).sort((a,b)=>a-b))""")
(out/'comparison.html').write_text(tpl.replace('__DATA__',json.dumps(maps,separators=(',',':'),allow_nan=False)))
(o/'check.cjs').write_text((f/'r42/check.cjs').read_text().replace("['B0','B7']","['A0','S71','B1']").replace('options.length,6','options.length,'+str(sum(len(g['runs']) for g in maps.values()))))
