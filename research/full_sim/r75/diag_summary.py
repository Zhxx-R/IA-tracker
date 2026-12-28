from pathlib import Path
import numpy as np,pandas as pd,sys
d=Path(sys.argv[1])
p=pd.read_csv(d/'paired.csv')
assert p.groupby('frame').size().eq(2).all()
assert p[['cpuUS','wallUS','maxDiff']].notna().all().all()
b=pd.concat([pd.read_csv(d/f'batch{i}.csv').assign(run=i) for i in [1,2,3,4]])
both=pd.concat([p,b])
both['same']=(both.iters==both.expected)&(both.maxDiff<1.e-10)
print('Match to original',both.groupby(['mode','width']).same.agg(['sum','size']))
print(both.groupby(['mode','width'])[['wallUS','cpuUS','probeUS','iters']].median().round(2))
print('Batch P95',b.groupby(['run','width']).wallUS.quantile(.95))
print('Paired P95',p.groupby('mode').wallUS.quantile(.95))
q=p.pivot(index='frame',columns='mode')
for name in ['cpuUS','wallUS','probeUS']:
 r=q[name].idle/q[name].warm
 print(name, 'paired ratio percentiles',r.quantile([.1,.5,.9]).round(3).values)
print('probe vs solve log ratio',np.corrcoef(np.log(q.cpuUS.idle/q.cpuUS.warm),np.log(q.probeUS.idle/q.probeUS.warm))[0,1])
print('Wall minus CPU time quantiles',(p.wallUS-p.cpuUS).groupby(p['mode']).quantile([.5,.95]))
cold=p[p['mode']=='idle'].set_index('frame')
base=b[b.run==4].set_index('frame').loc[cold.index]
print('Exact frame batch vs idle')
for k in ('wallUS','cpuUS','probeUS'):
 print(k,base[k].median(),cold[k].median(),(cold[k]/base[k]).median())
print('Ratio corrected by dependent chain time',(cold.cpuUS/base.cpuUS*base.probeUS/cold.probeUS).median())
