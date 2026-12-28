"""Separate the two repeats. Pair P95 by observation frame before first contact."""
from pathlib import Path
import sys
import pandas as pd
root=Path(sys.argv[1])/'results'
p=pd.read_csv(root/'plans.csv.gz')
p=p[p.live].copy()
p['usPerIter']=1000*p.solve_ms/p.iters.where(p.iters>0)
rows=[]
for tag,x in [('all',p),('first',p[p['repeat']==1]),('second',p[p['repeat']==2])]:
 for group,methods in [('own',[]),('pair',['A0','S71']),('common',['A0','S71','B1'])]:
  q=x
  if methods:
   q=q[q.method.isin(methods)]
   q=q[q.groupby(['seed','repeat','frame']).method.transform('nunique')==len(methods)]
  for m,s in q.groupby('method'):
   rows.append(dict(run=tag,scope=group,method=m,n=len(s),plan50=s.total_ms.median(),plan95=s.total_ms.quantile(.95),plan99=s.total_ms.quantile(.99),solve50=s.solve_ms.median(),iters50=s.iters.median(),usPerIter50=s.usPerIter.median()))
pd.DataFrame(rows).to_csv(root/'timing.csv',index=False,float_format='%.8g')
