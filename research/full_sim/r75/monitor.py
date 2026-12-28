"""Asynchronous CPU observations. Do not infer per-callback core frequency."""
import sys
from pathlib import Path
import numpy as np,pandas as pd
d=Path(sys.argv[1])
t=pd.read_csv(d/'monitor.csv')
t=t[t.preKHz>0]
t['GHz']=t.preKHz/1e6
t['at']=pd.to_datetime(t.wall+28800,unit='s')
print('Host data percentiles',t[['GHz','chainUS','package_mC','throttle','throttleMS']].quantile([0,.05,.5,.95,1]))
t['class']=pd.cut(t.GHz,[0,1.2,2,3,4,5])
print(t.groupby('class',observed=True).chainUS.agg(['count','median']))
t.groupby(t['at'].dt.floor('min'))[['GHz','chainUS','package_mC','throttle','throttleMS']].median().to_csv(d/'results'/'monitor_minute.csv')
