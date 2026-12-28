"""Prove identity against actual world files and check every pre-start ROS handshake."""
from pathlib import Path
import xml.etree.ElementTree as xml
import hashlib,json
import pandas as pd
import numpy as np
root=Path(__file__).resolve().parent
meta=json.loads((root/'maps/index.json').read_text())
rows=[]
for p in sorted((root/'runs').rglob('elapsed.txt')):
 d=p.parent;_,seed,_,rep=d.name.split('_')
 mode=d.relative_to(root/'runs').parts[0];m=meta[seed]
 f=(root/f'maps/{seed}.grid').read_bytes()
 assert hashlib.sha256(f).hexdigest()==m['sha256']
 world=xml.parse(d.parent/(seed+'.world'))
 side=m['width']
 assert side==m['height'] and m['originCentre']==[-side/40]*2
 pix=np.zeros((side,side),np.int8);walls=0
 for item in world.findall('.//world/model'):
  if item.findtext('static')!='true':continue
  pose=list(map(float,item.findtext('pose').split()));x,y=pose[:2];assert pose[3:]==[0.,0.,0.]
  u,v,_=map(float,item.findtext('link/collision/geometry/box/size').split())
  limits=np.array([x-u/2,y-v/2,x+u/2,y+v/2])/.05+side/2+.5
  assert abs(limits-np.rint(limits)).max()<1e-6
  a,b,c,e=np.rint(limits).astype(int);pix[b:e,a:c]=100;walls+=1
 assert pix.tobytes()==f and walls>0
 sha=m['sha256']
 log=(d/'tracking.log').read_text()
 assert log.count('Received map.')==1 and log.index('Received map.')<log.index('Subscribed the pose of the robot.')
 assert sha in (d/'ready.txt').read_text() and (d/'mapping.log').read_text().count('published static map')==1
 a=pd.read_csv(d/'planning.csv');sig=np.loadtxt(d/'sight.csv',delimiter=',')
 assert a.map_ms.nunique()==1 and (sig[:,8]==0).all() and (np.abs(sig[:,7])<1e-10).all()
 rows.append(dict(seed=int(seed),repeat=int(rep),method=mode,sideM=side/20,walls=walls,staticCells=(pix==100).sum(),sha256=sha,initFieldMS=a.map_ms.iloc[0],callbacks=len(sig),maxDistanceChange=abs(sig[:,7]).max(),firstPlanStamp=a.stamp.iloc[0]))
z=pd.DataFrame(rows);(root/'results').mkdir(exist_ok=True)
z.to_csv(root/'results/map_audit.csv',index=False)
print(len(z),'pre-start maps match world files. Field build ms:',z.initFieldMS.describe().round(3).to_dict())
