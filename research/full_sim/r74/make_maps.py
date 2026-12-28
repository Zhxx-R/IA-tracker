from pathlib import Path
import hashlib,json,os
import numpy as np
root=Path(__file__).resolve().parent
(root/'maps').mkdir(exist_ok=True)
pad=int(os.environ.get('IA_PRIOR_PAD_CELLS','0'))
assert 0<=pad<=600
side=600+2*pad
origin=-(300+pad)*.05
meta={}
index=root/'maps/index.json'
if index.exists():
 assert json.loads(index.read_text())['2029']['width']==side,'use a new directory for a different map extent'
for seed in [2029,72014,72008,72005]:
 rectangles=np.loadtxt(root/f'inputs/{seed}.txt')
 # Invert full_sim/export.cpp. (0,0) is the centre of pixel (300,300).
 box=rectangles/.05+300.5
 assert np.max(np.abs(box-np.rint(box)))<1.e-8
 grid=np.zeros((600,600),np.int8)
 for x,y,X,Y in np.rint(box).astype(int):
  assert 0<=x<X<=600 and 0<=y<Y<=600 and not grid[y:Y,x:X].any()
  grid[y:Y,x:X]=100
 a=(np.arange(600)-300)*.05
 pts=np.zeros_like(grid,dtype=bool)
 for x,y,X,Y in rectangles:
  pts|=((a>x)&(a<X))[None,:]&((a>y)&(a<Y))[:,None]
 assert np.array_equal(pts,grid==100) and grid[300,300]==0
 if pad:grid=np.pad(grid,pad)
 data=grid.tobytes()
 (root/f'maps/{seed}.grid').write_bytes(data)
 meta[seed]=dict(sha256=hashlib.sha256(data).hexdigest(),occupied=int(pts.sum()),free=int(grid.size-pts.sum()),resolution=.05,originCentre=[origin,origin],width=side,height=side)
print(json.dumps(meta,indent=2))
(root/'maps/index.json').write_text(json.dumps(meta,indent=2))
