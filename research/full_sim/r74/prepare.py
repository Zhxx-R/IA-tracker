"""Stage R74 alongside the R73 launcher, using exactly the R73 controller."""
import sys,shutil,subprocess
from pathlib import Path
here=Path(__file__).resolve().parent
w=Path(sys.argv[1]).resolve()
def adapt(name,replacements):
 text=(here.parent/'r73'/name).read_text()
 for a,b in replacements:
  assert a in text,(name,a)
  text=text.replace(a,b)
 (w/name).write_text(text)
adapt('launch.py',[('import run,world','import world\nimport prior_host as run'),
 ("if params.mode=='all':batches.append([('B1',s) for s in chosen])",
  "if params.mode=='all':\n    if len(chosen)==1:batches[0].append(('B1',chosen[0]))\n    else:batches.append([('B1',s) for s in chosen])")])
adapt('score.py',[
 ('map95=pct(a.map_ms),',''),
 ('mapLag95=pct(a.mapLag),',''),
 ("a['mapLag']=(a.stamp-a.mapRx)*1000;",''),
 ('lag95=pct(f.mapLag),',''),
 ("data.update(key,strict=", "data.update(key,initFieldMS=float(a.map_ms.iloc[0]),strict="),
 ("a['callback']=ms[:,1];", """assert a.map_ms.nunique()==1 and (a.mapRx==0).all() and (a.jump.abs()<1e-10).all()
 a.rename(columns={'map_ms':'init_field_ms'},inplace=True)
 a['callback']=ms[:,1];"""),
 ('float(a.map_ms.iloc[0])','float(a.init_field_ms.iloc[0])')])
adapt('consolidate.py',[("smooth=pd.read_csv(out/'smooth.csv')",""),(' solve95 map95 delay95',' solve95 delay95')])
adapt('view.py',[("replace('R38','R73')","replace('R38','R74')"),('同一场景下的通视、控制与接触','预建地图下的通视、控制与接触'),
 ('72008:[137.15','72008:[92.15,93.,94.15,95.,137.15')])
adapt('plot.py',[('R73    /    Gazebo 实测过弯偏角','R74    /    Gazebo 预建地图过弯偏角'),('72005 的接触与停驶见独立分析。','72008 显示地图边缘停车。'),
 ('(72008,138.8,142.1)','(72008,91.8,94.5)')])
for name in ['prior.py','prior_host.py','make_maps.py','audit_maps.py']:shutil.copy2(here/name,w/name)
subprocess.run([sys.executable,str(w/'make_maps.py')],check=True,stdout=(w/'map.log').open('w'))
