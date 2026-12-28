"""Use the existing R48 launcher and change only the source and start condition of /map."""
import os
from pathlib import Path
file=Path(os.environ['F'])/'run.py'
src=file.read_text()
adapter_dir=Path(__file__).resolve().parent
def change(a,b):
 global src
 assert src.count(a)==1,a
 src=src.replace(a,b)
change('Path(__file__).resolve().parents[2]','file.resolve().parents[2]')
change('start("mapping", EXE / "ia_tracker/mapping")','start("mapping", "/usr/bin/python3","-B",adapter_dir/"prior.py",str(seed))')
change('"tracking",\n            work','"tracking", "stdbuf","-oL",\n            work')
change('        print("start", label,', '''        # tracking.cpp logs this only after the ESDF and sight field are finished.
        for _ in range(200):
            if 'Received map.' in (path/'tracking.log').read_text(errors='replace'):
                break
            if any(p.poll() is not None for _,p in procs):
                raise RuntimeError(label+" node died before the map was ready")
            time.sleep(.05)
        else:raise RuntimeError(label+" map not ready")
        assert not (path/'trace.csv').exists()
        (path/'ready.txt').write_text((path/'mapping.log').read_text()+'tracking callback completed before gzserver start\\n')
        print("prior-ready",label,flush=True)
        print("start", label,''')
exec(compile(src,str(file),'exec'))
