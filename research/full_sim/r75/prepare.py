from pathlib import Path
import sys,subprocess,shutil,os,hashlib
here=Path(__file__).resolve().parent
k=here.parent/'r74'
w=Path(sys.argv[1]).resolve()
for line in (here/'maps.sha256').read_text().splitlines():
 sha,name=line.split()
 p=w/'inputs'/Path(name).name
 assert hashlib.sha256(p.read_bytes()).hexdigest()==sha,p
os.environ['IA_PRIOR_PAD_CELLS']='100'
import tempfile
with tempfile.TemporaryDirectory(dir=w) as temp:
 stage=Path(temp)
 (stage/'inputs').symlink_to(w/'inputs')
 subprocess.run([sys.executable,str(k/'prepare.py'),str(stage)],check=True)
 for src in stage.glob('*.py'):shutil.copy2(src,w/src.name)
for name in ['watch.py','matrix.py','probe.cpp']:shutil.copy2(here/name,w/name)
for name in ['make_maps.py','launch.py','score.py']:
 p=w/name
 t=p.read_text()
 assert '[2029,72014,72008,72005]' in t
 t=t.replace('[2029,72014,72008,72005]','list(range(72001,72009))')
 if name=='make_maps.py':t=t.replace("['2029']['width']", "['72005']['width']")
 if name=='score.py':
  a=t.index('windows={');b=t.index('def path',a)
  t=t[:a]+"windows={s:[('full',0.,186.55)] for s in seeds}\n"+t[b:]
 p.write_text(t)
# The original launcher uses process groups. Save live identifiers and timestamps for monitoring.
p=w/'prior_host.py'
t=p.read_text().replace('exec(compile(src',"""change('            procs.append((name, p))','''            procs.append((name, p))
            with (path/'nodes.csv').open('a') as f:
                print(name,p.pid,time.time(),sep=',',file=f)''')
exec(compile(src""")
p.write_text(t)
subprocess.run([sys.executable,'make_maps.py'],cwd=w,check=True,stdout=(w/'map.log').open('w'))
subprocess.run(['g++','-O2','-shared','-fPIC','probe.cpp','-o','probe.so'],cwd=w,check=True)

for name in ['latency.py','compare.py']:
 t=(here.parent/'r73'/name).read_text()
 if name=='compare.py':
  t=t[:t.index("   if label!='pair'")]+t[t.index('smooth=pd.DataFrame(sm)'):]
  t=t.replace("('all',x),('turns',x[x.seed!=72005])","('all',x),").replace(";save(pd.DataFrame(seg),'pre_event')","")
 (w/name).write_text(t)
p=w/'view.py'
t=p.read_text().replace("'R74'","'R75'")
a=t.index("tpl=re.sub(r'starts=")
b=t.index("tpl=tpl.replace('进度",a)
t=t[:a]+"""starts={int(s):max(0.,float(g.prefix.min())-1.25) if g.prefix.min()<186.6 else 0. for s,g in d.groupby('seed')}
pts={s:[0.,starts[s]] for s in starts}
tpl=re.sub(r'starts=\\{.*?\\};','starts='+json.dumps(starts)+';',tpl)
tpl=re.sub(r'let pts=\\{.*?\\};','let pts='+json.dumps(pts)+';',tpl)
"""+t[b:]
p.write_text(t)
