from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import yaml,sys,os,time,shutil,hashlib
o=Path(__file__).resolve().parent
f=Path(os.environ['F'])
sys.path.insert(0,str(f))
import world
import prior_host as run
run.EXE=o/'lib'
orig=yaml.safe_load((o/'inputs/r48.yaml').read_text())
hashes=(f/'r42/results/versions.txt').read_text()
for p in [o/'lib/ia_tracker/mapping',o/'inputs/libreplay.so']:
 assert hashlib.sha256(p.read_bytes()).hexdigest() in hashes
seeds=list(range(72001,72009))
arms=['Joint']
def root(a):return o/'runs'/a/'B7/G3-tail/H/future_first'
for a in arms:
 d=root(a)
 d.mkdir(exist_ok=True,parents=True)
 for k in ['current','current-build','libreplay.so']:
  src=o/k if k!='libreplay.so' else o/'inputs'/k
  if not (d/k).exists():(d/k).symlink_to(src)
  assert (d/k).resolve()==src
 for s in seeds:
  for ext in ['target','txt']:
   name=f'{s}.{ext}'
   if not (d/name).exists():(d/name).symlink_to(o/'inputs'/name)
  if not (d/f'{s}.world').exists():world.generate(d,s)
def trial(a,s,r,cpu):
 def config(_,planner,predictor):
  stats=planner['exp_stats']
  planner.clear();planner.update(orig['planning']);planner['paper']=dict(orig['planning']['paper'],sight_mode=a)
  planner['exp_stats']=stats
  predictor.clear();predictor.update(orig['prediction'])
 d=root(a)
 out=d/f'gz_{s}_sum_{r}'
 if (out/'elapsed.txt').exists() and (out/'complete').exists():return
 print('launch',a,s,r,cpu,flush=True)
 run.launch(d,'gz','paper',str(s),str(r),variant='sum',map_seed=s,slot_id=(cpu-r+1)%4,configure=config)
 print('complete',a,s,r,cpu,flush=True)

import socket,random,threading
ports=set()
mutex=threading.Lock()
def port():
 with mutex:
  for n in random.sample(range(18001,29999),500):
   if n in ports:continue
   try:
    with socket.socket() as sock:sock.bind(('127.0.0.1',n))
   except OSError:continue
   ports.add(n);return str(n)
  raise RuntimeError('no free ports')
run.port=port

if __name__=='__main__':
 import argparse
 parser=argparse.ArgumentParser()
 parser.add_argument('mode',nargs='?',choices=arms+['all','pair'],default='A0')
 parser.add_argument('seeds',nargs='*',type=int)
 parser.add_argument('--repeats',type=int,default=2)
 params=parser.parse_args()
 chosen=params.seeds or seeds
 if not set(chosen)<=set(seeds) or len(set(chosen))!=len(chosen):parser.error('invalid or duplicate seed')
 if params.repeats not in (1,2):parser.error('choose one or two repeats')
 for r in range(1,params.repeats+1):
  if params.mode in ('all','pair'):
   batches=[[(a,s) for s in chosen[j:j+2] for a in arms[:2]] for j in range(0,len(chosen),2)]
   if params.mode=='all':
    if len(chosen)==1:batches[0].append(('B1',chosen[0]))
    else:batches.append([('B1',s) for s in chosen])
  else:batches=[[(params.mode,s) for s in chosen]]
  for j,jobs in enumerate(batches):
   with ThreadPoolExecutor(4) as pool:
    tasks=[]
    for slot,(a,s) in enumerate(jobs):
     tasks.append(pool.submit(trial,a,s,r,(slot+3*(r-1)+j)%4))
     time.sleep(.55)
    for t in tasks:t.result()
