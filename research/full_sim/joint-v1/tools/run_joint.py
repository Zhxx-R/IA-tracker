"""Optional new single native run. Writes only into a fresh external directory."""
from pathlib import Path
import sys,os,argparse
root=Path(__file__).resolve().parents[1]
arg=argparse.ArgumentParser()
arg.add_argument('seed',type=int)
arg.add_argument('ms',type=int,choices=[10,20])
arg.add_argument('output',type=Path)
args=arg.parse_args()
out=args.output.resolve()
if out==root or root in out.parents:arg.error('select a new directory outside the backup')
base=root/'results'/('R72' if args.seed>=72001 else 'R60')
if not (base/'maps'/f'{args.seed}.target').is_file():arg.error('no archived input for this map')
sys.path.insert(0,str(root/'native'))
import roll
roll.R=base;roll.E=out
out.mkdir(parents=True,exist_ok=False)
(out/'logs').mkdir()
roll.run(args.seed,args.ms,'joint')
