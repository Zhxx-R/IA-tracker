#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export F=$(dirname "$here")
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
w=$(realpath "${1:?Provide work directory}")
python3 "$w/audit_maps.py"
python3 "$here/boundary.py" "$w"
for name in score latency compare focus consolidate;do python3 "$w/$name.py";done
python3 "$here/timing.py" "$w"
if python3 -c 'import sys,pandas as p; d=p.read_csv(sys.argv[1]);sys.exit(not (d.groupby(["seed","repeat"]).size()==3).any())' "$w/results/runs.csv"; then
 python3 "$w/view.py"
 node "$w/check.cjs" "$w/results/comparison.html"
fi
if [[ $(find "$w/runs" -name elapsed.txt | wc -l) -eq 24 ]];then python3 "$w/plot.py";fi
