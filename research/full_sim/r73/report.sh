#!/bin/bash
set -eo pipefail
export F=$(cd "$(dirname "$0")/.." && pwd)
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
w=$(realpath "$1")
python3 "$w/score.py"
python3 "$w/latency.py"
python3 "$w/compare.py"
python3 "$w/focus.py"
if python3 -c 'import sys,pandas as p; d=p.read_csv(sys.argv[1]);sys.exit(not (d.groupby(["seed","repeat"]).size()==3).any())' "$w/results/runs.csv"; then
 python3 "$w/view.py"
 node "$w/check.cjs" "$w/results/comparison.html"
fi
python3 "$w/consolidate.py"
if [[ -f "$w/runs/S71/B7/G3-tail/H/future_first/gz_72008_sum_1/elapsed.txt" ]] && [[ -f "$w/runs/S71/B7/G3-tail/H/future_first/gz_72008_sum_2/elapsed.txt" ]]; then
 python3 "$w/corner.py"
fi
if [[ $(find "$w/runs" -name elapsed.txt | wc -l) -eq 24 ]];then python3 "$w/plot.py";fi
