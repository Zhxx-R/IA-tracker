#!/bin/bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export F=$(dirname "$here")
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
w=$(realpath "$1")
python3 "$w/audit_maps.py"
python3 "$F/r74/boundary.py" "$w"
for n in score latency compare;do python3 "$w/$n.py";done
python3 "$F/r74/timing.py" "$w"
python3 "$here/analyze.py" "$w"
if [[ $(find "$w/runs" -name elapsed.txt|wc -l) == 24 ]];then
 python3 "$w/view.py"
 node "$w/check.cjs" "$w/results/comparison.html"
fi
python3 "$here/monitor.py" "$w"
