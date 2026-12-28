#!/bin/bash
# Usage: bash run.sh OUTDIR [A0|B1|S71|pair|all|build] [2029 72014 72008 72005] [--repeats 1|2]
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export F=$(dirname "$here")
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
w=$(realpath -m "${1:?Provide a new work directory}");shift
if [[ -d "$w/runs" && ! -e "$w/.prior74" ]]; then echo 'Choose a separate run directory for the static prior'; exit 2;fi
bash "$F/r73/run.sh" "$w" build
python3 "$here/prepare.py" "$w"
touch "$w/.prior74"
if [[ ${1:-} == build ]];then exit 0;fi
source /opt/ros/noetic/setup.bash
export PATH=/opt/ros/noetic/bin:/usr/bin:/bin PYTHONNOUSERSITE=1
exec /usr/bin/python3 -B "$w/launch.py" "$@"
