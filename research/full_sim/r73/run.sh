#!/bin/bash
# Isolated R48 P2 + G3-tail + B7 + M3. Never touches the catkin workspace.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
export F=$(dirname "$here")
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
source /opt/ros/noetic/setup.bash
export PATH=/opt/ros/noetic/bin:/usr/bin:/bin PYTHONNOUSERSITE=1
if [[ $# == 0 ]]; then echo 'Usage: bash run.sh OUTDIR [A0|B1|S71|pair|all|build] [2029 72014 72008 72005] [--repeats 1|2]';exit 2;fi
out=$(realpath -m "$1");shift
if [[ ! -f "$out/.fixture" ]];then
 mkdir -p "$out"
 if [[ -n "$(ls -A "$out")" ]];then echo "Choose a new output directory. $out contains unrelated files.";exit 2;fi
 (cd "$here"; sha256sum -c fixture.sha256; unzip -q fixture.zip -d "$out"
 cp *.py update.inc probe.inc "$out/"; cp field.inc ray.inc "$out/inputs/")
 mkdir -p "$out"/{gen,current-build/devel/lib/ia_tracker}
 chmod +x "$out/lib/ia_tracker/mapping"
 cp "$here/fixture.sha256" "$out/.fixture"
fi
cmp "$out/.fixture" "$here/fixture.sha256"
if [[ ! -f "$out/.built" ]];then
 /usr/bin/python3 -B "$out/build.py"
 (cd "$out"; sha256sum current-build/devel/lib/ia_tracker/tracking lib/ia_tracker/{prediction,mapping} inputs/libreplay.so > stamp.sha256; mv stamp.sha256 .built)
fi
(cd "$out"; sha256sum --quiet -c .built)
if [[ ${1:-} == build ]];then exit 0;fi
exec /usr/bin/python3 -B "$out/launch.py" "$@"
