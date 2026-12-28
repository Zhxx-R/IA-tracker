#!/usr/bin/env bash
# Use the frozen R75 sources and maps. Keep the catkin workspace untouched.
set -eo pipefail
mode=S71
export F="$(cd "$(dirname "$0")/research/full_sim" && pwd)"
out=$(realpath -m "${1:?provide a new output directory}")
shift
if [[ -d "$out" && -n "$(ls -A "$out")" ]]; then
    echo "Use an empty output directory." >&2
    exit 2
fi
(cd "$F/s71-snapshot" && sha256sum --quiet -c snapshot.sha256)
bash "$F/r75/run.sh" "$out" "$F/s71-snapshot/maps" build
diff -qr "$F/s71-snapshot/current" "$out/current"
source /opt/ros/noetic/setup.bash
export PATH=/opt/ros/noetic/bin:/usr/bin:/bin PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
cd "$out"
echo "R75 paper/sight_mode=$mode"
exec /usr/bin/python3 -B launch.py "$mode" "$@" --repeats 1
