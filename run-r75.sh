#!/usr/bin/env bash
# Stage the common R75 fixture externally, then build the frozen Joint node.
set -eo pipefail
export F="$(cd "$(dirname "$0")/research/full_sim" && pwd)"
joint="$F/joint-v1"
out=$(realpath -m "${1:?provide an empty output directory}")
shift
if [[ -e "$out" && (! -d "$out" || -n "$(ls -A "$out")") ]]; then
    echo "Use a fresh output directory." >&2
    exit 2
fi
source /opt/ros/noetic/setup.bash
export PATH=/opt/ros/noetic/bin:/usr/bin:/bin PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
(cd "$F/s71-snapshot" && sha256sum --quiet -c snapshot.sha256)
bash "$F/r75/run.sh" "$out" "$F/s71-snapshot/maps" build
diff -qr "$F/s71-snapshot/current" "$out/current"
cd "$out"
cp -R "$joint/current/." current/
cp "$joint/launch.py" launch.py
cp "$joint/build.py" build_joint.py
sha256sum --quiet -c "$joint/current.sha256"
python3 -B build_joint.py
sha256sum current-build/devel/lib/ia_tracker/tracking lib/ia_tracker/{prediction,mapping} inputs/libreplay.so > .built
cp .built binaries.sha256
echo "R75 paper/sight_mode=Joint"
if [[ ${1:-} == --build-only ]]; then exit 0; fi
exec /usr/bin/python3 -B launch.py Joint "$@" --repeats 1
