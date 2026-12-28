#!/bin/bash
# Isolated timing only. Do not run concurrently with the Gazebo trials.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
r74=$(realpath "$1")
r75=$(realpath "$2")
build=$(realpath "$3")
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
d="$r75/diagnosis"
mkdir -p "$d"
python3 "$here/matched.py" "$r74" "$d" >"$d/matched.log"
python3 "$here/build_replay.py" "$build" "$d"
cd "$d"
(
source /opt/ros/noetic/setup.bash
export OPENCV_FOR_THREADS_NUM=1
cpu=${IA_BENCH_CPU:-2}
for width in 600 800 800 600;do
 map="$r74/maps/2029.grid"
 if [[ $width == 800 ]];then map="$r75/maps/2029.grid";fi
 i=$((${i:-0}+1))
 taskset -c "$cpu" ./replay source.bin "$map" "$width" 1 >"batch$i.csv"
done
taskset -c "$cpu" ./replay source.bin "$r74/maps/2029.grid" 600 11 >paired.csv
)
python3 "$here/diag_summary.py" "$d"
