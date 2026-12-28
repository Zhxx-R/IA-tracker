#!/bin/bash
set -eo pipefail
export F=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/noetic/setup.bash
export PATH=/opt/ros/noetic/bin:/usr/bin:/bin PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cd "$1";shift
sha256sum --quiet -c binaries.sha256
exec /usr/bin/python3 -B matrix.py "$@"
