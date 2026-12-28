#!/bin/bash
# New output directory, source of the eight R72 maps
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
w=$(realpath -m "${1:?new output directory}")
m=$(realpath "${2:?map input directory}")
if [[ -d "$w/runs" && ! -e "$w/.r75" ]];then exit 2;fi
bash "$here/../r73/run.sh" "$w" build
cp "$m"/7200[1-8].{txt,target} "$w/inputs/"
python3 "$here/prepare.py" "$w"
cp "$w/.built" "$w/binaries.sha256"
touch "$w/.r75"
if [[ ${3:-} == build ]];then exit 0;fi
exec bash "$here/batch.sh" "$w" 0 1
