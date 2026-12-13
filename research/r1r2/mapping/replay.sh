#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")";pwd)
export OUT="$here/local"
mkdir -p "$OUT"/{cache/cuda,cache/cupy,local/log,cache/numba,cache/mpl}
export CMU_DOMAIN=91 NUMBA_CACHE_DIR="$OUT/cache/numba" MPLCONFIGDIR="$OUT/cache/mpl"
unset HT_CONTEXT_DUMP HT_DIAGNOSTICS_DUMP CUPY_READY_FILE CUPY_STATS_DUMP
export R1ROOT="$here" R1CWD="$PWD"
exec "$here/../../cmu_shift_p1/runner" "$here/replay.py" "$@"
