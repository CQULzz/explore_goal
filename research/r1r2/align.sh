set -euo pipefail
for job in 'b3 tunnel 1797171233348455700 42' 'i55 indoor 1797171544064686600 42' 'i55 indoor 1797171544064686600 73' 'b3 tunnel 1797171233348455700 73';do
  set -- $job
  export R1_INPUT="$PWD/$2" R1_SCENE=$2
  suf=; if [ "$4" = 73 ]; then suf=73; fi
  grep -qs 'gzserver exit 0' "$1/gz$suf.log" || { echo "missing completed sensor pass for $job" >&2; exit 1; }
  test ! -e "$1/p$4/diagnostics.json" || { grep -q ^PASS "$1/p$4.log" && continue || exit 1; }
  bash mapping/replay.sh --ns "$3" --out "$1/p$4" --cloud-dir "$1/cloud$suf" --seconds 180 --steps "$1"/act_*.csv > "$1/p$4.log" 2>&1
done
