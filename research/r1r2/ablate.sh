set -eu
python3 -B remove_k.py
for job in 'b3 tunnel 1797171233348455700 42' 'i55 indoor 1797171544064686600 42' 'i55 indoor 1797171544064686600 73' 'b3 tunnel 1797171233348455700 73';do
  set -- $job
  export R1_INPUT="$PWD/$2" R1_SCENE=$2
  if [ -e "$1/m$4/diagnostics.json" ]; then grep -q ^PASS "$1/m$4.log" && continue || exit 1; fi
  bash mapping/replay.sh --ns "$3" --out "$1/m$4" --cloud-dir "$1/noK$4" --seconds 180 "$1"/act_*.csv > "$1/m$4.log" 2>&1
done
