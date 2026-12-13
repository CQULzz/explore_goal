set -euo pipefail
case "${1-}" in
  b3) scene=tunnel; ns=1797171232823340000 ;;
  i55) scene=indoor; ns=1797171543709721832 ;;
  *) echo "expected an existing b3 or i55 trajectory set" >&2; exit 2 ;;
esac
export R1_INPUT="$PWD/$scene"
export R1_SCENE=$scene
bash sensor/sample.sh "$1/sample.csv" "$1/cloud" --independent > "$1/gz.log" 2>&1
bash mapping/replay.sh --ns "$ns" --out "$1/map" --cloud-dir "$1/cloud" --seconds 20 --repeat "$1"/act_*.csv >"$1/map.log" 2>&1
