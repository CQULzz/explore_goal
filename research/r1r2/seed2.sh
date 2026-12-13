set -eu
for pair in "i55 indoor" "b3 tunnel";do
  set -- $pair
  export R1_SCENE=$2 R1_INPUT="$PWD/$2"
  python3 - "$1" <<'PY'
from pathlib import Path
import sys
folder=Path(sys.argv[1])
files=sorted(folder.glob('act_*.csv'),reverse=True)
files=files[1:]+files[:1] # reverse experiment order, wait last
rows=[p.read_text().splitlines() for p in files]
(folder/'reverse.csv').write_text('\n'.join(rows[0][:1]+sum([r[1:] for r in rows],[]))+'\n')
PY
  bash sensor/sample.sh "$1/reverse.csv" "$1/cloud73" --seed 73 --independent > "$1/gz73.log" 2>&1
done
