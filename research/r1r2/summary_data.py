from pathlib import Path
from hashlib import sha256
import json,sys,csv
def digest(p):
    h=sha256()
    with open(p,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
def record(scene):
    f=Path(scene)
    m=json.loads((f/'sim/sim_manifest.json').read_text())
    commands=[json.loads(s) for s in (f/'run.jsonl').read_text().splitlines()]
    stop,=[r[0] for r in commands if r[1]=='stop']
    start,=[r[0] for r in commands if r[1:3]==['launch','planner']]
    exits={v[2]:v[3] for v in commands if v[1]=='exit'}
    assert len(exits)==7 and not any(exits.values())
    assert (f/'sim.log').read_text().count('process has finished cleanly')==5
    r=dict(scene=scene,domain=m['domain'],localhost_only=m['localhost_only'],profile=m['profile'],world=Path(m['world']).name,
           duration_s=stop-start,exits=exits,children_clean=5,sha256={})
    entries=['monitor.mcap','run.jsonl','diagnostic.console.log','events.jsonl','sim.log','sim/sensors.world','ht.json.runtime.json']
    for k in entries:r['sha256'][k]=digest(f/k)
    for p in sorted((f/'study50000').glob('*.txt')):
        for z in [p,p.parent.parent/'snap'/p.name,p.parent.parent/'snap'/p.with_suffix('.bin').name]:r['sha256'][str(z.relative_to(f))]=digest(z)
    return r
if __name__=='__main__':
    Path('r1out/provenance.json').write_text(json.dumps([record(n) for n in ('tunnel','indoor')],indent=2)+'\n')
