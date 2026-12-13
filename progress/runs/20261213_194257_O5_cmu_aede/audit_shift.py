"""Audit the dedicated Tunnel O5 probes from observer and mapper logs."""
from pathlib import Path
import json, statistics as st, math, re, sys

def rows(path):
    return [json.loads(l) for l in path.read_text().splitlines()]

def read(d, name):
    return json.loads((d / (name + '.json')).read_text())

def data(d):
    journal = rows(d / "run.jsonl")
    def mark(*k):
        return next(r[0] for r in journal if r[1:1+len(k)] == list(k))
    fixed = (d / 'probe_start').exists()
    start = mark("probe") if fixed else mark("launch","planner")
    end = mark("stop")
    seq = rows(d / "shifts.jsonl")
    first = seq[0]
    events = rows(d / "events.jsonl")
    raw = [t for t,k,*_ in events if k=='raw' and start<=t<end]
    assert start < first["start"] < first["end"] < end
    def gap(kind):
        times=[r[0] for r in events if r[1]==kind]
        return min(t for t in times if t>first["end"]) - max(t for t in times if t<first["start"])
    models = [r[2:4] for r in events if r[1]=='model' and start<=r[0]<end]
    assert len(models)>2 and max(math.dist(models[0], x) for x in models) > .02
    exits = {r[2]:r[3] for r in journal if r[1]=='exit'}
    sim = (d/'sim.log').read_text()
    clean = re.findall(r'\[([A-Za-z]+)-\d+\]: process has finished cleanly', sim)
    failed = re.findall(r'\[([A-Za-z]+)-\d+\]: process has died .*?exit code (-?\d+)', sim)
    stats = read(d,'mapper_stats')
    result=dict(wall_s=end-start,exits=exits,sim_clean=sorted(clean),sim_failed=failed,
                escalation='escalating' in sim,mapper_start_to_ready_s=mark('mapper_ready')-mark('launch','mapper'),
                first_ms=first['ms'],first_new=len(first['new']),first_offset=first['offset'],
                recorded_shifts=len(seq),later_median_ms=st.median(r['ms'] for r in seq[1:]),
                new_in_all_shifts=len(set(x for r in seq for x in r["new"])),
                raw_gap_at_first_s=gap("raw"),raw_max_gap_s=max(b-a for a,b in zip(raw,raw[1:])),
                pose_max_s=stats['timer_profile']['pose']['max_s'],raw_events=len(raw),
                model_travel_m=sum(math.dist(x,y) for x,y in zip(models,models[1:])),
                cache=[len(read(d,'cache_'+k)) for k in ('start','ready','start_probe','final')])
    if (d/'warmup.json').is_file():
        warm=read(d,'warmup')
        result.update(warmup_s=warm['warmup_s'],shift_s=warm['shift_s'])
        assert warm['completed_wall_s'] <= mark("mapper_ready")
    if not fixed:
        result['ht_gap_at_first_s']=gap('grid')
    return result

def check(d):
    r=data(d)
    assert not r['escalation'] and not r['sim_failed'] and not any(r['exits'].values()),r
    assert r['sim_clean']==sorted(['vehicleSimulator','terrainAnalysis','terrainAnalysisExt','sensorScanGeneration','gzserver'])
    full='planner' in r['exits']
    assert 600 <= r['wall_s'] <= 602 if full else 32 <= r['wall_s'] <= 34
    assert len(r['exits']) == (7 if full else 4)
    if 'warmup_s' in r:
        assert r['new_in_all_shifts']==0 and r['first_ms'] < 350 and r['raw_gap_at_first_s'] < 3
        if full:
            assert r['cache'][0]==0 and r['ht_gap_at_first_s']<3
    return r

if __name__=='__main__':
    a,b=map(Path,sys.argv[1:3])
    assert read(a,'cache_start')==read(b,'cache_start')
    old=check(a)
    new=check(b)
    keys=rows(a/'shifts.jsonl')[0]['new']
    assert keys and old['first_ms']>new['first_ms'] and old['raw_gap_at_first_s']>new['raw_gap_at_first_s']
    assert old['first_offset']==new['first_offset']
    result=dict(before=old,after=new,matched_initial_cache=True,cold_kernels=keys)
    if len(sys.argv)>3:
        full=Path(sys.argv[3])
        result['full']=check(full)
    for path in map(Path,sys.argv[2:]):
        ready=read(path,'cache_ready')
        final=read(a,'cache_final')
        assert all(ready[key]==final[key] for key in keys)
    result['ready_cold_digest_matches']=len(keys)
    print(json.dumps(result,indent=2))
