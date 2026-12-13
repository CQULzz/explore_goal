"""Verify the second simulator pass and paired initial histories."""
from audit import records, rows, sha, require
import json
import numpy as np
from pathlib import Path
root=Path(__file__).resolve().parents[1]
results={}
for case in ['b3','i55']:
    folder=root/case
    event=json.loads((folder/'event.json').read_text())
    old=rows(folder/'sample.csv')
    new=rows(folder/'reverse.csv')
    require(sorted(new,key=lambda r:r['id'])==sorted(old,key=lambda r:r['id']),'different route')
    data=records(folder/'cloud73',new)
    require((folder/'gz73.log').read_text().strip().endswith('gzserver exit 0'),'Gazebo exit')
    digests=[{json.loads(r)['sha256'] for r in (folder/x/'samples.jsonl').read_text().splitlines()} for x in ['cloud','cloud73']]
    require(not (digests[0]&digests[1]),'reused cloud')
    conf=data['world_config']
    require(conf['seed']==73 and conf['world']==sha(root/event['scene']/'sim/sensors.world'),'world mismatch')
    diag=[json.loads((folder/t/'diagnostics.json').read_text()) for t in ('p42','p73')]
    first,second=[np.load(folder/mid/'initial.npz') for mid in ('p42','p73')]
    require(set(first.files)==set(second.files) and all(np.array_equal(first[x],second[x],equal_nan=True) for x in first.files),'prefix mismatch')
    require(np.max(np.abs(first['pose'][[0,1,5]]-np.array(event['p'])))<1e-5,'initial pose mismatch')
    require(diag[0]['branches']['initial']['maps']==diag[1]['branches']['initial']['maps'],'prefix HT history')
    data.update(prefix_scans=diag[0]['branches']['initial']['scans'],prefix_HT_frames=diag[0]['branches']['initial']['ht_frames'],initial_equal=True,
                model_id=diag[0]['runtime_id'],weights=diag[0]['weights'])
    for d in diag:
        require('wall_s' in d and d['runtime_id']==data['model_id'] and d['weights']==data['weights'],'model')
    results[case]=data
(root/'sensor/audit_extra.json').write_text(json.dumps(results,indent=2)+'\n')
print('PASS',sum(r['scans'] for r in results.values()))
