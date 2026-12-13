"""Paired comparison using a second full CuPy + HT inference pass without K returns."""
import json,csv
from pathlib import Path
from r2stats import OUT, read, plan, ids, show, kgrid, ksets, write
import numpy as np
def analyse(case,seed,items):
    f=Path(case)
    e=json.loads((f/'event.json').read_text())
    snap=Path(e['scene'])/'snap'/f"{e['frame']}.txt"
    a,b=[f/(key+str(seed)) for key in ['p','m']]
    real,masked=[json.loads((root/'diagnostics.json').read_text()) for root in [a,b]]
    assert all(real[t]==masked[t] for t in ['weights','runtime_id','requested'])
    assert masked['branches']['initial']['maps']==real['branches']['initial']['maps'] and 'wall_s' in masked
    initial=read(a/'initial.npz'); alt=read(b/'initial.npz')
    assert all(np.array_equal(initial[z],alt[z],equal_nan=True) for z in initial)
    k=kgrid(e);pre=set(initial['seen'])
    orig={x['id']:x for x in csv.DictReader((OUT/'branches.csv').open()) if x['case']==case and x['run']=='p'+str(seed)}
    ref=ids(plan(initial,snap)['targets'])
    assert set(orig)=={t['id'] for t in items}
    for r in items:
        name=r['id'];ident='act_'+name
        d=read(b/(ident+'.npz'));truth=read(a/(ident+'.npz'))
        aa,bb=[record['branches'][ident] for record in (real,masked)]
        assert all(aa[t]==bb[t] for t in ['first','last','scans','ht_frames'])
        assert all(x['pose']==y['pose'] and x['ns']==y['ns'] for x,y in zip(aa['maps'],bb['maps']))
        if not int(r['dropped']):
            assert all(np.array_equal(d[t],truth[t],equal_nan=True) for t in d)
        result=plan(d,snap)
        assert not result['timeout']
        count=len(set(d['seen'])-pre)
        seen=set(d['seen'])-pre
        observed=sum(int(value in seen) for value in k[0]*10**6+k[1])
        base=orig[name];actual=ids(base['new_Q']); no=ids(result['targets'])-ref
        changed=actual-no
        yield dict(**r,area=base['area'],masked_area=round(count*e['res']**2,5),
                   K_ever=base['actual_K_ever'],masked_K_ever=observed,masked_K_ph=len(ksets(d,k)['ph']),
                   actual_new_Q=show(actual),masked_new_Q=show(no),removed_Q=show(changed),
                   appeared_Q=show(no-actual),first_timeout=result['initial_timeout'],timeout=result['timeout'],
                   masked_5662=result['reasons'].get('5662','-'),masked_5562=result['reasons'].get('5562','-'))
if __name__=='__main__':
    table=list(csv.DictReader((OUT/'removed_returns.csv').open()))
    output=[]
    for case in ['b3','i55']:
        for s in [42,73]:
            group=[r for r in table if r['case']==case and int(r['seed'])==s]
            output.extend(analyse(case,s,group))
    write('attribution',output)
