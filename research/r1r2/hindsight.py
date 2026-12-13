"""Diagnostic only. Branch outcomes are never available to the online selector."""
from r2stats import OUT, read, kgrid, ksets, write, ids
from r1stats import winner
from pathlib import Path
import json, os, subprocess, tempfile, sys

def run(case,mid):
    folder=Path(case)
    e=json.loads((folder/'event.json').read_text())
    k=kgrid(e);snap=Path(e['scene'])/'snap'/(str(e['frame'])+'.txt')
    init=read(folder/mid/'initial.npz')
    before=set(init['seen'])
    specs=[];evaluated={}
    for a in e['actions']:
        id=a['id'];d=read(folder/mid/('act_'+id+'.npz'))
        ks=ksets(d,k)
        added=set(d['seen'])-before
        subset={i for i,v in enumerate(k[0]*10**6+k[1]) if v in added}
        masks={'measured':subset, 'supported':ks['ph']-ks['ob']}
        for label,ix in masks.items():
            specs.append(' '.join([id,label]+[str(e['K'][i]) for i in sorted(ix)]))
        evaluated[id]=[a,len(added)*float(e['res'])**2]
    with tempfile.NamedTemporaryFile(mode='w') as masks:
        masks.write('\n'.join(specs)+'\n');masks.flush()
        out=subprocess.check_output(['./probe',str(snap),str(snap.with_suffix('.bin'))],
              env=dict(os.environ,R1_EXP='250000',R1_SEC='8',R2_MASKS=masks.name),text=True)
    rows=[]
    for line in out.splitlines():
        p=line.split()
        if p[0]=='BASE':assert p[2]=='0'
        if p[0]=='ALL':assert p[2]==p[5]=='0'
        if p[0]!='ORACLE':continue
        _,id,label,n,full,part,ab,q,aq,t,at=p
        assert t==at=='0',line
        a,score=evaluated[id]; c=a['cost']; g=a['G'];r=int(n)/len(e['K'])
        rows.append(dict(case=case,run=mid,id=int(id),label=label,count=int(n),K=len(e['K']),full_N=int(full),part_N=int(part),max_N=int(ab),part_Q=q,max_Q=aq,cost=c,G=g,ratio_score=(g+.5*r*int(full))/c,subset_score=(g+.5*int(part))/c,max_score=(g+.5*int(ab))/c,area=score))
    assert len(rows)==len(specs)
    for label in ['measured','supported']:
        group=[r for r in rows if r['label']==label]
        wins={k:winner(group,k) for k in ['ratio_score','subset_score','max_score','area']}
        for r in group:
            for key,val in wins.items():r['winner_'+key]=val
        print(case,mid,label,wins,[(r['id'],r['count'],r['part_Q']) for r in group],flush=True)
    return rows
if __name__=='__main__':
    data=[]
    for case in ['b3','i55']:
        for mid in sys.argv[1:] or ['p42','p73']:
            data.extend(run(case,mid))
    write('hindsight',data)
