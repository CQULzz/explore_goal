"""Analyse saved AEDE branches. No ROS publishers, no modification to execution maps."""
import csv, json, sys, subprocess, os, tempfile, hashlib
from pathlib import Path
import numpy as np

OUT=Path('r2out')
N=241
def ids(s):
    return set(s.split('|')) if s and s!='-' else set()
def show(x):
    return '|'.join(sorted(x,key=int)) or '-'
def read(file):
    with np.load(file,allow_pickle=False) as f: return dict(f)
def grid(d):
    a=d['xy']
    ij=np.rint(a[:2]/a[4])
    assert np.max(abs(a[:2]/a[4]-ij))<1e-5
    return ij.astype('i8')
def kgrid(e):
    k=np.asarray(e['K'])
    c=np.array([e['cx'],e['cy']])/e['res']
    assert np.max(abs(c-c.round()))<1e-5 and len(set(k))==len(k)
    return c.round().astype('i8')[:,None]+120-np.array([k//N,k%N])
def coords(d,k):
    rc=grid(d)[:,None]+120-k
    ix=np.where(((rc>=0)&(rc<N)).all(axis=0))[0]
    return ix,tuple(rc[:,ix])
def mask(d):
    return d['ph'] & d['me'] & ~d['ob'] & np.isfinite(d['h'])
def pack(d,f):
    valid=mask(d)
    for a in [d['s'].astype('<f4'),d['v'],d['ph'],d['ob'],valid,np.where(valid,d['h'],np.nan).astype('<f4')]:
        f.write(a.tobytes(order='C'))
    assert f.tell()==N*N*40
    f.flush()
def plan(d,snap,ablation=False):
    with tempfile.NamedTemporaryFile(suffix='.bin') as f:
        pack(d,f)
        args=['./probe',str(snap),f.name,*map(str,d['xy'][:2]),str(snap)]
        env=dict(os.environ,R1_EXP='50000',R1_SEC='1.5')
        env.pop('R2_MAX',None)
        if ablation:env['R2_MAX']='1'
        lines=subprocess.check_output(args,env=env,text=True).splitlines()
        first_timeout=int(lines[0].split()[2])
        first_targets=lines[0].split()[1]
        if first_timeout:
            lines=subprocess.check_output(args,env=dict(env,R1_EXP='250000',R1_SEC='8'),text=True).splitlines()
    groups=lines[0].split()
    assert groups[0]=='BASE'
    reasons={p[1]:p[2] for p in map(str.split,lines) if p[0]=='R'}
    moves={p[1]+'_'+p[2]:[int(p[3]),int(p[4])] for p in map(str.split,lines) if p[0]=='M'}
    return dict(targets=groups[1],timeout=int(groups[2]),initial_timeout=first_timeout,initial_targets=first_targets,k_in=int(groups[5]),reasons=reasons,moves=moves)
def replace(d,src,k):
    # Planner-only sensitivity. Never erase an obstacle observed on the actual map.
    out={t:a.copy() for t,a in d.items()}
    ix,rc=coords(d,k);jx,sc=coords(src,k)
    assert np.array_equal(ix,jx) and len(ix)==k.shape[1]
    retain=~d['ob'][rc]
    for t in ('me','ph','v','ob','h','s'):
        a=(...,)+tuple(v[retain] for v in rc)
        b=(...,)+tuple(v[retain] for v in sc)
        out[t][a]=src[t][b]
    assert (out['ob']|d['ob']==out['ob']).all()
    return out
def ksets(d,k):
    ix,rc=coords(d,k)
    return {name:set(ix[m[rc]]) for name,m in [('ph',d['ph']),('me',mask(d)),('v',d['v']),('ob',d['ob'])]}
def online_delta(snap,d,e):
    a=np.fromfile(snap.with_suffix('.bin'),dtype='u1',count=N*N*4,offset=N*N*32).reshape(4,N,N)
    center=np.rint(np.array([e['cx'],e['cy']])/e['res']).astype(int)
    i,j=np.indices((N,N)).reshape(2,-1);xy=center[:,None]+120-[i,j]
    ix,rc=coords(d,xy)
    return dict(overlap=len(ix),**{name:int(np.count_nonzero(a[t].ravel()[ix]!=z[rc])) for t,(name,z) in enumerate([('valid',d['v']),('physical',d['ph']),('obstacles',d['ob']),('ground',mask(d))])})
def write(name,rows):
    with (OUT/(name+'.csv')).open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n');w.writeheader();w.writerows(rows)
def stages(folder,mid,aid,initial,k,final,before,preseen):
    timeline=list(csv.DictReader((folder/f'act_{aid}.csv').open()))
    files=sorted((folder/mid/f'act_{aid}').glob('*.npz'))
    if not files: return []
    assert len(files)*3==len(timeline)
    obs=set();kg=set();out=[];prefix=set(initial['seen']);actual=set(final['seen'])
    for file in files:
        idx=int(file.stem);row=timeline[idx];d=read(file)
        assert abs(d['ns']-initial['ns']-float(row['t_s'])*1e9)<2
        measured=mask(d)
        assert np.array_equal(measured,d['me']&~d['ob']&np.isfinite(d['h']))
        xy=grid(d)[:,None]+120-np.argwhere(measured).T
        w=set(xy[0]*10**6+xy[1])
        ks=ksets(d,k);new=ks['me']-kg-preseen
        delta=w-obs-prefix
        obs.update(w);kg.update(ks['me'])
        phase=row['part']
        if not out or phase!=out[-1]['phase']:
            out.append(dict(case=folder.name,run=mid,id=aid,phase=phase,frames=0,first_s=row['t_s'],last_s=0,ground_cells=0,new_K=0,end_K_me=0,end_K_ph=0,end_K_v=0))
        o=out[-1];o['frames']+=1;o['last_s']=row['t_s'];o['ground_cells']+=len(delta);o['new_K']+=len(new)
        for key in ('me','ph','v'):o['end_K_'+key]=len(ks[key])
    assert obs==actual and sum(r['ground_cells'] for r in out)==len(obs-prefix)
    return out
def analyse(folder,mid):
    f=folder/mid
    diag=json.loads((f/'diagnostics.json').read_text())
    assert 'wall_s' in diag
    e=json.loads((folder/'event.json').read_text());k=kgrid(e)
    snap=Path(e['scene'])/'snap'/(str(e['frame'])+'.txt')
    preds=Path(e['scene'])/'study50000'/snap.name
    pr={p[1] if p[1]!='-1' else 'wait':p for p in map(str.split,preds.read_text().splitlines()) if p[0]=='V'}
    initial=read(f/'initial.npz'); before=plan(initial,snap);init=ksets(initial,k)
    before_seen=set(initial['seen']);base=ids(before['targets']);xy=e['res']
    preseen={i for i,val in enumerate(k[0]*10**6+k[1]) if val in before_seen}
    err=initial['pose'][[0,1,5]]-np.asarray(e['p'])
    if mid!='map':assert abs(err).max()<1.e-5
    info=dict(initial=before,max_initial=plan(initial,snap,True),online_delta=online_delta(snap,initial,e),init_k={t:len(m) for t,m in init.items()},prefix_k_seen=len(preseen),prefix_cells=len(before_seen),prefix_scans=diag['branches']['initial']['scans'],pose_error=err.tolist(),initial_hash=diag['branches']['initial']['end']['sha256'],runtime=diag['runtime_id'],weights=diag['weights'],actions={})
    print(folder,mid,info['init_k'],before['targets'],info['online_delta'],info['prefix_scans'],info['prefix_k_seen'],flush=True)
    rows=[];phases=[]
    for aid in ['wait']+[a['id'] for a in e['actions']]:
        tag='act_'+aid;d=read(f/(tag+'.npz'))
        meta=diag['branches'][tag]
        assert meta['scans']==e['time']*e['rate'] and meta['last']==initial['ns']+e['time']*10**9
        if mid=='map':
            rep=read(f/(tag+'_repeat.npz'))
            assert all(np.array_equal(d[t],rep[t],equal_nan=True) for t in d)
        assert np.isclose(xy,d['xy'][4])
        vis=pr[aid]
        plans=dict(actual=plan(d,snap),max_dir=plan(d,snap,True),without_K=plan(replace(d,initial,k),snap),only_K=plan(replace(initial,d,k),snap))
        moves=before['moves']
        bad=0 if aid=='wait' else sum(moves[aid+'_'+l][1] for l in '01')
        ks=ksets(d,k);actual=ids(plans['actual']['targets']);new=actual-base
        seen=set(d['seen'])-before_seen
        joint=sum(int(val in seen) for val in k[0]*10**6+k[1])
        row=dict(case=folder.name,run=mid,id=aid,seconds=e['time'],scans=meta['scans'],pred_vis=int(vis[3]),K=k.shape[1],pred_Q=vis[7],actual_K_ever=joint,final_new_me=len(ks['me']-init['me']),final_new_ph=len(ks['ph']-init['ph']),final_new_v=len(ks['v']-init['v']),final_ob=len(ks['ob']),final_unknown=len(set(range(k.shape[1]))-ks['ph']-ks['ob']),ground_cells=len(seen),area=round(len(seen)*xy**2,5),new_Q=show(new),max_Q=show(ids(plans['max_dir']['targets'])-ids(info['max_initial']['targets'])),lost_Q=show(base-actual),pred_hit=show(new&ids(vis[7])),new_without_K=show(ids(plans['without_K']['targets'])-base),new_only_K=show(ids(plans['only_K']['targets'])-base),first_timeout=sum(u['initial_timeout'] for u in plans.values()),timeout=sum(u['timeout'] for u in plans.values()),init_bad=bad,return_offset_m=round(float(np.linalg.norm(d['pose'][:2]-np.array(e['p'][:2]))),5),hash=meta['end']['sha256'])
        rows.append(row)
        print(aid, row['area'],joint,row['final_new_ph'],row['new_Q'],row['lost_Q'],row['new_without_K'],row['new_only_K'],row['timeout'],bad,flush=True)
        info['actions'][aid]=plans
        phases+=stages(folder,mid,aid,initial,k,d,before,preseen)
    for row in rows:
        row['area_vs_wait']=round((row['ground_cells']-rows[0]['ground_cells'])*xy**2,5)
        row['gap_to_best']=round((max(t['ground_cells'] for t in rows)-row['ground_cells'])*xy**2,5)
    return rows,phases,info
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    actions=[];phases=[];details={}
    for mid in sys.argv[1:] or ('map','p42','p73'):
        for folder in map(Path,['b3','i55']):
            r,p,i=analyse(folder,mid)
            actions+=r;phases+=p;details[folder.name+'_'+mid]=i
    write('branches',actions)
    if phases:write('phases',phases)
    (OUT/'replans.json').write_text(json.dumps(details,indent=1)+'\n')
