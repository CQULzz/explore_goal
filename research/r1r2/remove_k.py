"""Offline ablation. Delete only new returns inside the world XY cells of the chosen K."""
from r2stats import kgrid,write,OUT
from pathlib import Path
import csv,json
import numpy as np

def trim(folder,seed):
    e=json.loads((folder/'event.json').read_text())
    cloud=folder/('cloud' if seed==42 else 'cloud73')
    dest=folder/f'noK{seed}'
    dest.mkdir(exist_ok=True)
    k=kgrid(e);lo=k.min(axis=1);hi=k.max(axis=1)
    roi=np.zeros(hi-lo+1,dtype=bool)
    roi[tuple(k-lo[:,None])]=True
    for action in sorted(folder.glob('act_*.csv')):
        scans=list(csv.DictReader(action.open()))
        dropped=total=0
        for row in scans:
            name=row['id']+'.npy'
            xyz=np.load(cloud/name,allow_pickle=False)
            xy=np.floor(xyz[:,:2].astype(float)/e['res']+.5).astype('i8')
            inside=np.all((xy>=lo)&(xy<=hi),axis=1)
            reject=inside.copy()
            reject[inside]=roi[tuple((xy[inside]-lo).T)]
            total+=len(xyz); dropped+=int(reject.sum())
            kept=xyz[~reject]
            assert len(kept)>300
            if (dest/name).exists():assert np.array_equal(np.load(dest/name),kept)
            else:np.save(dest/name,kept)
        yield dict(case=folder.name,seed=seed,id=action.stem[4:],scans=len(scans),points=total,dropped=dropped)
if __name__=='__main__':
    OUT.mkdir(exist_ok=True)
    write('removed_returns',[r for f in ['b3','i55'] for s in [42,73] for r in trim(Path(f),s)])
