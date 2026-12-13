from scipy.spatial import cKDTree
import numpy as np
import pathlib,json,sys
a,b=map(pathlib.Path,sys.argv[1:])
def val(name):
    x=np.load(a/(name+'.npy'));y=np.load(b/(name+'.npy'))
    p=json.loads((a/(name+'.json')).read_text())
    dd=np.concatenate([cKDTree(xx).query(yy)[0] for xx,yy in [(x,y),(y,x)]])
    moved=np.load(b/('r'+str((int(name[1:])-1)%4)+'.npy'))
    wrong=cKDTree(moved-moved.mean(0)+x.mean(0)).query(x)[0]
    return dict(id=name,reference=len(x),gazebo=len(y),nn_percentiles_m=np.percentile(dd,[50,90,95,99]).tolist(),within_5cm=float(np.mean(dd<.05)),wrong_nn_m=float(np.median(wrong)),**p)
raw=[val('r'+str(i)) for i in range(4)]
print(json.dumps(raw,indent=1))
assert all(r['within_5cm']>=.95 and r['nn_percentiles_m'][2]<=.05 and r['wrong_nn_m']>.08 for r in raw)
