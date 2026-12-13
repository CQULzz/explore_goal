"""Resample the trajectory pairs already approved by M3. No command publishers."""
from pathlib import Path
import csv,json,sys,math
import numpy as np
def trace(file):
 info={};B={};tr={};k=[];qs={}
 for l in Path(file).read_text().splitlines():
  p=l.split()
  if p[0]=='F':
   info=dict(stamp=float(p[2]),start=float(p[1]),res=float(p[3]),cx=float(p[4]),cy=float(p[5]),p=list(map(float,p[10:13])),selection=int(p[6]),timeouts=int(p[7]))
  if p[0]=='B' and p[3]=='1':
   B[p[1]]=dict(id=p[1],c=int(p[2]),sel=int(p[4]),G=float(p[5]),r=float(p[6]),N=float(p[7]),t1=float(p[8]),t2=float(p[9]),cost=float(p[10]),score=float(p[11]),x=float(p[14]),y=float(p[15]),yaw=float(p[16]))
  if p[0]=='TR':tr[p[1],int(p[2])]=np.array(list(map(float,p[3:]))).reshape(-1,3)
  if p[0]=='K':
   n=int(p[4]);o=5+n;z=int(p[o]);k=[int(v) for v in p[o+z+1:]];info.update(K=k,unlocked=p[5:o],blocked=p[o+1:o+1+z],whole=float(p[2]))
  if p[0]=='Q':qs[p[1]]=list(map(float,p[2:5]))
 return info,B,tr,qs
def times(a):
 d=np.diff(a,axis=0);th=np.abs((d[:,2]+np.pi)%(2*np.pi)-np.pi)*.5
 xy=np.linalg.norm(d[:,:2],axis=1)
 v=np.where(d[:,0]*np.cos(a[:-1,2])+d[:,1]*np.sin(a[:-1,2])>=0,.5,.25)
 return np.r_[0,np.cumsum(np.where(xy<.0001,th*2/.8,xy/np.sinc(th/np.pi)/v))]
def make(scene,idx,folder,ids):
 folder=Path(folder);folder.mkdir(parents=True,exist_ok=True)
 info,B,tr,q=trace(Path(scene)/'snap'/f'{idx}.txt')
 if not ids:ids=list(B)
 P=info['p']; print(P,B.keys())
 pairs=[v for v in map(json.loads,open(scene+'/events.jsonl')) if v[1]=='pair']
 nearest=min(pairs,key=lambda e:abs(e[2]-info['stamp']))
 assert abs(nearest[2]-info['stamp'])<1.e-5
 # Both Tunnel and Indoor have level floors. Use fixed height at the source, zero tilt, and native world-aligned lidar.
 z=nearest[5]
 print('origin',nearest,z)
 H=math.ceil(max(B[i]['cost'] for i in ids)); fs=6
 info.update(actions=[B[i] for i in ids],time=H,rate=fs,height=z,frame=idx,scene=scene,qs=q)
 allrows=[]
 for id in ['wait']+ids:
  if id=='wait':poses=np.array([P]);x=[0.];leg1=leg2=0
  else:
   a=tr[id,0];b=tr[id,1];ta=times(a);tb=times(b)
   assert np.max(np.abs(a[-1]-b[0]))<1e-5 and np.linalg.norm(a[0]-P)<1e-4
   leg1,leg2=ta[-1],tb[-1]
   print(id,leg1,B[id]['t1'],leg2,B[id]['t2'],b[-1])
   assert abs(leg1-B[id]['t1'])<.02 and abs(leg2-B[id]['t2'])<.02
   poses=np.vstack((a,b));x=np.r_[ta,ta[-1]+1.5+tb]
  ts=np.arange(1,1+fs*H)/fs
  pp=np.stack([np.interp(ts,x,y) for y in (poses[:,0],poses[:,1],np.unwrap(poses[:,2]))],axis=1)
  rows=[dict(id=f'p{id}_{j:03}',x=u,y=v,z=z,roll=0.,pitch=0.,yaw=theta,t_s=t,part='wait' if id=='wait' else ('out' if t<leg1 else 'look' if t<=leg1+1.5 else 'back' if t<leg1+1.5+leg2 else 'hold')) for j,(t,(u,v,theta)) in enumerate(zip(ts,pp))]
  allrows+=rows
  def write(name,rows):
   with open(folder/(name+'.csv'),'w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
  write('act_'+id,rows)
 write('sample',allrows)
 (folder/'event.json').write_text(json.dumps(info,indent=2))
if __name__=='__main__': make(sys.argv[1],int(sys.argv[2]),sys.argv[3],sys.argv[4:])
