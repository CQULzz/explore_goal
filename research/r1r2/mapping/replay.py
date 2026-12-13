"""R1/R2 deterministic CMU paired scans → O5 mapping and HT only, no planner/control."""
import os,sys,argparse,json,csv,hashlib,time,copy,gc
from pathlib import Path
from types import SimpleNamespace
assert os.environ['ROS_DOMAIN_ID']=='91' and os.environ['ROS_LOCALHOST_ONLY']=='1'
here = Path(__file__).resolve().parent
build = here.parents[1]
o5=Path(os.environ.get('R1_INPUT',build/'cmu_shift_p1/long')).resolve()
bridge=build/'cmu_aede_euSI6xY3/bridge'
sys.path[:0]=list(map(str,[bridge,bridge.parent/'deps',build/'repair-utils/evidence-deps','/home/lzz/HT_Explo_review/tools/ht_cupy_bridge']))
import numpy as np
import cupy as cp
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2,PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from mcap.reader import make_reader
from elevation_mapping_cupy import elevation_mapping_ros as mapper
import cupy_to_ht as ch
def config():
    args=['--ros-args']
    for k,v in dict(core_param_file=Path('trial_core.yaml').resolve(),setup_file=Path('slow_setup.yaml').resolve(),ht_device='cuda',ht_context_backend='numpy',ht_torch_threads=2,surface_sensor_ground_offset_m=.75,surface_odometry_topic='/aede_o4/odom_sample').items():
        args+=['-p',str(k)+':='+str(v)]
    rclpy.init(args=args)

ROOT=Path(os.environ['R1CWD'])
sec=10**9
def stamp(msg):return msg.header.stamp.sec*sec+msg.header.stamp.nanosec

def read_bag(ns,seconds,follow):
    scans={};odoms={}
    with (o5/'monitor.mcap').open('rb') as f:
        reader=make_reader(f,validate_crcs=True)
        lo=ns-int(seconds*sec)
        for _,ch1,m in reader.iter_messages(topics=['/registered_scan','/state_estimation_at_scan'],starting_at=lo-2*sec,ending_before=ns+int((follow+3)*sec)):
            if lo<=m.publish_time<=ns+int(follow*sec):
                dest=odoms if ch1.topic=='/state_estimation_at_scan' else scans
                assert m.publish_time not in dest
                dest[m.publish_time]=m.data
    assert scans.keys()==odoms.keys() and len(scans),[len(scans),len(odoms)]
    def frames(before):
        for t in sorted(scans):
            if (t<=ns)==before:
                scan=deserialize_message(scans[t],PointCloud2)
                pose=deserialize_message(odoms[t],Odometry)
                assert t==stamp(scan)==stamp(pose)
                yield t,scan,pose
    return list(frames(True)),list(frames(False))

def xyzRPY(od):
    p=od.pose.pose.position;q=od.pose.pose.orientation
    r=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_euler('xyz')
    return np.array([p.x,p.y,p.z,*r],dtype=np.float64)

def synth(path,folder,epoch,dt):
    with path.open('r') as f:rows=list(csv.DictReader(f))
    assert len(rows),path
    for j,row in enumerate(rows):
        t=epoch+round(float(row.get('t_s') or dt*(j+1))*sec)
        x,y,z,r,p,yaw=[float(row[a]) for a in ['x','y','z','roll','pitch','yaw']]
        od=Odometry()
        od.header.frame_id='map';od.header.stamp.sec,od.header.stamp.nanosec=divmod(t,sec)
        od.child_frame_id='sensor_at_scan'
        pose=od.pose.pose;pose.position.x,pose.position.y,pose.position.z=x,y,z
        q=pose.orientation;q.x,q.y,q.z,q.w=map(float,Rotation.from_euler('xyz',[r,p,yaw]).as_quat())
        data=np.asarray(np.load(folder/(row['id']+'.npy'),allow_pickle=False),dtype='<f4')
        assert data.ndim==2 and data.shape[1]==3
        data=data[np.all(np.isfinite(data),axis=1)]
        assert len(data)>0,(path,row)
        scan=PointCloud2();scan.header=od.header;scan.height=1;scan.width=len(data)
        scan.fields=[PointField(name=a,offset=k*4,datatype=PointField.FLOAT32,count=1) for k,a in enumerate('xyz')]
        scan.is_dense=True;scan.point_step=12;scan.row_step=12*len(data)
        from array import array
        scan.data=array('B',data.tobytes())
        yield t,scan,od

def packet(ht,odom):
    def field(n):
        return np.frombuffer(ht.data[ht.layers.index(n)].data,'f').reshape(241,241,order='F').copy()
    pose=xyzRPY(odom);ctr=ht.info.pose.position
    xy=np.array([ctr.x,ctr.y,*pose[:2],ht.info.resolution])
    return dict(xy=xy,pose=pose,ns=np.int64(stamp(ht)),me=field('ht_measured_valid')>.5,ph=field('ht_observation_valid')>.5,v=field('ht_valid')>.5,ob=field('ht_obstacle')>.5,h=field('ht_elevation'),s=np.stack([field('ht_dir_'+str(k)) for k in range(8)]))

def digest(packet):
    sha=hashlib.sha256()
    for key in sorted(packet):
        sha.update(key.encode())
        sha.update(np.ascontiguousarray(packet[key]).tobytes())
    return sha.hexdigest()

def detail(packet):
    ctr=packet['xy'];p=packet['pose']
    out=dict(ns=int(packet['ns']),pose=p.tolist(),xy=ctr.tolist(),sha256=digest(packet))
    assert np.max(abs(ctr[:2]-ctr[2:4]))<.502*ctr[4],ctr
    u=(120-np.arange(241))*ctr[-1]
    footprint=(u[:,None]+ctr[0]-p[0])**2+(u[None,:]+ctr[1]-p[1])**2<.6**2
    out['footprint_cells']=int(footprint.sum())
    for k in ('me','ph','v','ob'):
        out[k]=int(packet[k].sum());out['footprint_'+k]=int((footprint&packet[k]).sum())
    out['observed_ground']=int((packet['me'] & ~packet['ob'] & np.isfinite(packet['h'])).sum())
    return out

class Replay:
    def __init__(self):
        self.node=n=mapper.ElevationMappingNode()
        assert n.map.cell_n==293 and n.map.fusion_backend=='deterministic' and n.base_frame=='sensor'
        self.ht=h=ch.CupyToHt()
        ref=json.loads((o5/'ht.json.runtime.json').read_text())
        assert h.runtime_manifest['runtime_id']==ref['runtime_id']
        self.raw=[];self.hts=[]
        n.map_publishers['elevation_map_raw']=SimpleNamespace(publish=self.raw.append)
        h.pub=SimpleNamespace(publish=self.hts.append)
        self.clock=SimpleNamespace(nanoseconds=0)
        self.clock.now=lambda:self.clock
        h.get_clock=lambda:self.clock
        self.base=None;self.t=None

    def run(self,frames,epoch=None,steps=None):
        n=self.node;h=self.ht
        n.tf_buffer.clear();self.raw.clear();self.hts.clear()
        maps=[];coverage=set();stats=[];packetdata=None
        last=epoch
        # Schedules match the configured 10 Hz pose/time, 5 Hz variance,
        # 2 Hz raw-map publication. At each scan pose moves to its recorded TF.
        for i,(t,scan,od) in enumerate(frames):
            if i==0:
                start=t if epoch is None else epoch
                next_pub=start+sec//2
                next_age=start+sec//10
                next_var=start+sec//5
            assert last is None or last<t,(last,t)
            assert scan.header.frame_id==od.header.frame_id=='map'
            self.clock.nanoseconds=t
            h.on_odometry(od)
            assert h.input_odometry.fault is None and h.robot_z_at(t/sec) is not None,(h.input_odometry.fault,t,xyzRPY(od))
            tf=TransformStamped();tf.header=od.header;tf.child_frame_id='sensor'
            tp=tf.transform.translation;pos=od.pose.pose.position
            tp.x,tp.y,tp.z=pos.x,pos.y,pos.z;tf.transform.rotation=od.pose.pose.orientation
            n.tf_buffer.set_transform(tf,'AEDE_scan')
            old=n.pointcloud_process_counter
            if i==0 and epoch is None:
                tr,rot=n.transform_to_arrays(tf)
                n.map.move_to(tr,rot)
            n.pointcloud_callback(scan,'cmu_scan')
            assert n.pointcloud_process_counter==old+1,t
            n.update_pose()
            while next_var<=t:
                n.update_variance();next_var+=sec//5
            while next_age<=t:
                n.update_time();next_age+=sec//10
            stats.append([t,int(scan.height*scan.width)])
            last=t
            if t<next_pub and i+1<len(frames):continue
            while next_pub<=t:next_pub+=sec//2
            n.publish_map('elevation_map_raw')
            raw=self.raw.pop()
            assert stamp(raw)==t
            h.on_map(raw)
            assert len(self.hts)==1,(i,t,len(self.hts))
            packetdata=packet(self.hts.pop(),od)
            d=detail(packetdata);maps.append(d)
            if steps is not None:
                np.savez(steps/('%03d.npz'%i),**packetdata)
            mask=packetdata['me']&~packetdata['ob']&np.isfinite(packetdata['h'])
            ij=np.argwhere(mask)
            xy=packetdata['xy']
            ids=np.rint(xy[:2]/xy[-1]).astype(np.int64)+120-ij
            coverage.update((ids[:,0]*10**6+ids[:,1]).tolist())
        assert packetdata and len(frames)
        return packetdata,dict(first=stats[0][0],last=stats[-1][0],scans=len(stats),min_points=min(s[1] for s in stats),max_points=max(s[1] for s in stats),ht_frames=len(maps),end=maps[-1],maps=maps),np.array(sorted(coverage),dtype=np.int64)
    def backup(self):
        m=self.node.map
        cp.cuda.runtime.deviceSynchronize()
        self.mapstate={k:v.copy() for k,v in vars(m).items() if isinstance(v,cp.ndarray)}
        self.misc={k:copy.deepcopy(getattr(m,k)) for k in ['mean_error','additive_mean_error']}
        self.htstate={k:copy.deepcopy(getattr(self.ht,k)) for k in ['history','surface','input_odometry','last_source_stamp','last_published_source_s']}
        self.node_stamp=self.node.last_integrated_stamp
    def restore(self):
        m=self.node.map
        for k,v in self.mapstate.items():setattr(m,k,v.copy())
        for k,v in self.misc.items():setattr(m,k,copy.deepcopy(v))
        for k,v in self.htstate.items():setattr(self.ht,k,copy.deepcopy(v))
        self.ht.odometry=self.ht.input_odometry.samples
        self.node.last_stamp=self.node.last_integrated_stamp=self.node_stamp
        self.node.tf_buffer.clear()
        cp.cuda.runtime.deviceSynchronize()
    def close(self):
        self.ht.destroy_node();self.node.destroy_node()

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--ns',required=True,type=int)
    ap.add_argument('--seconds',default=20.,type=float)
    ap.add_argument('--cloud-dir',default='.')
    ap.add_argument('--out',required=True)
    ap.add_argument('--dt',default=1/6,type=float)
    ap.add_argument('--follow',default=0.,type=float)
    ap.add_argument('--repeat',action='store_true')
    ap.add_argument('csv',nargs='*')
    ap.add_argument('--steps',action='store_true',help='save branch HT packets with scan indices')
    a=ap.parse_args()
    out=ROOT/a.out;out.mkdir(parents=True)
    start=time.monotonic()
    initial,rec=read_bag(a.ns,a.seconds,a.follow)
    assert initial and 0<=a.ns-initial[-1][0]<sec
    config()
    rp=Replay()
    try:
        result=dict(requested=a.ns,window_s=a.seconds,dt=a.dt,runtime_id=rp.ht.runtime_manifest['runtime_id'],weights=rp.ht.runtime_manifest['weights']['sha256'],branches={})
        (out/'runtime.json').write_text(json.dumps(rp.ht.runtime_manifest,indent=2))
        def run(name,frames,epoch):
            now=time.monotonic()
            steps=out/name if epoch and a.steps else None
            if steps:steps.mkdir(exist_ok=False)
            pkt,metadata,seen=rp.run(frames,epoch,steps)
            np.savez(out/(name+'.npz'),**pkt,seen=seen)
            metadata['seconds']=time.monotonic()-now
            print(name,len(frames),len(seen),metadata['end']['xy'],metadata['end']['sha256'],metadata['seconds'])
            result['branches'][name]=metadata
            (out/'diagnostics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
            return pkt,seen
        pre,before=run('initial',initial,None)
        epoch=int(pre['ns'])
        rp.backup()
        jobs=([('recorded',rec)] if rec else [])+[(Path(csv1).stem,list(synth(ROOT/csv1,ROOT/a.cloud_dir,epoch,a.dt))) for csv1 in a.csv]
        for name,frames in jobs:
            assert name not in result['branches']
            rp.restore()
            final,after=run(name,frames,epoch)
            if a.repeat:
                rp.restore()
                repeated,again=run(name+'_repeat',frames,epoch)
                assert digest(final)==digest(repeated) and np.array_equal(after,again)
        result['wall_s']=time.monotonic()-start
        (out/'diagnostics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        print('PASS',out,result['wall_s'])
    finally:
        rp.close()
        rclpy.shutdown()
if __name__=='__main__':main()
