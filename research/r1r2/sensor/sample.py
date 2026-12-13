"""Native Gazebo AEDE Tunnel lidar sampler. No robot command publisher."""
from pathlib import Path
import os,sys,subprocess,signal,time,json,csv,hashlib,re,fcntl,argparse
import numpy as np
from scipy.spatial.transform import Rotation
from gazebo_msgs.srv import SetEntityState, GetEntityState
from sensor_msgs.msg import PointCloud2
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
def must(cond, reason):
    if not cond: raise RuntimeError(reason)
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def stamp(msg):return msg.header.stamp.sec + msg.header.stamp.nanosec*1.e-9
def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('csv',type=Path)
    ap.add_argument('output',type=Path)
    ap.add_argument('--independent',action='store_true')
    ap.add_argument('--seed',type=int,default=42)
    args=ap.parse_args()
    tmp=Path(os.environ['HOME']); out=args.output
    must(os.environ.get('ROS_DOMAIN_ID')=='92' and os.environ.get('ROS_LOCALHOST_ONLY')=='1' and os.environ.get('GAZEBO_IP')=='127.0.0.1' and os.environ.get('GAZEBO_MASTER_URI','').startswith('http://127.0.0.1:'),'not isolated')
    world=Path(os.environ['SENSOR_WORLD']).resolve()
    lock=Path('/tmp',f'xytheta-gz-92-{os.getuid()}.lock').open('a')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    limits=dict(world=digest(world),mesh=digest('/home/lzz/TARE_maps/CMU_AEDE/src/vehicle_simulator/mesh/{s}/meshes/{s}.dae'.format(s=os.getenv('R1_SCENE','tunnel'))),seed=args.seed,version=1)
    poses={};cache={}
    with args.csv.open(encoding='utf-8-sig') as f:
        for row in csv.DictReader(f):
            i=row['id']; p=[float(row[x]) for x in ('x','y','z','roll','pitch')]
            must(re.fullmatch(r'[0-9a-zA-Z_-][0-9.a-zA-Z_-]{0,180}',i) and np.isfinite(p).all(),row)
            must(i not in poses or poses[i]==p,('duplicate id',i))
            poses[i]=p
    must(poses,'empty')
    meta=out/'samples.jsonl'
    done={}
    if meta.exists():
        for x in meta.read_text().splitlines():
            item=json.loads(x); i=item['id'];p=item['pose']
            must(item['config']==limits and digest(out/(i+'.npy'))==item['sha256'],('cache invalid',i))
            must(i not in poses or poses[i]==p,('cached pose mismatch',i))
            cache[tuple(p)]=item
            done[i]=item
    pending=[(i,p) for i,p in poses.items() if i not in done]
    need=any(args.independent or tuple(p) not in cache for i,p in pending)
    print(tmp, 'requested',len(poses),'pending',len(pending),'launch',need)
    proc=node=None
    try:
        if need:
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            node=rclpy.create_node('xytheta_aede_r2_lidar')
            def spin(ok,timeout):
                t=time.monotonic()
                while not ok():
                    must(proc is None or proc.poll() is None,'gzserver ended')
                    must(time.monotonic()-t<timeout,('timeout',node.get_topic_names_and_types(),node.get_service_names_and_types()))
                    rclpy.spin_once(node,timeout_sec=.05)
            start=time.monotonic()
            spin(lambda:time.monotonic()>start+1,2)
            must(node.get_node_names()==['xytheta_aede_r2_lidar'],('domain in use',node.get_node_names()))
            proc=subprocess.Popen(['gzserver','--seed',str(args.seed),'--verbose','-s','libgazebo_ros_init.so',str(world)],cwd=tmp,stdout=(tmp/'gzserver.log').open('wb'),stderr=subprocess.STDOUT,start_new_session=True)
            setc=node.create_client(SetEntityState,'/set_entity_state')
            getc=node.create_client(GetEntityState,'/get_entity_state')
            frames=[]
            def got(m):frames[:]=frames[-2:]+[m]
            node.create_subscription(PointCloud2,'/velodyne_points',got,qos_profile_sensor_data)
            spin(lambda:len(frames)>=3 and setc.service_is_ready() and getc.service_is_ready(),28)
            print('ready',frames[-1].width,frames[-1].point_step,stamp(frames[-1]))
            def service(client,msg):
                q=client.call_async(msg);spin(q.done,4)
                z=q.result();must(z.success,'state request failed');return z
            def sample(p):
                x,y,z,r,pit=p
                rot=Rotation.from_euler('xyz',[r,pit,0.])
                state=SetEntityState.Request()
                state.state.name='lidar';state.state.reference_frame='world'
                pos=state.state.pose.position
                pos.x,pos.y,pos.z=x,y,z
                q=state.state.pose.orientation
                q.x,q.y,q.z,q.w=map(float,rot.as_quat())
                service(setc,state)
                rq=GetEntityState.Request(name='lidar',reference_frame='world')
                ob=service(getc,rq)
                a,b=ob.state.pose.position,ob.state.pose.orientation
                err=np.max(np.abs(np.array([a.x-x,a.y-y,a.z-z])))
                aerr=(rot.inv()*Rotation.from_quat([b.x,b.y,b.z,b.w])).magnitude()
                must(max(err,aerr)<1e-5,('state mismatch',p,err,aerr))
                at=stamp(ob)
                target=max(at,stamp(frames[-1]))
                spin(lambda:len(frames)>=2 and stamp(frames[-2])>target and stamp(frames[-1])>stamp(frames[-2]),4)
                m=frames[-1]
                must(m.header.frame_id.lstrip('/')=='velodyne' and not m.is_bigendian and [(f.name,f.offset) for f in m.fields[:3]]==[('x',0),('y',4),('z',8)],str((m.header,m.fields)))
                pts=np.ndarray((m.height,m.width,3),dtype='<f4',buffer=m.data,strides=(m.row_step,m.point_step,4)).reshape(-1,3)
                pts=pts[np.isfinite(pts).all(axis=1)]
                must(300<=len(pts)<=192*64 and np.linalg.norm(pts,axis=1).max()<131,('invalid scan',p,len(pts)))
                cloud=(rot.apply(pts)+np.array([x,y,z])).astype('<f4')
                return cloud,dict(check_m=float(err),check_rad=float(aerr),ack=at,discard=stamp(frames[-2]),stamp=stamp(m),count=len(pts),trial=tmp.name)
        with meta.open('a',buffering=1) as log:
            for j,(i,p) in enumerate(pending):
                path=out/(i+'.npy')
                must(not path.exists(),('file exists without metadata',path))
                if tuple(p) in cache and not args.independent:
                    orig=cache[tuple(p)]
                    dat=dict(orig,source=orig['id'])
                    import shutil
                    shutil.copyfile(out/(orig['id']+'.npy'),path)
                else:
                    xyz,dat=sample(p);np.save(path,xyz)
                dat.update(id=i,pose=p,sha256=digest(path),config=limits)
                log.write(json.dumps(dat)+'\n')
                cache[tuple(p)]=dat
                if j%20==0 or j+1==len(pending):print(j+1,len(pending),i,dat['count'],dat['stamp'])
    finally:
        if proc:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:proc.wait(15)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:proc.wait(5)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait()
            print('gzserver exit',proc.returncode)
        if node:node.destroy_node();rclpy.shutdown()
    must(proc is None or proc.returncode==0,'gzserver exit status')
def stop(*a):raise KeyboardInterrupt()
if __name__=='__main__':
    signal.signal(signal.SIGTERM,stop)
    main()
