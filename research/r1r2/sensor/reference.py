from mcap.reader import make_reader
from rclpy.serialization import deserialize_message as decode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from gazebo_msgs.msg import ModelStates
from scipy.spatial.transform import Rotation
from pathlib import Path
import json,csv,os,sys
import numpy as np
out=Path(sys.argv[1]);out.mkdir()
base=Path(os.environ["SENSOR_WORLD"]).resolve().parents[1]
start=json.loads((base/'summary.json').read_text())['start']
def pose(p):
    a=p.position; b=p.orientation
    return [a.x,a.y,a.z,*Rotation.from_quat([b.x,b.y,b.z,b.w]).as_euler('xyz')]
with (base/'monitor.mcap').open('rb') as f,(out/'poses.csv').open('w') as cv:
    w=csv.writer(cv); w.writerow('id x y z roll pitch'.split())
    for i,t in enumerate([-1.5,155.,300.,553.]):
        scans,poses,models={},{},{}
        f.seek(0)
        for _,c,m in make_reader(f).iter_messages(topics=['/registered_scan','/state_estimation_at_scan','/model_states'],starting_at=int(1e9*(start+t-1.25)),ending_before=int(1e9*(start+t+1.25))):
            if c.topic=='/registered_scan': scans[m.publish_time]=m
            if c.topic=='/state_estimation_at_scan': poses[m.publish_time]=decode(m.data,Odometry)
            if c.topic=='/model_states':
                z=decode(m.data,ModelStates)
                models[m.log_time]=pose(z.pose[z.name.index('lidar')])
        def loss(k):
            z=poses[k].twist.twist
            return abs(z.linear.x)+abs(z.angular.z)+abs(k/1e9-start-t)*.01
        k=min(set(scans)&set(poses),key=loss); msg=decode(scans[k].data,PointCloud2)
        a=pose(poses[k].pose.pose)
        x,y,z,r,p,h=a
        # AEDE rotates its terrain coefficients into robot frame at each kinematic step.
        lr=np.cos(h)*r-np.sin(h)*p; lp=np.sin(h)*r+np.cos(h)*p
        near=models[min(models,key=lambda ts:abs(ts-scans[k].log_time))]
        print(i,k,k/1e9-start,loss(k),[x,y,z,lr,lp],near)
        w.writerow([f'r{i}',x,y,z,lr,lp])
        cloud=np.ndarray((msg.height,msg.width,3),dtype='<f4',buffer=msg.data,strides=(msg.row_step,msg.point_step,4)).reshape(-1,3)
        np.save(out/f'r{i}.npy',cloud)
        (out/f'r{i}.json').write_text(json.dumps(dict(stamp=k,vehicle=a,lidar_near=near,lidar=[x,y,z,lr,lp])))
