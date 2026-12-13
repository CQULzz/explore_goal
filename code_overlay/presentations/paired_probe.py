#!/usr/bin/env python3
"""Record identical ROS metrics for original TARE and current XYtheta trials."""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

from benchmark_probe import HEADER, Probe, summarize  # noqa:E402
import rclpy  # noqa:E402
from nav_msgs.msg import Path as RosPath  # noqa:E402

class PairedProbe(Probe):
    def __init__(self):
        self.odom_times = []
        self.runtime_times = []
        super().__init__()
        self.create_subscription(RosPath,'/ht_xytheta_path',self.on_path,10)

    def on_odom(self, message):
        super().on_odom(message)
        self.odom_times.append(time.monotonic())

    def on_runtime(self, message):
        super().on_runtime(message)
        if math.isfinite(message.data):
            self.runtime_times.append(time.monotonic())

    def input_times(self):
        return dict(odom_count=self.odom_times, registered_scans=self.scan_times,
                    ht_map_count=self.ht_map_times, planner_runtime_count=self.runtime_times)


def window(times, start):
    if not times:
        return {}
    return dict(first_s=times[0]-start, last_s=times[-1]-start,
                max_gap_s=max((b-a for a, b in zip(times, times[1:])), default=0.))


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',type=Path,required=True)
    ap.add_argument('--duration',type=float,default=180)
    ap.add_argument('--warmup',type=float,default=100)
    args=ap.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    rclpy.init();probe=PairedProbe();rows=[]
    try:
        waiting=time.monotonic()
        while time.monotonic()-waiting<args.warmup:
            rclpy.spin_once(probe,timeout_sec=.05)
            # The first TARE planning cycle is the common measurement origin.
            # A blocked XYtheta trial must still be recorded, not discarded for lack of motion.
            if probe.xy is not None and probe.scan_count>0 and probe.runtime_values:break
        else:raise RuntimeError('missing odometry, registered scan, or TARE runtime')
        for times in probe.input_times().values():
            times.clear()
        started=time.monotonic()
        wall_start=time.time()
        start_pose=(probe.xy[0],probe.xy[1],probe.yaw)
        (args.output/'measurement_started.json').write_text(json.dumps({
            'start_pose_xyyaw':start_pose,'wall_time':wall_start},indent=2)+'\n')
        probe.start_xy=probe.xy;probe.previous_xy=probe.xy;probe.distance=0
        probe.runtime_values.clear();probe.scan_count=probe.odom_count=probe.cmd_count=0
        probe.waypoint_count=probe.path_count=0
        probe.status_counts.clear();probe.ht_map_count=0
        probe.ht_map_ages.clear()
        with (args.output/'timeseries.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=HEADER,lineterminator='\n');writer.writeheader()
            tick=started
            while time.monotonic()-started<args.duration:
                rclpy.spin_once(probe,timeout_sec=.05)
                now=time.monotonic()
                if now>=tick:
                    row=dict(zip(HEADER,probe.sample(now-started)))
                    rows.append(row);writer.writerow(row);tick+=.5
                    if len(rows)%120==0:f.flush()
            elapsed=time.monotonic()-started
        result=summarize(rows,probe,args.duration,started-waiting)
        result['elapsed_s']=elapsed
        result['measurement_wall_start_s']=wall_start
        result['input_windows']={key: window(times, started)
                                 for key, times in probe.input_times().items()}
        result['start_pose_xyyaw']=list(start_pose)
        result['measurement_origin']='first TARE /runtime after odometry and registered scan'
        result['registered_scans_total_in_window']=rows[-1]['scan_count'] if rows else 0
        (args.output/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False),flush=True)
    finally:
        probe.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
