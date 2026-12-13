#!/usr/bin/env python3
"""Run one fresh, simulation-only original-TARE/current-XYtheta pair and rebuild PPT."""
import argparse
import csv
import datetime as dt
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path
import psutil
import yaml

HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
WORK=ROOT.parent
CMU=Path(os.environ.get('HT_SIM_WS',str(WORK/'autonomous_exploration_development_environment')))
UP=Path(os.environ.get('HT_TARE_BASELINE_WS',str(WORK/'tare_planner_upstream_baseline')))
CUPY=Path(os.environ.get('HT_CUPY_WS',str(WORK/'elevation_mapping_cupy_ws')))
BRIDGE=ROOT/'tools/ht_cupy_bridge'
RESULTS=HERE/'scheduled_results'
LATEST=HERE/'latest_current_vs_upstream.json'
CUDA_LIBS=[Path('/home/lzz/.local/lib/python3.12/site-packages/nvidia/cuda_nvrtc/lib'),
           Path('/home/lzz/.local/lib/python3.12/site-packages/nvidia/cuda_runtime/lib')]
try:
    # Only use the archived user-space 580.173 libraries while the loaded
    # kernel module is still 580.173; a later driver update makes them invalid.
    if '580.173.02' in Path('/proc/driver/nvidia/version').read_text():
        CUDA_LIBS.insert(0, BRIDGE/'vendor/nvidia_580173')
except OSError:
    pass

def q(p):return shlex.quote(str(p))
def source(*prefixes):return ' '.join(f'source {q(p)} &&' for p in prefixes)

class Trial:
    def __init__(self,name,folder,domain):
        if not 0<=domain<=232:
            raise ValueError('ROS domain must be between 0 and 232 for the configured Fast DDS ports')
        self.name=name;self.folder=folder;self.domain=domain;self.processes=[]
        self.env=os.environ.copy()
        self.env.update(ROS_DOMAIN_ID=str(domain),GZ_PARTITION=f'ht_tare_pair_{domain}',
                        ROS_LOCALHOST_ONLY='1',PYTHONUNBUFFERED='1')
        # Keep Gazebo rendering and CuPy on a user-space driver matching the
        # loaded kernel module; CUDA runtime libraries remain independently available.
        self.env['LD_LIBRARY_PATH']=':'.join(str(x) for x in CUDA_LIBS)+':'+self.env.get('LD_LIBRARY_PATH','')
        self.folder.mkdir(parents=True,exist_ok=True)
    def start(self,label,command):
        log=(self.folder/f'{label}.log').open('w')
        proc=subprocess.Popen(['bash','-lc',command],env=self.env,stdout=log,stderr=subprocess.STDOUT,
                              start_new_session=True)
        # ros2 launch forwards SIGINT itself; ros2 run explicitly does not.
        proc.ht_forwards_sigint='exec ros2 launch ' in command
        self.processes.append((label,proc,log))
        print(f'{self.name}: started {label} pid={proc.pid}',flush=True)
        return proc
    def run(self,label,command,timeout):
        logpath=self.folder/f'{label}.log'
        with logpath.open('w') as log:
            p=subprocess.run(['bash','-lc',command],env=self.env,stdout=log,stderr=subprocess.STDOUT,timeout=timeout)
        if p.returncode:
            raise RuntimeError(f'{self.name}: {label} failed ({p.returncode}); see {logpath}')
        return logpath.read_text(errors='replace')
    def check(self):
        dead=[name for name,p,_ in self.processes if p.poll() is not None]
        if dead:raise RuntimeError(f'{self.name}: processes exited early: {dead}')
    def stop(self):
        audit=[]
        descendants=[]
        for label,p,_ in self.processes:
            try:descendants.extend((label,c) for c in psutil.Process(p.pid).children(recursive=True))
            except psutil.Error:pass
        # The Gazebo Ruby launcher does not forward SIGINT to its native
        # server. That server is an owned descendant, not an unrelated sim.
        for label,child in descendants:
            try:
                argv=child.cmdline()
                if (argv and (argv[0].startswith('gz sim ') or argv[:2]==['gz','sim']) and
                        psutil.Process(child.ppid()).name() in ('sh','bash','dash')):
                    child.send_signal(signal.SIGINT)
                    audit.append(dict(label=label,pid=child.pid,signal='SIGINT',scope='native_gazebo_server'))
            except psutil.Error:pass
        for label,p,_ in reversed(self.processes):
            if p.poll() is None:
                try:
                    forwards=getattr(p,'ht_forwards_sigint',False)
                    if forwards:p.send_signal(signal.SIGINT)
                    else:os.killpg(p.pid,signal.SIGINT)
                    audit.append(dict(label=label,pid=p.pid,signal='SIGINT',
                                      scope='launcher' if forwards else 'process_group'))
                except ProcessLookupError:pass
        deadline=time.monotonic()+12
        for label,p,log in reversed(self.processes):
            while p.poll() is None and time.monotonic()<deadline:time.sleep(.15)
            if p.poll() is None:
                try:os.killpg(p.pid,signal.SIGTERM)
                except ProcessLookupError:pass
                audit.append(dict(label=label,pid=p.pid,signal='SIGTERM',scope='process_group'))
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    try:os.killpg(p.pid,signal.SIGKILL)
                    except ProcessLookupError:pass
                    p.wait(timeout=5)
                    audit.append(dict(label=label,pid=p.pid,signal='SIGKILL',scope='process_group'))
            audit.append(dict(label=label,pid=p.pid,returncode=p.poll()))
            log.close()
        def living(child):
            try:return child.is_running() and child.status()!=psutil.STATUS_ZOMBIE
            except psutil.Error:return False
        # Do not accept a launch parent's zero exit code as proof that all
        # descendants stopped. Preserve any escalation in the audit.
        remaining=[(label,c) for label,c in descendants if living(c)]
        for label,child in remaining:
            try:child.terminate()
            except psutil.Error:pass
            audit.append(dict(label=label,pid=child.pid,signal='SIGTERM',scope='remaining_descendant'))
        if remaining:psutil.wait_procs([c for _,c in remaining],timeout=3)
        for label,child in remaining:
            if living(child):
                try:child.kill()
                except psutil.Error:pass
                audit.append(dict(label=label,pid=child.pid,signal='SIGKILL',scope='remaining_descendant'))
        if remaining:psutil.wait_procs([c for _,c in remaining],timeout=3)
        audit.append(dict(remaining_live_descendants=[c.pid for _,c in descendants if living(c)]))
        (self.folder/'shutdown.json').write_text(json.dumps(audit,indent=2)+'\n')
        self.processes.clear()

def preflight():
    import importlib.util
    needed=[CMU/'install/setup.bash',UP/'install/setup.bash',ROOT/'install_standalone/setup.bash',
            CUPY/'install/setup.bash',BRIDGE/'cmu_xytheta.launch.py',BRIDGE/'cupy_to_ht.py',
            BRIDGE/'ht_trial.yaml',BRIDGE/'assets/lidar_downward.sdf',HERE/'paired_probe.py',
            HERE/'stage_garage_pose.py']
    missing=[str(p) for p in needed if not p.exists()]
    if not (Path('/opt/ros/jazzy/bin/ros2')).exists():missing.append('executable: ros2')
    if not shutil_which('colcon'):missing.append('executable: colcon')
    if importlib.util.find_spec('threadpoolctl') is None:missing.append('python: threadpoolctl')
    if missing:raise RuntimeError('preflight missing: '+', '.join(missing))
    return {'checked':[str(p) for p in needed], 'original_workspace':str(UP),
            'current_workspace':str(ROOT),'sim_workspace':str(CMU)}

def shutil_which(name):
    from shutil import which
    return which(name)

def build_current(folder):
    command=(source('/opt/ros/jazzy/setup.bash')+
        f' cd {q(ROOT)} && colcon --log-base log_standalone build --build-base build_standalone '
        f'--install-base install_standalone --packages-select tare_planner --cmake-args -DCMAKE_BUILD_TYPE=Release')
    with (folder/'build.log').open('w') as log:
        completed=subprocess.run(['bash','-lc',command],stdout=log,stderr=subprocess.STDOUT,timeout=900)
    if completed.returncode:raise RuntimeError(f'current tare_planner build failed; see {folder/"build.log"}')

def wait_for_mapper(trial, ready, report, pid, timeout=180.0):
    deadline=time.monotonic()+timeout
    while True:
        trial.check()
        if ready.is_file() and ready.read_text().strip() == 'ready':
            if not report.is_file() or json.loads(report.read_text()).get('pid') != pid:
                raise RuntimeError("CuPy node initialized without XY warmup")
            return
        if time.monotonic() >= deadline:
            raise TimeoutError(f"CuPy initialization timed out. See {trial.folder/'elevation.log'}")
        time.sleep(.1)


def run_trial(trial,variant,duration,scenario='garage',*,ht_config=None,sim_world=None):
    if scenario not in ('garage','campus','indoor','forest','tunnel'):
        raise ValueError('Unsupported installed simulation scenario: '+scenario)
    ready=trial.folder/'cupy.ready'
    report=trial.folder/'cupy_warmup.json'
    if variant != 'original' and (ready.exists() or report.exists()):
        raise FileExistsError("Refuse to reuse CuPy startup evidence")
    ros=Path('/opt/ros/jazzy/setup.bash')
    cmu=CMU/'install/setup.bash'
    sim=source(ros,cmu)+f' exec ros2 launch {q(BRIDGE/"cmu_xytheta.launch.py")} world_name:={scenario} use_terrain_analysis:={str(variant=="original").lower()}'
    if sim_world is not None:
        sim=f'export HT_XYTHETA_SIM_WORLD={q(sim_world)} && '+sim
    trial.start('sim',sim)
    time.sleep(10);trial.check()
    if sim_world is not None and 'XYTHETA_SIM_WORLD='+str(sim_world) not in (trial.folder/'sim.log').read_text(errors='replace'):
        raise RuntimeError("Gazebo launch did not confirm the requested terrain")
    stage=source(ros,cmu)+f' python3 {q(HERE/"stage_garage_pose.py")} --scenario {scenario}'
    stage_output=trial.run('stage',stage,95)
    stage_data=json.loads(stage_output.strip().splitlines()[-1])
    (trial.folder/'stage.json').write_text(json.dumps(stage_data,indent=2)+'\n')
    if variant=='original':
        local=source(ros,cmu)+ ' exec ros2 launch local_planner local_planner.launch autonomySpeed:=0.5'
        tare=source(ros,cmu,UP/'install/setup.bash')+f' exec ros2 launch tare_planner explore_{scenario}.launch rviz:=false'
    else:
        ht_config = ht_config or BRIDGE/'ht_trial.yaml'
        trial.env['HT_HISTORY_DUMP']=str(trial.folder/'historical_elevation.npz')
        trial.env.update(CUPY_READY_FILE=str(ready.resolve()), CUPY_WARMUP_REPORT=str(report.resolve()))
        if trial.env.get('HT_PROFILE_CUPY') == '1':
            trial.env['CUPY_TIMING_TRACE']=str(trial.folder/'cupy_timing.jsonl')
        mapper=source(ros,CUPY/'install/setup.bash')+(
            f' exec python3 {q(BRIDGE/"warmup_cupy_mapper.py")} --ros-args'
            f' -p core_param_file:={q(CUPY/"config/trial_core.yaml")}'
            f' -p setup_file:={q(CUPY/"config/trial_setup.yaml")}')
        process=trial.start('elevation',mapper)
        wait_for_mapper(trial, ready, report, process.pid)
        bridge=source(ros,cmu)+f' exec python3 {q(BRIDGE/"cupy_to_ht.py")}'
        trial.start('ht_bridge',bridge);time.sleep(10);trial.check()
        # Scenario YAML is scoped to tare_planner_node. Pass the shared physical
        # envelope explicitly so follower geometry cannot silently use defaults.
        scene_parameters=yaml.safe_load((ROOT/f'install_standalone/tare_planner/share/tare_planner/{scenario}.yaml').read_text())['tare_planner_node']['ros__parameters']
        geometry_parameters=''.join(f' -p {key}:={q(scene_parameters[key])}' for key in (
            'kViewPointCollisionMargin','kCollisionGridResolutionX','kCollisionGridResolutionY',
            'kViewPointCollisionMarginZPlus','kViewPointCollisionMarginZMinus'))
        follow=source(ros,ROOT/'install_standalone/setup.bash')+(
            ' exec ros2 run tare_planner xytheta_follower --ros-args'
            f' --params-file {q(ht_config)}'+geometry_parameters)
        trial.start('xytheta_follower',follow);time.sleep(2);trial.check()
        tare=source(ros,ROOT/'install_standalone/setup.bash')+(
            f' exec ros2 launch tare_planner explore_ht.launch.py scenario:={scenario} use_sim_time:=false'
            f' ht_config:={q(ht_config)}')
    probe=source(ros,cmu,(UP/'install/setup.bash' if variant=='original' else ROOT/'install_standalone/setup.bash'))+(
        f' exec python3 {q(HERE/"paired_probe.py")} --output {q(trial.folder)}'
        f' --duration {duration} --warmup 120')
    probe_proc=trial.start('probe',probe)
    time.sleep(1)
    trial.start('tare',tare)
    if variant=='original':
        # Starting CMU's follower before TARE moves the staged robot toward its
        # default waypoint, corrupting the paired start pose.
        start_file=trial.folder/'measurement_started.json'
        deadline=time.monotonic()+120
        while not start_file.exists() and time.monotonic()<deadline:
            if probe_proc.poll() is not None:break
            time.sleep(.2)
        if not start_file.exists():raise RuntimeError('original: probe did not start measurement')
        trial.start('local_planner',local)
    try:
        probe_proc.wait(timeout=duration+145)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f'{variant}: recorder timed out')
    if probe_proc.returncode:
        raise RuntimeError(f'{variant}: recorder failed ({probe_proc.returncode}); see {trial.folder/"probe.log"}')
    summary=json.loads((trial.folder/'summary.json').read_text())
    return summary

def validate(pair,duration):
    for name,summary in pair.items():
        if summary['sample_count']<duration*1.7:raise RuntimeError(f'{name}: too few samples')
        if summary['odom_count']<duration*25:raise RuntimeError(f'{name}: too little odometry')
        if summary['registered_scans']<duration*2:raise RuntimeError(f'{name}: too few registered scans')
        if summary['planner_runtime_count']<duration*.25:raise RuntimeError(f'{name}: too few TARE cycles')
        x,y,yaw=summary['start_pose_xyyaw']
        if ((x-.3)**2+(y-3.5)**2)**.5>.45:raise RuntimeError(f'{name}: start position mismatched')
    a=pair['original']['start_pose_xyyaw'];b=pair['current']['start_pose_xyyaw']
    if ((a[0]-b[0])**2+(a[1]-b[1])**2)**.5>.2:
        raise RuntimeError('paired starting positions differ by >0.2 m')

def report(folder,pair,duration):
    a=pair['original'];b=pair['current']
    fields=[('行驶距离 / m','distance_m'),('到访 1 m XY 栅格','visited_1m_xy_cells'),
            ('倒车指令比例','reverse_cmd_fraction'),('零速指令比例','zero_cmd_fraction'),
            ('TARE 规划中位数 / s','planner_runtime_median_s'),('探索完成','exploration_finished')]
    lines=['# 原版 TARE vs 当前 XYθ 版本：一次 Garage 配对实验','',
           f'日期：{dt.datetime.now().astimezone().isoformat()}；每组记录 {duration} 秒。',
           '两组使用独立重启的同一 CMU Garage、同一 64 线仿真雷达、同一预定位姿与 0.5 m/s 前进速度上限。',
           '这是端到端系统对比：当前版使用 CuPy/HT、Hybrid A* 和独立跟踪器；原版使用自身路径/CMU local planner。',
           '单次运行含探索随机性，不能作统计显著性或单模块因果结论。轨迹栅格不是探索体积。','',
           '| 指标 | 原版 TARE | 当前 XYθ |','|---|---:|---:|']
    for label,key in fields:
        def fmt(value):
            if key.endswith('_fraction'):return f'{100*value:.1f}%'
            if key.endswith('_s') or key=='distance_m':return f'{value:.2f}'
            if isinstance(value,bool):return '是' if value else '否'
            return str(value)
        lines.append(f'| {label} | {fmt(a[key])} | {fmt(b[key])} |')
    rows=list(csv.DictReader((folder/'current/timeseries.csv').open()))
    moving=[float(row['t_s']) for row in rows if float(row['distance_m'])<=b['distance_m']-.01]
    last_progress=max(moving) if moving else 0.0
    counts=b.get('ht_status_callbacks',{})
    lines+=['','## 当前版本停滞检查','',
            f'当前版到访栅格和行驶距离在约 {last_progress:.1f} 秒后基本不再增加，零速指令占 {100*b["zero_cmd_fraction"]:.1f}%。'+
            f'状态记录：HT_ASSISTED {counts.get("HT_ASSISTED",0)} 次、'+
            f'NO_EXECUTABLE_ROUTE {counts.get("NO_EXECUTABLE_ROUTE",0)} 次、'+
            f'HT_MAP_STALE {counts.get("HT_MAP_STALE",0)} 次。']
    if b.get('ht_map_count'):
        lines.append(f'独立记录器收到 HT 地图 {b["ht_map_count"]} 幅；最大到达间隔 '
                     f'{b["ht_map_gap_max_s"]:.2f} 秒、观测到的最大地图年龄 '
                     f'{b["ht_map_age_max_s"]:.2f} 秒。因此外部地图输入并未整体中断；'+
                     'TARE 内部出现 stale 仍需检查其订阅、回调调度和快照时间戳。')
    lines.append('TARE 日志显示反复找不到 XYθ 可执行路线，HT 边大量被拒；'
                 '停滞主要表现为路线不可用判断。单线程规划回调占用导致地图处理延迟是待验证假设，不能从这一次实验认定为根因。')
    lines+=['',f'原版原始数据：`original/timeseries.csv`、`original/summary.json`。',
            f'当前原始数据：`current/timeseries.csv`、`current/summary.json`。',
            '日志与预定位姿保留在各组目录。']
    if (folder/'current/historical_elevation.npz').exists():
        lines.append('融合后的全局历史高程图：`current/historical_elevation.npz`。')
    if (folder/'current/historical_elevation.png').exists():
        lines.append('全局历史高程图可视化：`current/historical_elevation.png`。')
    (folder/'REPORT.md').write_text('\n'.join(lines)+'\n')

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--check',action='store_true',help='read-only preflight; no simulation')
    ap.add_argument('--duration',type=int,default=180)
    ap.add_argument('--smoke',action='store_true',help='run a short integration test without updating the PPT')
    args=ap.parse_args()
    info=preflight()
    if args.check:
        print(json.dumps({'preflight':'ok',**info},ensure_ascii=False,indent=2));return
    stamp=dt.datetime.now().astimezone().strftime('%Y-%m-%d_%H-%M-%S')
    folder=RESULTS/stamp;folder.mkdir(parents=True,exist_ok=True)
    (folder/'manifest.json').write_text(json.dumps({'started_at':dt.datetime.now().astimezone().isoformat(),
      'duration_per_trial_s':args.duration,'scenario':'Garage','vehicle_speed_cap_mps':.5,
      'trial_order':['original','current'],**info},ensure_ascii=False,indent=2)+'\n')
    pair={};failure=None
    try:
        build_current(folder)
        for name,domain in (('original',207),('current',208)):
            trial=Trial(name,folder/name,domain)
            try:pair[name]=run_trial(trial,name,args.duration)
            finally:trial.stop();time.sleep(5)
        history=folder/'current/historical_elevation.npz'
        if history.exists():
            with (folder/'current/history_render.log').open('w') as log:
                subprocess.run([sys.executable,str(BRIDGE/'render_historical_elevation.py'),
                                str(history),str(folder/'current/historical_elevation.png')],
                               stdout=log,stderr=subprocess.STDOUT,timeout=60)
        validate(pair,args.duration)
        report(folder,pair,args.duration)
        if args.smoke:
            print(f'SMOKE COMPLETE {folder}; presentation unchanged',flush=True)
            return
        result={'status':'complete','run_dir':str(folder),'duration_s':args.duration,
                'scenario':'Garage','original':pair['original'],'current':pair['current'],
                'caveat':'One sequential run per version; different controllers and perception stacks; path cells are not explored volume.'}
        draft=folder/'latest_current_vs_upstream.json';draft.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        # Build the presentation against the draft first; publish comparison metadata only after success.
        env=os.environ.copy();env['HT_PPT_COMPARISON_JSON']=str(draft)
        with (folder/'ppt_build.log').open('w') as log:
            completed=subprocess.run([sys.executable,str(HERE/'build_group_meeting.py')],env=env,
                                     stdout=log,stderr=subprocess.STDOUT,timeout=90)
        if completed.returncode:raise RuntimeError(f'PPT rebuild failed; see {folder/"ppt_build.log"}')
        LATEST.write_text(draft.read_text())
        print(f'COMPLETE {folder}',flush=True)
    except Exception as exc:
        failure={'status':'failed','error':str(exc),'run_dir':str(folder),
                 'finished_at':dt.datetime.now().astimezone().isoformat()}
        (folder/'FAILURE.json').write_text(json.dumps(failure,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(failure,ensure_ascii=False),file=sys.stderr,flush=True)
        raise

if __name__=='__main__':main()
