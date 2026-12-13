"""Summarize complete cycles and identify where search/representation tails occur."""
from collections import Counter
import csv
import json
import math
from pathlib import Path
import re
import sys

folder = Path(sys.argv[1])
journal = [json.loads(line) for line in (folder/'run.jsonl').read_text().splitlines()]
start = next(r[0] for r in journal if r[1:3] == ['launch','planner'])
end = next(r[0] for r in journal if r[1] == 'stop')
parts = ('global_ms','viewpoints_ms','keypose_ms','coverage_ms','covered_areas_ms')
timings, picks = [], []
for line in (folder/'diagnostic.console.log').read_text().splitlines():
    match = re.search(r'\[(\d+\.\d+)\]',line)
    if match and start <= float(match.group(1)) < end:
        fields = dict(re.findall(r'(\w+)=([^ ]+)',line))
        if 'HT_REPRESENTATION_PROFILE ' in line:
            timings.append((float(match.group(1))-start,*[float(fields[k]) for k in parts]))
        if 'XYTHETA_SELECTION ' in line:
            picks.append((float(match.group(1))-start, fields))
cycles, motions = [], []
last_model = None
dist = 0.
time_points = {}
for line in (folder/'events.jsonl').read_text().splitlines():
    t,k,*v=json.loads(line)
    if not start <= t < end:
        continue
    if k in ('raw','grid','scan','cycle','odom','model','vel','path'):
        time_points.setdefault(k, []).append(t-start)
    if k=='cycle':
        cycles.append([t-start, *v])
    if k=='model':
        if last_model is not None:
            d=math.dist(v[:2],last_model)
            dist+=d
            if d>1e-4:
                motions.append(t-start)
        last_model=v[:2]

def percent(values):
    """Linear interpolation at (N-1)*q, identical to the local summary."""
    a=sorted(values)
    if not a:
        return None
    def at(q):
        i=(len(a)-1)*q
        j=int(i)
        return round(a[j]+(i-j)*(a[math.ceil(i)]-a[j]),3)
    return dict(n=len(a), p50=at(.50),p95=at(.95),maximum=at(1),sum=round(sum(a),3))

def window(times):
    full=[0.,*times,end-start]
    i=max(range(len(full)-1),key=lambda k:full[k+1]-full[k])
    return dict(n=len(times),hz=round(len(times)/(end-start),3),
                max_gap_s=round(full[i+1]-full[i],4),gap_start_s=round(full[i],3))
def split(low,high):
    items=[v for v in timings if low <= v[0] < high]
    group=[v for v in cycles if low <= v[0] < high]
    selections=[v for t,v in picks if low <= t < high]
    return dict(start_s=low,end_s=high,representation_ms=percent(v[1] for v in group),
                **{k:percent(v[i+1] for v in items) for i,k in enumerate(parts)},
                global_route_ms=percent(v[4] for v in group),
                selection_active_ms=percent(float(v['elapsed_us'])/1000 for v in selections if int(v['candidates'])),
                total_ms=percent(v[-1] for v in group),
                total_gt350=sum(v[-1]>350 for v in group),
                selection_gt350=sum(int(v['elapsed_us'])>350000 for v in selections),
                selected_reasons=dict(Counter(v['reason'] for v in selections)),
                filtered=sum(int(v['filtered_by_return_check_count']) for v in selections),
                query_timeouts=sum(int(v['timeouts']) for v in selections))
assert timings and cycles and motions
# An update may straddle the stop event. Do not count an unfinished cycle.
partial=[v for v in timings if v[0]>cycles[-1][0]]
timings=[v for v in timings if v[0]<=cycles[-1][0]]
report=dict(excluded_trailing_profiles=partial,duration_s=end-start,windows={k:window(v) for k,v in time_points.items()},
            travel_m=dist,last_xy_change_s=motions[-1],longest_stationary_gap_s=window(motions)['max_gap_s'],
            full=split(0,end-start),groups=[split(i,min(i+120,end-start)) for i in range(0,int(end-start),120)])
if len(timings)==len(cycles):
    residuals=[abs(sum(t[1:])-c[1]) for t,c in zip(timings,cycles)]
    report['max_abs_phase_residual_ms']=max(residuals)
    report['consistent_order']=max(residuals)<3 and all(t[0]<=c[0] for t,c in zip(timings,cycles))
with (folder/'phases.csv').open('w',newline='') as stream:
    writer=csv.writer(stream,lineterminator='\n')
    writer.writerow(('profile_s',*parts))
    writer.writerows([[round(v[0],5),*v[1:]] for v in timings])
(folder/'phases.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
print('Observed interval and counts:', end-start,len(cycles),len(timings),len(picks))
print('Motion:',dist,motions[-1],report['longest_stationary_gap_s'])
print('Profile sum agrees in order:',report.get('consistent_order'))
print('Environment and cycle ms:',report['full']['representation_ms'],report['full']['total_ms'])
