import json,re,math,collections
from pathlib import Path
d=Path('long')
log=(d/'diagnostic.console.log').read_text().splitlines()
j=list(map(json.loads,(d/'run.jsonl').read_text().splitlines()))
t0=next(r[0] for r in j if r[1:3]==['launch','planner'])
end=next(r[0] for r in j if r[1]=='stop')
events=[json.loads(l) for l in (d/'events.jsonl').read_text().splitlines()]
models=[(r[0]-t0,*r[2:6]) for r in events if r[1]=='model' and t0<=r[0]<end]
motion=[b[0] for a,b in zip(models,models[1:]) if math.dist(a[1:3],b[1:3])>1e-4]
warn=[]; cells=[]; sels=[]
for l in log:
 m=re.search(r'\[(\d+\.\d+)\]',l)
 if not m or not t0<=float(m[1])<end:continue
 t=float(m[1])-t0
 if 'subspace sub out of bound:' in l:
  cells.append([t,*[int(v) for v in l.split('bound:')[-1].split()]])
 if 'cell ind -1 out of bound' in l:warn.append(t)
 if 'XYTHETA_SELECTION ' in l:
  x=dict(re.findall(r'(\w+)=([^ ]+)',l))
  sels.append([t,x['reason'],x['candidates'],x['round_trips'],x['timeouts'],int(x['elapsed_us'])/1000])
def last(k):
 return next(r[2] for r in reversed(events) if r[1]==k and t0<=r[0]<end)
def pos(t):return min(models,key=lambda a:abs(a[0]-t))
latest=max(motion)
stationary=[r for r in sels if r[0]>latest]
def status(k):return dict(collections.Counter(r[2] for r in events if r[1]==k and t0+latest<=r[0]<end))
summary=dict(first_out_of_range=cells[0],out_of_range_count=len(cells),first_position=pos(cells[0][0]),
             x_indices=dict(collections.Counter(r[1] for r in cells)),
             first_warning_s=warn[0],warning_count=len(warn),
             last_xy_motion_s=latest,last_position=models[-1],stationary_s=end-t0-latest,
             stationary_picks=len(stationary),reasons=dict(collections.Counter(x[1] for x in stationary)),
             outcomes=dict(collections.Counter('/'.join(x[2:5]) for x in stationary)),
             motion_after_out_of_range_m=sum(math.dist(a[1:3],b[1:3]) for a,b in zip(models,models[1:]) if a[0]>=cells[0][0]),
             follower=status('ht_follower_status'),mission=status('mission_state'),
             nonzero_commands_after_stop=sum(abs(r[3])+abs(r[4])>1e-5 for r in events if r[1]=='vel' and t0+latest<=r[0]<end),
             last_pick=sels[-1],last_state=last('mission_state'),last_follower=last('ht_follower_status'))
(d/'boundary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(summary)
