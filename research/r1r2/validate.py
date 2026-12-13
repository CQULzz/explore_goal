"""Offline roll-up audit. Reads the lightweight receipt, never starts ROS or the simulator."""
from pathlib import Path
import csv,json,math,hashlib

root=Path(__file__).resolve().parent
def table(name):
    with (root/name).open(encoding='utf-8',newline='') as f:return list(csv.DictReader(f))
def load(name):return json.loads((root/name).read_text())
def check(ok,context):
    if not ok:raise ValueError(context)
def ids(s):return set() if s=='-' else set(s.split('|'))
def count(rows,key):return sum(int(r[key]) for r in rows)
def same(x,y):return math.isclose(float(x),float(y),abs_tol=1e-5)

def main():
    frames=table('r1out/frames.csv')
    live=[r for r in table('r1out/online.csv') if int(r['in_window'])]
    results=load('r1out/summary.json')
    check(len(live)==266 and count(live,'k_evaluated')==21 and count(live,'k_positive')==6,'live counts')
    check(count(live,'m3_return_filtered')==167,'M3 return checks')
    check(sum(r['reason']=='XYTHETA_SEARCH_TIMEOUT' for r in live)==136,'timeout decisions')
    comp=[r for r in frames if r['budget']=='50000' and r['competitive']=='1']
    check(len(comp)==19 and count(comp,'positive_motion')==16,'R1 competition')
    check(all(x['proportional_top']==x['subset_top']==x['max_subset_top'] for x in comp),'R1 ranking')
    check([sum(int(r['any_timeout']) for r in frames if r['budget']==s) for s in ['8000','50000']]==[17,0],'budget audit')
    choices=[r for r in table('r1out/motion.csv') if r['budget']=='50000']
    check(len(choices)==58 and sum(int(r['visible'])==0 for r in choices)==22,'R1 pool')
    for r in choices:
        n=int(r['visible']);k=int(r['K']);g=float(r['G']);cost=float(r['cost'])
        check(n in (0,k) and bool(n)==bool(int(r['origin_measured'])),r)
        check(same(r['proportional'],(g+.5*n/k*int(r['full_N']))/cost) and
              same(r['subset'],(g+.5*int(r['sub_N']))/cost) and same(r['subset'],r['proportional']),r)
    alt=results['floor_sensitivity']
    check(alt['estimated']==20 and alt['became_fully_visible']==18 and len(alt['changed_top_scene_frame_old_new'])==6,'floor sensitivity')
    audit=load('sensor/audit.json');extra=load('sensor/audit_extra.json')
    check(not audit['historical_tunnel']['original_check_pass'],'retain original failed control')
    pairs=list(audit['historical_tunnel']['comparisons'].values())+[audit[c]['P_wait_vs_registered'] for c in ['b3','i55']]
    check(all(z['correct']['accepted'] and not any(z[t]['accepted'] for t in ('shift_x_30cm','shift_y_30cm')) for z in pairs),'registration')
    actions=[x for x in table('r2out/branches.csv') if x['run']!='map']
    phases=table('r2out/phases.csv')
    check(len(actions)==16 and count(actions,'scans')==2052 and count(actions,'timeout')==count(actions,'init_bad')==0,'R2 totals')
    detail=load('r2out/replans.json')
    attrib=table('r2out/attribution.csv')
    check(len(attrib)==16,'paired point ablations')
    for c in ['b3','i55']:
        check(extra[c]['initial_equal'] and extra[c]['scans']==audit[c]['scans'],'initial-state equality')
        check(detail[c+'_p42']['initial_hash']==detail[c+'_p73']['initial_hash'],'prefix digest')
    for r in actions:
        c,mid,k=r['case'],r['run'],r['id']
        p=[x for x in phases if (x['case'],x['run'],x['id'])==(c,mid,k)]
        check(count(p,'ground_cells')==int(r['ground_cells']) and count(p,'new_K')==int(r['actual_K_ever']),r)
        check(same(int(r['ground_cells'])*0.04093567251461988**2,r['area']),r)
        d=detail[c+'_'+mid]
        check(max(abs(j) for j in d['pose_error'])<1e-5,'aligned position')
        plans=d['actions'][k]
        check(ids(plans['actual']['targets'])-ids(d['initial']['targets'])==ids(r['new_Q']),r)
        check(not ids(r['lost_Q']) and not any(x['timeout'] for x in plans.values()),r)
        a,=[z for z in attrib if (z['case'],z['seed'],z['id'])==(c,mid[1:],k)]
        check(a['actual_new_Q']==r['new_Q'] and ids(a['actual_new_Q'])-ids(a['masked_new_Q'])==ids(a['removed_Q']) and int(a['timeout'])==0,a)
        check(int(a['masked_K_ever'])==0 and not ids(a['appeared_Q']),a)
        if c=='b3':check(not ids(a['removed_Q']),a)
        elif k!='wait':check(ids(a['removed_Q'])=={'5562','5662'} and ids(a['masked_new_Q'])==({'5663'} if k=='4365' else set()),a)
        if k=='wait':check(a['dropped']=='0' and a['area']==a['masked_area'] and not ids(r['new_Q']),r)
    for mid in ['p42','p73']:
        t={x['id']:x for x in actions if x['run']==mid}
        check(max(t,key=lambda i:float(t[i]['area']))=='900001','Tunnel coverage')
        check(float(t['4365']['area'])>float(t['4265']['area']) and len(ids(t['4365']['new_Q']))==3 and len(ids(t['4265']['new_Q']))==2,'Indoor comparison')
    h=table('r2out/hindsight.csv')
    check(len(h)==24 and all(x['winner_ratio_score']==x['winner_subset_score'] for x in h if x['label']=='supported'),'hindsight support')
    check(all((x['winner_ratio_score'],x['winner_subset_score'])==('900001','1121') for x in h if x['label']=='measured' and x['case']=='b3'),'hindsight failure')
    check(load('historical/summary.json')['supplement_rows']==14,'O5 held selections')
    print('PASS  R1: 266 decisions / 21 K / 19 competitive / 0 first-choice differences')
    print('PASS  R2: 2 starting states / 8 actions / 2 seeds / 2052 scans / 16 point-removal pairs')
    print('LIMIT Original centered negative control failed. All 12 new world-shift controls rejected.')
if __name__=='__main__':main()
