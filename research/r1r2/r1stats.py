"""Summarize CMU run logs and fixed-pool R1 comparisons. Does not run ROS or plan motion."""
import argparse
import csv
from collections import Counter
from itertools import groupby
import json
import math
from pathlib import Path
import re
import tempfile
import os
import subprocess

import numpy as np


def save_csv(dest, rows):
    with dest.open('w', encoding='utf-8', newline='') as f:
        out = csv.DictWriter(f, fieldnames=rows[0], lineterminator='\n')
        out.writeheader()
        out.writerows(rows)


def decisions(folder):
    events = [json.loads(s) for s in (folder / 'run.jsonl').read_text().splitlines()]
    start, = [e[0] for e in events if e[1:3] == ['launch', 'planner']]
    stop, = [e[0] for e in events if e[1] == 'stop']
    exits = [e[3] for e in events if e[1] == 'exit']
    assert exits == [0] * 7, exits
    rows = []
    for line in (folder / 'diagnostic.console.log').read_text().splitlines():
        if 'XYTHETA_SELECTION ' not in line:
            continue
        t = float(re.search(r'\[(\d+\.\d+)\]', line)[1])
        rec = dict(s.split('=', 1) for s in line.split('XYTHETA_SELECTION ')[1].split())
        x, y, yaw = map(float, rec['anchor_xyyaw'].split(','))
        tx, ty = map(float, rec['target_xy'].split(','))
        rows.append(dict(scene=folder.name, frame=len(rows)+1, in_window=int(start <= t <= stop),
                         time_s=round(t-start, 6), x=x, y=y, yaw=yaw,
                         target=int(rec['target']), tx=tx, ty=ty, kind=rec['kind'], reason=rec['reason'],
                         log_timeouts=int(rec['timeouts']), log_return_filtered=int(rec['filtered_by_return_check_count'])))
    return rows


def winner(rows, field):
    # xytheta_next_station.h's raw rank, before hysteresis.
    best = None
    for r in rows:
        if r[field] < 1e-9:
            continue
        if best is None or r[field] > best[field] + 1e-12 or (
                abs(r[field]-best[field]) <= 1e-12 and
                (r['cost'] < best['cost'] - 1e-9 or
                 (abs(r['cost']-best['cost']) <= 1e-9 and r['id'] < best['id']))):
            best = r
    return -1 if best is None else best['id']


def ids(s):
    return set() if s == '-' else set(s.split('|'))


def origin(grid_path, info, pose):
    # Same worldToCell as the probe (maps have zero yaw). Never edit the file.
    n = 241
    offset = n*n*8*4
    masks = np.memmap(grid_path, dtype='u1', mode='r', offset=offset, shape=(4,n,n))
    z = np.memmap(grid_path, dtype='<f4', mode='r', offset=offset+4*n*n, shape=(n,n))
    i, j = [math.floor(n*0.5-(value-info[center])/info['res'])
            for value, center in zip(pose, ('cx', 'cy'))]
    assert 0 <= i < n and 0 <= j < n
    valid, physical, obstacle, measured = map(int, masks[:, i, j])
    assert not obstacle and (not measured or math.isfinite(z[i,j]))
    rr, cc = np.ogrid[:n,:n]
    d = np.hypot(rr-i, cc-j)*info['res']
    measured_neighbors = (masks[3] != 0) & (masks[2] == 0) & np.isfinite(z)
    around = z[measured_neighbors & (d <= 0.2)]
    return dict(origin_row=i, origin_col=j, origin_ht=valid, origin_ph=physical,
                origin_ob=obstacle, origin_measured=measured,
                nearest_measured_m=float(np.min(d[measured_neighbors])),
                measured_within_20cm=len(around),
                neighbor_median_m=float(np.median(around)) if len(around) else '',
                neighbor_range_m=float(np.ptp(around)) if len(around) else '')


def origin_check(root, rows):
    # Post hoc sensitivity analysis. Give only the visibility routine a local
    # sensor floor estimate via a private input copy. M3 masks/occupancy, K and
    # directional scores are byte-identical. Never changes exploration maps.
    results = []
    with tempfile.TemporaryDirectory() as tmp:
        copied = Path(tmp)/'probe.bin'
        for r in rows:
            if r['budget'] != 50000 or r['origin_measured']:
                continue
            assert r['visible'] == 0
            item = {k:r[k] for k in ('scene', 'frame', 'id', 'K', 'visible', 'nearest_measured_m',
                                      'measured_within_20cm', 'neighbor_range_m', 'neighbor_median_m')}
            item.update(est_visible='', est_new_Q='', est_sub_N='', est_sub_score='')
            results.append(item)
            if r['measured_within_20cm'] < 5 or r['neighbor_range_m'] > .05:
                continue
            snap = root / r['scene'] / 'snap' / (str(r['frame'])+'.txt')
            data = bytearray(snap.with_suffix('.bin').read_bytes())
            n = 241*241
            src = r['origin_row']*241 + r['origin_col']
            assert data[35*n+src] == 0
            data[35*n+src] = 1
            np.frombuffer(data, dtype='<f4', offset=36*n, count=n)[src] = r['neighbor_median_m']
            copied.write_bytes(data)
            raw = subprocess.check_output([str((root/'probe').resolve()), str(snap), str(copied)],
                                          env=dict(os.environ, R1_EXP='50000'), text=True)
            v, = [s.split() for s in raw.splitlines() if s.startswith('V '+str(r['id'])+' ')]
            assert not int(v[9]) and int(v[4]) == r['full_N']
            assert all(int(s.split()[2]) == 0 for s in raw.splitlines() if s.startswith(('BASE ', 'ALL ')))
            item.update(est_visible=int(v[3]), est_new_Q=v[7], est_sub_N=int(v[5]),
                        est_sub_score=(r['G']+0.5*int(v[5]))/r['cost'])
    return results


def probe_stats(folder, snap, budget, info, pool, native, q):
    table = [s.split() for s in (folder / ('study'+str(budget)) / snap.name).read_text().splitlines()]
    base, = [r for r in table if r[0] == 'BASE']
    full, = [r for r in table if r[0] == 'ALL']
    matches = {r[1]: r for r in table if r[0] == 'V'}
    assert set(matches) == set(pool) | {'-1'}
    assert ids(base[3]) == set(info['unlocked']) and ids(base[4]) == native
    assert len(info['K']) == len(set(info['K'])) == int(base[5])
    assert set(r[1] for r in table if r[0] == 'R') == set(q)
    common = dict(scene=folder.name, frame=int(snap.stem), budget=budget)
    cells = set(info['K'])
    choices = []
    wait = {}
    for key, v in matches.items():
        n, vis, full_n, sub_n, max_n = map(int, v[2:7])
        visible = set(map(int, ids(v[11])))
        assert n == len(cells) and len(visible) == vis and visible <= cells
        ratio = vis/n
        rec = dict(id=int(key), K=n, visible=vis, r=ratio, full_N=full_n, sub_N=sub_n,
                   max_sub_N=max_n, sub_Q=v[7], max_sub_Q=v[8], sub_timeouts=int(v[9]),
                   max_sub_timeouts=int(v[10]))
        pose = info['p'] if key == '-1' else (pool[key]['x'], pool[key]['y'])
        rec.update(origin(snap.with_suffix('.bin'), info, pose))
        assert rec['origin_measured'] or vis == 0
        if key == '-1':
            wait = rec
            continue
        b = pool[key]
        g, c = b['G'], b['cost']
        assert math.isclose(c, b['t1']+b['t2']+1.5, abs_tol=1e-6)
        assert math.isclose(b['score'], (g+0.5*b['r']*b['N'])/c, abs_tol=1e-6)
        assert key in native or key not in q
        choices.append(dict(**common, **rec, synthetic=int(key not in q),
                            x=b['x'], y=b['y'], yaw=b['yaw'], G=g, cost=c,
                            logged_r=b['r'], logged_N=b['N'], logged_score=b['score'],
                            direct=g/c, proportional=(g+0.5*ratio*full_n)/c,
                            subset=(g+0.5*sub_n)/c, max_subset=(g+0.5*max_n)/c))
    assert wait and choices
    if budget == 50000:
        assert not any(int(t) for t in (base[2], full[2], full[5]))
        assert all(a['sub_timeouts'] == a['max_sub_timeouts'] == 0 for a in choices+[wait])
    frames = dict(**common, k_cells=len(cells), x=info['p'][0], y=info['p'][1],
                  online_selected=info['selection'], online_base_Q=base[4], online_full_new_Q=base[3],
                  online_whole_N=info['whole'], base_Q=base[1], full_new_Q=full[1],
                  max_base_Q=full[3], max_full_new_Q=full[4], base_timeouts=int(base[2]),
                  full_timeouts=int(full[2]), max_base_plus_full_timeouts=int(full[5]),
                  any_timeout=int(any(int(t) for t in (base[2], full[2], full[5])) or
                                  any(a['sub_timeouts']+a['max_sub_timeouts'] for a in choices+[wait])),
                  n=len(choices), competitive=int(len(choices) >= 2),
                  visible_contrast=int(len({a['visible'] for a in choices}) > 1),
                  positive_motion=int(any(a['sub_N'] > 0 for a in choices)),
                  partial_motion=sum(0 < a['visible'] < a['K'] for a in choices),
                  **{k+'_top': winner(choices, k) for k in ('logged_score', 'direct', 'proportional', 'subset', 'max_subset')})
    return frames, choices, dict(**common, **wait)


def audit(folder):
    from paths import trace
    logs = decisions(folder)
    snaps = sorted((folder/'snap').glob('*.txt'), key=lambda p: int(p.stem))
    assert len(logs) == len(snaps) > 0
    frames, choices, wait = [], [], []
    for rec, snap in zip(logs, snaps):
        assert int(snap.stem) == rec['frame']
        lines = [s.split() for s in snap.read_text().splitlines()]
        h = lines[0]
        assert h[0] == 'F'
        idx = int(h[6])
        assert idx == rec['target'] or (idx == -1 and rec['kind'] == 'TARE_NAVIGATION')
        assert math.dist(tuple(map(float, h[10:13])), (rec['x'], rec['y'], rec['yaw'])) < 1e-4
        a = [s for s in lines if s[0] == 'A']
        native = {r[1] for r in a if r[2] == '1'}
        reasons = Counter(r[4] for r in a)
        k = [s for s in lines if s[0] == 'K']
        assert len(k) <= 1
        assert len(native) == int(h[9])
        assert reasons['DEFERRED_RETURN_SEARCH_TIMEOUT'] == int(h[8])
        assert reasons['DEFERRED_OUTBOUND_SEARCH_TIMEOUT'] + int(h[8]) == int(h[7])
        b = [r for r in lines if r[0] == 'B' and r[3] == '1']
        rec.update(m3_inputs=len(a), m3_timeouts=int(h[7]), m3_return_filtered=int(h[8]),
                   m3_roundtrips=len(native), eligible=len(b), k_evaluated=len(k),
                   k_positive=int(bool(k) and float(k[0][2]) > 0))
        if k:
            assert rec['in_window']
            info, pool, tr, q = trace(snap)
            assert len(pool) == len(b) and len(q) == len(a)
            assert all((key, leg) in tr for key in pool for leg in [0, 1])
            assert [x for x in pool if pool[x]['sel']] == [str(idx)]
            for budget in (8000, 50000):
                f, c, w = probe_stats(folder, snap, budget, info, pool, native, q)
                frames.append(f)
                choices.extend(c)
                wait.append(w)
    return logs, frames, choices, wait


def runs(seq, pred):
    return [len(list(g)) for yes, g in groupby(seq, key=pred) if yes]


def cluster(seq, radius=1.0):
    # Chronological grouping with a fixed first anchor, i.e. no DBSCAN chaining.
    anchors = []
    for row in seq:
        xy = row['x'], row['y']
        if not any(math.dist(xy, a) <= radius for a in anchors):
            anchors.append(xy)
    return len(anchors)


def overview(rows):
    supp = [r for r in rows if r['kind'] == 'SUPPLEMENT_VIEWPOINT']
    timeout = runs(rows, lambda r: r['reason'] == 'XYTHETA_SEARCH_TIMEOUT')
    return dict(frames=len(rows), reasons=dict(Counter(r['reason'] for r in rows)),
                kinds=dict(Counter(r['kind'] for r in rows)),
                supplement_contiguous_runs=runs(rows, lambda r: r['kind'] == 'SUPPLEMENT_VIEWPOINT'),
                supplement_sites_1m=cluster(supp), longest_timeout_run=max(timeout, default=0),
                repeated_xy_1cm=sum(math.hypot(a['x']-b['x'], a['y']-b['y']) < .01
                                    for a, b in zip(rows, rows[1:])))


def summarize(logs, frames, choices, wait):
    online = [r for r in logs if r['in_window']]
    out = dict(all_log_records=len(logs), **overview(online))
    for name in ('m3_inputs', 'm3_timeouts', 'm3_return_filtered', 'm3_roundtrips', 'eligible',
                 'k_evaluated', 'k_positive'):
        out[name] = sum(r[name] for r in online)
    out.update(m3_frames_with_timeout=sum(r['m3_timeouts'] > 0 for r in online),
               eligible_frames=sum(r['eligible'] > 0 for r in online),
               eligible_competitive_frames=sum(r['eligible'] >= 2 for r in online),
               k_sites_1m=cluster(r for r in online if r['k_evaluated']),
               positive_k_sites_1m=cluster(r for r in online if r['k_positive']))
    for budget in (8000, 50000):
        f = [r for r in frames if r['budget'] == budget]
        a = [r for r in choices if r['budget'] == budget]
        w = [r for r in wait if r['budget'] == budget]
        out[str(budget)] = dict(
            K_frames=len(f), competitive=sum(r['competitive'] for r in f),
            K_frames_with_full_new_Q=sum(r['full_new_Q'] != '-' for r in f),
            positive_motion_frames=sum(r['positive_motion'] for r in f),
            positive_competitive=sum(r['competitive'] * r['positive_motion'] for r in f),
            contrast_frames=sum(r['visible_contrast'] for r in f),
            positive_contrast_frames=sum(r['visible_contrast'] * r['positive_motion'] for r in f),
            motion_count=len(a), synthetic_count=sum(r['synthetic'] for r in a),
            visible_zero=sum(r['visible'] == 0 for r in a), visible_full=sum(r['visible'] == r['K'] for r in a),
            visible_partial=sum(r['partial_motion'] for r in f),
            zero_by_missing_origin=sum(not r['origin_measured'] for r in a),
            zero_after_ray_test=sum(r['origin_measured'] and not r['visible'] for r in a),
            wait_partial_frames=[r['frame'] for r in w if 0 < r['visible'] < r['K']],
            base_timeouts=sum(r['base_timeouts'] for r in f), full_timeouts=sum(r['full_timeouts'] for r in f),
            timeout_frames=[r['frame'] for r in f if r['any_timeout']],
            ratio_subset_score_differences=sum(abs(r['proportional']-r['subset']) > 1e-9 for r in a),
            ratio_subset_top_changes=[r['frame'] for r in f if r['proportional_top'] != r['subset_top']],
            max_base_changes=[r['frame'] for r in f if r['base_Q'] != r['max_base_Q']],
            max_full_changes=[r['frame'] for r in f if r['full_new_Q'] != r['max_full_new_Q']],
            max_partial_Q_changes=[[r['frame'], r['id']] for r in a if r['sub_Q'] != r['max_sub_Q']],
            max_N_changes=sum(r['sub_N'] != r['max_sub_N'] for r in a),
            max_subset_top_changes=[r['frame'] for r in f if r['subset_top'] != r['max_subset_top']],
            direct_to_subset_changes=[r['frame'] for r in f if r['direct_top'] >= 0 and r['direct_top'] != r['subset_top']],
            direct_no_target=[r['frame'] for r in f if r['direct_top'] < 0],
            logged_raw_to_subset_changes=[r['frame'] for r in f if r['logged_score_top'] != r['subset_top']],
            logged_raw_to_committed_changes=[r['frame'] for r in f if r['logged_score_top'] != r['online_selected']],
            online_to_probe_base_changes=[r['frame'] for r in f if r['online_base_Q'] != r['base_Q']])
    for field in ('base_Q', 'full_new_Q', 'subset_top'):
        out[field+'_changed_8000_to_50000'] = [a['frame'] for a, b in zip(frames[::2], frames[1::2])
                                              if a[field] != b[field]]
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--history', type=Path, help='Optional O5 long run directory')
    parser.add_argument('--origin-check', action='store_true', help='Run optional floor sensitivity probe')
    parser.add_argument('--out', type=Path, default=Path('r1out'))
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    results = {}
    all_rows = [[] for _ in range(4)]
    for scene in ['tunnel', 'indoor']:
        rows = audit(args.root/scene)
        results[scene] = summarize(*rows)
        for dst, src in zip(all_rows, rows):
            dst.extend(src)
    for name, table in zip(['online', 'frames', 'motion', 'wait'], all_rows):
        save_csv(args.out / (name+'.csv'), table)
    if args.origin_check:
        sens = origin_check(args.root, all_rows[2])
        save_csv(args.out/'floor_sensitivity.csv', sens)
        estimates = {(r['scene'], r['frame'], r['id']): r['est_sub_score'] for r in sens}
        used = [r for r in sens if r['est_visible'] != '']
        scored, changed, excluded = [], [], []
        for f in all_rows[1]:
            if f['budget'] != 50000 or not f['competitive']:
                continue
            scene, frame = f['scene'], f['frame']
            choices = [dict(r, estimated=estimates.get((scene, frame, r['id']), r['subset']))
                       for r in all_rows[2] if r['budget'] == 50000 and
                       r['scene'] == scene and r['frame'] == frame]
            if any(a['estimated'] == '' for a in choices):
                excluded.append([scene, frame])
                continue
            est = winner(choices, 'estimated')
            scored.append([scene, frame])
            if est != f['subset_top']:
                changed.append([scene, frame, f['subset_top'], est])
        results['floor_sensitivity'] = dict(
            unmeasured_origins=len(sens), estimated=len(used),
            became_fully_visible=sum(r['est_visible'] == r['K'] for r in used),
            still_zero=sum(r['est_visible'] == 0 for r in used),
            comparable_competitive_frames=len(scored), excluded=excluded,
            changed_top_scene_frame_old_new=changed)

    if args.history:
        hist = [r for r in decisions(args.history) if r['in_window']]
        results['O5'] = overview(hist)
        save_csv(args.out/'o5_supplement.csv', [r for r in hist if r['kind'] == 'SUPPLEMENT_VIEWPOINT'])
    (args.out/'summary.json').write_text(json.dumps(results, indent=2, ensure_ascii=False)+'\n')
    print(json.dumps(results, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
