"""Offline R2 lidar audit. Read MCAP + recorded scans only. No ROS node or Gazebo."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def metric(x, y):
    """Exact check.py positive metric. Positions are always in world coordinates."""
    distances = np.concatenate([cKDTree(u).query(v)[0] for u, v in [(x, y), (y, x)]])
    median, p95 = np.percentile(distances, [50, 95])
    hit = np.mean(distances < .05)
    return dict(median_m=float(median), p95_m=float(p95), within_5cm=float(hit),
                accepted=bool(hit >= .95 and p95 <= .05))


def compare(x, y):
    # A 30 cm shift is the separation between the Indoor 4265 and 4365 endpoints.
    # Use each horizontal axis, no centering, ICP or new negative-specific tolerance.
    tests = dict(correct=metric(x, y), shift_x_30cm=metric(x, y + [.3, 0, 0]),
                 shift_y_30cm=metric(x, y + [0, .3, 0]))
    require(tests['correct']['accepted'], tests)
    require(not any(tests[k]['accepted'] for k in tests if k != 'correct'), tests)
    return dict(reference_points=len(x), sampled_points=len(y), **tests)


def records(folder, requested):
    meta = [json.loads(line) for line in (folder / 'samples.jsonl').read_text().splitlines()]
    ids = [v['id'] for v in meta]
    require(ids == [r['id'] for r in requested] and len(set(ids)) == len(meta), 'ordered scan IDs')
    require({f.stem for f in folder.glob('*.npy')} == set(ids), 'point-cloud file set')
    require(len({v['sha256'] for v in meta}) == len(meta), 'duplicate cloud')
    require(len({v['trial'] for v in meta}) == 1, 'multiple simulation clocks')
    for r, v in zip(requested, meta):
        path = folder / (r['id'] + '.npy')
        require('source' not in v and sha(path) == v['sha256'], path)
        require(v['config'] == meta[0]['config'], 'mixed world/seed')
        require([float(r[k]) for k in ('x', 'y', 'z', 'roll', 'pitch')] == v['pose'], r)
        require(max(v['check_m'], v['check_rad']) < 1e-5, v)
        x = np.load(path, allow_pickle=False)
        require(x.shape == (v['count'], 3) and 300 <= len(x) <= 192 * 64
                and np.isfinite(x).all() and np.linalg.norm(x - v['pose'][:3], axis=1).max() < 131, path)
    t = np.array([[v[k] for k in ('ack', 'discard', 'stamp')] for v in meta])
    require((np.diff(t.ravel()) > 0).all(), 'non-increasing ack/discard/capture')
    dt = np.diff(t[:, 2])
    return dict(scans=len(meta), unique_sha256=len(set(v['sha256'] for v in meta)),
                min_points=min(v['count'] for v in meta), max_points=max(v['count'] for v in meta),
                world_config=meta[0]['config'], metadata_sha256=sha(folder / 'samples.jsonl'),
                max_state_error_m=max(v['check_m'] for v in meta),
                max_state_error_rad=max(v['check_rad'] for v in meta),
                min_ack_to_discard_s=float(np.min(t[:, 1] - t[:, 0])),
                min_discard_to_capture_s=float(np.min(t[:, 2] - t[:, 1])),
                gazebo_capture_dt_s_min_median_max=np.percentile(dt, [0, 50, 100]).tolist())


def historical(root):
    ref = root / 'sensor/reference'
    observed = root / 'sensor/test01'
    result = records(observed, rows(ref / 'poses.csv'))
    pairs = {}
    for i in range(4):
        x = np.load(ref / f'r{i}.npy')
        y = np.load(observed / f'r{i}.npy')
        z = np.load(observed / f'r{(i-1) % 4}.npy')
        # Keep the failure of the original check exactly as implemented.
        wrong = cKDTree(z - z.mean(0) + x.mean(0)).query(x)[0]
        original = float(np.median(wrong))
        pairs[f'r{i}'] = dict(**compare(x, y), original_centered_wrong_median_m=original,
                              original_centered_negative_pass=bool(original > .08),
                              previous_pose_world=metric(x, z))
        require(not pairs[f'r{i}']['previous_pose_world']['accepted'], 'unshifted previous pose')
    result['comparisons'] = pairs
    result['original_check_pass'] = all(r['original_centered_negative_pass'] for r in pairs.values())
    return result


def registered_scan(scene, pose, event):
    # Use the pair matching the planner start pose, not the older asynchronous HT stamp.
    with (scene / 'events.jsonl').open() as events:
        nearby = [v for v in map(json.loads, events) if v[1] == 'pair'
                  and abs(v[2] - event['stamp']) < 1.5 and v[2] <= event['start']
                  and np.max(np.abs(np.array([v[3], v[4], v[6]]) - pose)) < 1e-6]
    require(len(nearby) > 0, 'missing P in paired odometry')
    ts = max(v[2] for v in nearby)
    with (scene / 'monitor.mcap').open('rb') as f:
        matches = [m for _, _, m in make_reader(f, validate_crcs=True).iter_messages(
            topics=['/registered_scan'], starting_at=int((ts - 1) * 1e9),
            ending_before=int((ts + 1) * 1e9)) if abs(m.publish_time / 1e9 - ts) < 1e-6]
    require(len(matches) == 1, 'ambiguous registered scan')
    msg = deserialize_message(matches[0].data, PointCloud2)
    require(msg.header.frame_id == 'map' and not msg.is_bigendian and
            [(f.name, f.offset) for f in msg.fields[:3]] == [('x', 0), ('y', 4), ('z', 8)], 'scan shape')
    x = np.ndarray((msg.height, msg.width, 3), dtype='<f4', buffer=msg.data,
                   strides=(msg.row_step, msg.point_step, 4)).reshape(-1, 3)
    return matches[0].publish_time, x


def case(root, name):
    folder = root / name
    event = json.loads((folder / 'event.json').read_text())
    scene = root / event['scene']
    p = np.asarray(event['p'])
    full = rows(folder / 'sample.csv')
    result = records(folder / 'cloud', full)
    require(result['world_config']['world'] == sha(scene / 'sim/sensors.world'), 'wrong world')
    require((folder / 'gz.log').read_text().strip().endswith('gzserver exit 0'), 'gzserver exit')
    rate, duration = event['rate'], event['time']
    labels = ['wait'] + [v['id'] for v in event['actions']]
    schedule = []
    branches = {}
    for label in labels:
        req = rows(folder / f'act_{label}.csv')
        schedule.extend(req)
        ts = np.array([float(r['t_s']) for r in req])
        require(len(ts) == rate * duration and np.max(np.abs(
            ts - np.arange(1, len(req) + 1) / rate)) < 1e-9, f'{label} replay timestamps')
        pos = np.array([[float(r[k]) for k in ('x', 'y')] for r in req])
        branches[label] = dict(scans=len(req), max_step_from_P_m=float(np.max(
            np.linalg.norm(np.diff(np.vstack([p[:2], pos]), axis=0), axis=1))),
            end_distance_to_P_m=float(np.linalg.norm(pos[-1] - p[:2])))
    require(schedule == full, 'action schedule does not match scan requests')
    stamp, online = registered_scan(scene, p, event)
    result.update(scene=event['scene'], frame=event['frame'], replay_rate_hz=rate,
                  branch_duration_s=duration, branches=branches, P_stamp_ns=stamp,
                  P_lag_from_ht_s=stamp / 1e9 - event['stamp'],
                  P_wait_vs_registered=compare(online, np.load(folder / 'cloud/pwait_000.npy')))
    diagnostics = json.loads((folder / 'map/diagnostics.json').read_text())['branches']
    initial = diagnostics['initial']
    q = initial['end']['pose']
    result.update(ht_pose_to_P_xy_m=float(np.linalg.norm(p[:2] - q[:2])),
                  ht_pose_to_P_yaw_rad=float(np.abs(np.angle(np.exp(1j * (p[2] - q[5]))))))
    for label, stats in branches.items():
        a = diagnostics['act_' + label]
        b = diagnostics['act_' + label + '_repeat']
        require(a['maps'] == b['maps'], f'{label} repeat HT digests')
        require(a['scans'] == stats['scans'] and a['first'] == initial['last'] + round(1e9 / rate)
                and a['last'] == initial['last'] + duration * 10**9, f'{label} replay time')
        stats['matched_repeat_ht_frames'] = a['ht_frames']
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--out', type=Path, default=Path(__file__).with_name('audit.json'))
    args = parser.parse_args()
    data = dict(historical_tunnel=historical(args.root), b3=case(args.root, 'b3'), i55=case(args.root, 'i55'))
    args.out.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
