"""Plan paired slope trials or score independent ground-truth traces offline."""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path

from terrain import SLOPES

REPEATS = (1, 2, 3, 4)
ACTIONS = ("forward", "reverse")
FIELDS = ("source", "slope_deg", "start_yaw_deg", "repeat", "action",
          "t_s", "x_m", "y_m", "z_m", "yaw_rad", "roll_rad", "pitch_rad", "collision")


def plan():
    return [(angle, yaw, repeat, action) for angle in SLOPES
            for yaw in (0, 180) for repeat in REPEATS for action in ACTIONS]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def predictions(file):
    scores = {}
    with file.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            angle = int(row["gradient_along_plus_X_deg"])
            channels = [float(row[f"HT_yaw_{i}_deg"]) for i in range(0, 360, 45)]
            if angle in scores or not all(0 <= p <= 1 for p in channels):
                raise ValueError("Invalid or duplicate slope scores")
            scores[angle] = channels
    if not set(SLOPES).issubset(scores):
        raise ValueError("Missing slope scores")
    return scores


def verdict(key, samples):
    # Classify from motion and contacts only. Scores are unavailable here.
    slope, yaw, _, action = key
    heading = math.radians(yaw)
    sign = (1 if action == "forward" else -1) * (1 if yaw == 0 else -1)
    _, x0, y0, z0, yaw0, roll0, pitch0, _ = samples[0]
    if (samples[0][0] != 0 or math.hypot(x0, y0) > 0.05 or
            abs(wrap(yaw0-heading)) > math.radians(2) or abs(roll0) > math.radians(2) or
            abs(pitch0 + math.cos(heading)*math.radians(slope)) > math.radians(3)):
        raise ValueError(f"Wrong start pose: {key}")
    # Reject a second recording appended under the same trial key, even
    # when the first recording reached its target before the duplicate.
    if any(not 0 < b[0] - a[0] <= 0.51 for a, b in zip(samples, samples[1:])):
        raise ValueError(f"Nonmonotonic or missing samples: {key}")
    for t, x, y, z, psi, roll, pitch, collision in samples:
        if collision or abs(roll) > math.radians(30) or abs(pitch) > math.radians(45):
            return "contact_or_tilt"
        if abs(y-y0) > 0.3 or abs(wrap(psi-heading)) > math.radians(15):
            return "drift"
        if abs((z-z0) - (x-x0)*math.tan(math.radians(slope))) > 0.15:
            return "off_slope"
        if sign*(x-x0) >= 2.0 and t <= 12:
            return "pass"
        if t >= 12:
            return "timeout"
    raise ValueError(f"Truncated trace: {key}")


def analyze(traces, score_file):
    records = defaultdict(list)
    sources = set()
    expected = set(plan())
    with traces.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != list(FIELDS):
            raise ValueError("Unexpected trace header")
        for row in reader:
            if None in row or None in row.values():
                raise ValueError("Unexpected trace column count")
            key = (int(row["slope_deg"]), int(row["start_yaw_deg"]),
                   int(row["repeat"]), row["action"])
            sources.add(row["source"])
            values = tuple(float(row[name]) for name in FIELDS[5:])
            if key not in expected or not all(map(math.isfinite, values)) or values[-1] not in (0, 1):
                raise ValueError(f"Invalid sample: {key}")
            records[key].append(values)
    if len(sources) != 1 or not sources <= {"DYNAMIC_SIMULATION", "SYNTHETIC_CONSTRUCTED"}:
        raise ValueError("Require one independent source, no CMU kinematic or mixed traces")
    scores = predictions(score_file)
    rows = []
    for key, samples in sorted(records.items()):
        angle, yaw, repeat, action = key
        partner = records.get((angle, yaw, repeat, ACTIONS[1-ACTIONS.index(action)]))
        if not partner:
            raise ValueError(f"Missing paired action: {key}")
        a, b = samples[0], partner[0]
        if (math.dist(a[1:4], b[1:4]) > 0.05 or
                any(abs(wrap(a[i] - b[i])) > math.radians(2) for i in range(4, 7))):
            raise ValueError(f"Mismatched paired poses: {key}")
        reason = verdict(key, samples)
        body = scores[angle][yaw // 45]
        opposite = scores[angle][(yaw // 45 + 4) % 8]
        rows.append(dict(slope_deg=angle, yaw_deg=yaw, repeat=repeat, action=action,
                         outcome=reason, body=body, opposite=opposite, both=min(body, opposite)))
    metrics = []
    for angle in SLOPES:
        for action in ACTIONS:
            group = [r for r in rows if r["slope_deg"] == angle and r["action"] == action]
            if not group:
                continue
            passed = sum(r["outcome"] == "pass" for r in group)
            for rule in ("body", "opposite", "both"):
                fp = sum(r[rule] >= .5 and r["outcome"] != "pass" for r in group)
                fn = sum(r[rule] < .5 and r["outcome"] == "pass" for r in group)
                failed = len(group) - passed
                metrics.append(dict(slope_deg=angle, action=action, rule=rule, count=len(group),
                                    passed=passed, pass_rate=passed/len(group),
                                    false_positive=fp, false_negative=fn,
                                    fpr=fp/failed if failed else None, fnr=fn/passed if passed else None))
    return dict(source=sources.pop(), missing_trials=sorted(expected-set(records)),
                metrics=metrics, trials=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traces", type=Path)
    parser.add_argument("--scores", type=Path)
    args = parser.parse_args()
    if bool(args.traces) != bool(args.scores):
        parser.error("Supply both --traces and --scores")
    data = (analyze(args.traces, args.scores) if args.traces else
            dict(status="PLAN_ONLY", header=FIELDS, trials=plan()))
    print(json.dumps(data, indent=2, allow_nan=False))
    return 2 if data.get("missing_trials") else 0


if __name__ == "__main__":
    raise SystemExit(main())
