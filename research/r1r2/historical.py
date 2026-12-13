"""Independent audit of the historical O5 Tunnel run. Python standard library only."""
from collections import Counter
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import re

def dump(rows, path):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

def read_jsonl(path):
    with path.open(encoding="utf-8") as f:
        for line in f:
            yield json.loads(line)

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", nargs="?", type=Path, default=Path("../cmu_shift_p1/long"))
    ap.add_argument("--out", type=Path, default=Path("historical"))
    args = ap.parse_args()
    root = args.folder
    args.out.mkdir(parents=True, exist_ok=True)
    journal = list(read_jsonl(root / "run.jsonl"))
    start = next(r[0] for r in journal if r[1:3] == ["launch", "planner"])
    stop = next(r[0] for r in journal if r[1] == "stop")
    picks = []
    after_stop = 0
    for line in (root / "diagnostic.console.log").read_text().splitlines():
        if "XYTHETA_SELECTION " not in line and "O4_VERIFY " not in line:
            continue
        t = float(re.search(r"\[(\d+\.\d+)\]", line).group(1))
        fields = dict(re.findall(r"(\w+)=([^ ]+)", line))
        if "XYTHETA_SELECTION " in line:
            if start <= t < stop:
                picks.append(dict(fields, t=t, xy=tuple(map(float, fields["target_xy"].split(","))),
                                  pose=tuple(map(float, fields["anchor_xyyaw"].split(",")))[:2], verified=[]))
            elif t >= stop:
                after_stop += 1
        elif picks and t < stop and fields["heartbeat"] == "0":
            picks[-1]["verified"].append((t, fields["success"], fields["reason"]))
    tracks = {"model": [], "odom": []}
    paths = []
    reached = []
    maps = []
    cycles = []
    for t, key, *values in read_jsonl(root / "events.jsonl"):
        if not start <= t < stop:
            continue
        if key == "model":  # Wall time, Gazebo robot XY, not the lidar pose.
            tracks[key].append((t, values[:2]))
        elif key == "odom":
            tracks[key].append((values[0], values[1:3]))
        elif key == "path":
            paths.append((values[0], values[1]))
        elif key == "ht_follower_status" and values[0] == "GOAL_REACHED":
            reached.append(t)
        elif key == "grid":
            maps.append((t, values[0]))
        elif key == "cycle":
            cycles.append(t)
    assert len(picks) == len(cycles) == 597
    assert all(p["t"] <= c < n["t"] for p, c, n in zip(picks, cycles, picks[1:]))
    assert picks[-1]["t"] <= cycles[-1] < stop
    chosen = []
    segments = []
    for i, p in enumerate(picks):
        if p["kind"] != "SUPPLEMENT_VIEWPOINT":
            continue
        assert p["reason"] in ("SELECTED_SUPPLEMENT_OBSERVATION", "SELECTED_BY_HYSTERESIS_COMMITMENT")
        assert len(p["verified"]) == 1
        v, success, reason = p["verified"][0]
        assert success == "1" and reason == p["reason"] and p["t"] <= v < cycles[i]
        prefix = [path for t, path in paths if v <= t <= cycles[i]]
        assert len(prefix) == 1 and len(prefix[0]) > 1
        if not segments or i != segments[-1][-1] + 1 or p["xy"] != picks[i-1]["xy"]:
            segments.append([])
        segments[-1].append(i)
        chosen.append(dict(frame=i+1, segment=len(segments), t_s=round(p["t"]-start, 4), reason=p["reason"],
                           target=p["target"], x=p["xy"][0], y=p["xy"][1], anchor_x=p["pose"][0],
                           anchor_y=p["pose"][1], verified=int(success), path_samples=len(prefix[0]),
                           prefix_end_to_target_m=round(math.dist(prefix[0][-1][:2], p["xy"]), 4)))
    rows = []
    for j, indices in enumerate(segments):
        a, b = indices[0], indices[-1] + 1
        p, nxt = picks[a], picks[b]
        xy = p["xy"]
        row = dict(segment=j+1, first_frame=a+1, last_frame=b, n=b-a, target=p["target"], x=xy[0], y=xy[1],
                   start_s=round(p["t"]-start, 4), end_s=round(nxt["t"]-start, 4),
                   next_anchor_to_target_m=round(math.dist(nxt["pose"], xy), 4))
        hits = [t for t in reached if cycles[a] <= t < nxt["t"]]
        row["goal_reached_samples"] = len(hits)
        row["goal_reached_first_s"] = round(hits[0]-start, 4) if hits else ""
        row["newer_ht_after_reached"] = sum(hits[0] < stamp <= t < nxt["t"] for t, stamp in maps) if hits else 0
        for key, track in tracks.items():
            for label, end in (("active", nxt["t"]), ("10s", p["t"]+10)):
                assert end < stop
                distances = [(math.dist(pos, xy), t) for t, pos in track if p["t"] <= t < end]
                md, tm = min(distances)
                row[key+"_"+label+"_min_m"] = round(md, 4)
                row[key+"_"+label+"_at_s"] = round(tm-p["t"], 4)
                row[key+"_"+label+"_within_035"] = int(md <= .35)
        rows.append(row)
    result = dict(source="O5 Tunnel full", duration_s=round(stop-start, 4), selection_rows=len(picks),
                  after_stop_excluded=after_stop, reasons=dict(Counter(p["reason"] for p in picks)),
                  kinds=dict(Counter(p["kind"] for p in picks)), supplement_rows=len(chosen),
                  supplement_hysteresis=sum("HYSTERESIS" in r["reason"] for r in chosen),
                  supplement_verified_with_prefix=len(chosen), consecutive_same_xy_segments=len(rows),
                  consecutive_any_supplement_runs=sum(i == 0 or picks[i-1]["kind"] != "SUPPLEMENT_VIEWPOINT"
                      for i, p in enumerate(picks) if p["kind"] == "SUPPLEMENT_VIEWPOINT"),
                  segments_with_goal_reached=sum(bool(r["goal_reached_samples"]) for r in rows),
                  proximity_counts={k:sum(r[k] for r in rows) for k in rows[0] if k.endswith("_within_035")},
                  source_sha256={name:hashlib.sha256((root / name).read_bytes()).hexdigest()
                                 for name in ["diagnostic.console.log", "run.jsonl", "events.jsonl"]})
    dump(chosen, args.out / "selections.csv")
    dump(rows, args.out / "segments.csv")
    (args.out / "summary.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))

if __name__ == "__main__":
    main()
