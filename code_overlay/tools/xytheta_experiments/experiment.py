"""T8 simulation matrix. Default: print the plan, with no external processes."""
import argparse
import csv
import json
from pathlib import Path

import slope_check
from terrain import BENDS, write_terrains

ROOT = Path(__file__).resolve().parents[2]
DURATION = 600
ARMS = {"native": None, "return": "ROUND_TRIP_ONLY",
        "area": "AREA_SUPPLEMENT", "direction": "DIRECTIONAL_XYTHETA"}
SCENES = (*BENDS, "forest", "campus")
COMMON = dict(ht_enabled=True, ht_directions_calibrated=True, ht_map_timeout=3.0,
              ht_score_semantics="configuration", ht_require_reversible_motion=False,
              ht_exploration_mode="tare_waypoint", xytheta_headings=32,
              xytheta_heading_margin=0.0, ht_unknown_policy="strict",
              ht_min_probability=0.5, xytheta_cycle_search_seconds=0.35,
              max_speed=0.5, max_reverse=0.25, ht_xytheta_observation_seconds=1.5,
              ht_xytheta_lambda=0.5, ht_xytheta_area_proxy_gain=8.0)


def parameters(arm):
    strategy = ARMS[arm]
    result = dict(COMMON, ht_xytheta_exploration_enabled=strategy is not None)
    if strategy:
        result["ht_xytheta_strategy"] = strategy
    return {"/**": {"ros__parameters": result}}


def matrix(scene=None, repeat=None):
    rows = []
    for name in SCENES:
        if scene and name != scene:
            continue
        arms = list(ARMS)
        for n in slope_check.REPEATS:
            if repeat is None or repeat == n:
                for arm in arms:
                    rows.append(dict(run_id=f"{name}_{n}_{arm}", scene=name, repeat=n,
                                     arm=arm, seconds=DURATION, scenario="forest" if name in BENDS else name,
                                     world=f"terrain/{name}.world" if name in BENDS else "CMU_NATIVE",
                                     config=f"params/{arm}.yaml"))
            arms = arms[1:] + arms[:1]
    if not rows:
        raise ValueError("Empty experiment matrix")
    return rows


def write_json(path, data):
    with path.open("x", encoding="utf-8") as stream:
        json.dump(data, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write("\n")


def prepare(folder, rows):
    folder.mkdir(parents=True, exist_ok=False)
    (folder / "params").mkdir()
    for arm in ARMS:
        # JSON is a YAML subset accepted by the existing ROS parameter reader.
        write_json(folder / "params" / f"{arm}.yaml", parameters(arm))
    write_terrains(folder / "terrain")
    write_json(folder / "plan.json", dict(status="PLAN_ONLY", bends=BENDS, trials=rows))
    with (folder / "matrix.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    write_json(folder / "slopes.json", dict(status="PLAN_ONLY", header=slope_check.FIELDS,
                                             trials=slope_check.plan()))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=SCENES)
    parser.add_argument("--repeat", type=int, choices=slope_check.REPEATS)
    parser.add_argument("--output", type=Path, help="New directory. Without --execute, only prepare assets.")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--authorized-simulation-only", action="store_true")
    parser.add_argument("--domain", type=int, help="Dedicated idle ROS domain on an isolated simulation host")
    args = parser.parse_args(argv)
    if args.execute != args.authorized_simulation_only:
        parser.error("Execution requires both explicit simulation flags after user authorization")
    if args.execute and (args.output is None or args.domain is None or not 1 <= args.domain <= 101):
        parser.error("Execution requires --output and --domain 1..101")
    rows = matrix(args.scene, args.repeat)
    if not args.output:
        print(json.dumps(dict(status="PLAN_ONLY", trials=rows), indent=2))
        return
    folder = args.output.resolve()
    prepare(folder, rows)
    if not args.execute:
        print(f"PLAN_ONLY {len(rows)} trials, no processes launched: {folder}")
        return
    from simulation import run_authorized
    run_authorized(folder, rows, args.domain)


if __name__ == "__main__":
    main()
