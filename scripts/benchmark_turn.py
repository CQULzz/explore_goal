#!/usr/bin/env python3
"""Check the T7 oracle and summarize an offline --turn-benchmark capture."""
import argparse
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path

BASE = Path(__file__).resolve().parents[1] / "progress/runs/20261213_104305_S11_offline"
VARIANTS = ("T7", "budget_only", "runtime_params")
EVENTS = {"hidden": "ring+", "low_ne": "A", "bypass": "Q"}


def require(ok, reason):
    if not ok:
        raise SystemExit(reason)


def replay(path):
    def ignore_clock(row):
        row.pop("decision_ms", None)
        return row
    return json.loads((path / "offline_regression_results.json").read_text(encoding="utf-8"),
                      object_hook=ignore_clock)


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--accept", action="store_true", help="require final timing and action targets")
    args = parser.parse_args()
    data = rows(args.run / "turn.csv")
    trace = rows(args.run / "queries.csv")
    base = replay(BASE)
    require(base["decisions"] == 100 and not base["failures"] and replay(args.run) == base,
            "S11 decision, score, evidence or trajectory changed")
    hard = [r for r in trace if r["variant"] == "T7" and r["event"] == "low_ne"
            and r["pass"] in ("window", "relaxed")]
    require([(r["to"], r["pass"], r["termination"]) for r in hard] ==
            [(q, p, "EXHAUSTED") for q in ("103", "104") for p in ("window", "relaxed")],
            "incomplete Q diagnosis")
    n = max(int(r["iter"]) for r in data)
    require(n >= (100 if args.accept else 1) and len(data) == 9 * (n + 1), "incomplete run")
    print("S11 replay matches except decision_ms. T7 hard frame expansions and checks",
          sum(int(r["expanded"]) for r in hard), sum(int(r["checks"]) for r in hard))
    print("variant event n median_ms p95_ms max_ms over350 actions timeouts verified collect_ms verify_ms nav_ms")
    failed = []
    for variant in VARIANTS:
        for event, target in EVENTS.items():
            group = [r for r in data if r["variant"] == variant and r["event"] == event]
            require([int(r["iter"]) for r in group] == list(range(n + 1)), "bad iteration order")
            measured = group[1:]
            costs = sorted(float(r["ms"]) for r in measured)
            require(all(math.isfinite(t) and t > 0 for t in costs), "invalid clock")
            p95 = costs[math.ceil(.95 * n) - 1]
            actions = Counter(r["action"] for r in measured)
            timeouts = sum(int(r["timeouts"]) for r in measured)
            verified = sum(r["verified"] == "1" for r in measured)
            other = [statistics.median(float(r[k]) for r in measured)
                     for k in ("collect_ms", "verify_ms", "navigation_ms")]
            print(variant, event, n, *[round(x, 3) for x in (statistics.median(costs), p95, max(costs))],
                  sum(t > 350 for t in costs), dict(actions), timeouts, verified if variant != "T7" else "-",
                  *[round(t, 4) for t in other])
            if variant == "T7":
                require(actions[target] == n and not timeouts, "T7 timeout or changed target")
                if event == "low_ne":
                    require(all(r["blocked"] == "2" for r in measured), "missing blocked Q")
                    if p95 > 300 or max(costs) > 350:
                        failed.append("T7 low_ne timing")
            elif (verified != n or actions[target] != n or max(costs) > 350 or
                  any(r["navigated"] != "1" for r in measured)):
                failed.append(f"{variant} {event}")
    if failed:
        print("Outside final targets", ", ".join(failed))
        require(not args.accept, "final acceptance failed")


if __name__ == "__main__":
    main()
