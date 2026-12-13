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
    parser.add_argument("--plot", type=Path, help="plot measured T7 low_ne samples against RUN/O1")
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
    print("S11 replay matches except decision_ms. T7 hard frame expansions and checks",
          sum(int(r["expanded"]) for r in hard), sum(int(r["checks"]) for r in hard))
    reference = args.run / "O1"
    require(not args.plot or reference.exists(), "--plot needs the O1 reference")
    if reference.exists():
        keys = ("event", "from", "to", "pass", "termination", "expanded", "checks")

        def signature(records):
            return [tuple(r[k] for k in keys) for r in records if r["variant"] == "T7"]

        require(signature(trace) == signature(rows(reference / "queries.csv")),
                "T7 warmup queries changed from O1")
    summarize(data, args.accept)
    if args.accept:
        print("PASS O4 timing and all three decision sequences")
    if reference.exists():
        print("O1 baseline. Identical full-search warmup sequence, terminations, expansions and checks.")
        original = rows(reference / "turn.csv")
        require(len(original) == len(data), "different O1 sample size")
        summarize(original, False)
        if args.plot:
            plot(args.plot, original, data)


def plot(path, original, current):
    from report_t7 import label, svg

    def times(group):
        return [float(r["ms"]) for r in group if r["variant"] == "T7"
                and r["event"] == "low_ne" and int(r["iter"]) > 0]

    before, after = times(original), times(current)
    ceiling = 100 * math.ceil(max(400, *before, *after) / 100)
    n = len(before)
    items = []
    for ms in (0, 350, ceiling):
        y = 468 - 340 * ms / ceiling
        color = "#a3412b" if ms == 350 else "#52687a"
        items.append(label(72, y + 5, ms, 16, color, "end"))
        items.append(f'<path d="M85 {y} H855" stroke="{color}" stroke-dasharray="5 5"/>')
    items.append(label(874, 473 - 340 * 350 / ceiling, "350 ms 参考线", 16, "#a3412b"))
    for series, name, color in ((before, "O1", "#7956ad"), (after, "O4", "#087b74")):
        for i, ms in enumerate(series):
            x = 90 + 760 * i / max(n - 1, 1)
            y = 468 - 340 * ms / ceiling
            items.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.9" fill="{color}"/>')
        median = statistics.median(series)
        items.append(label(874, 473 - 340 * median / ceiling, f"{name} 中位 {median:.1f} ms",
                           17, color, weight=700))
    items.extend([label(85, 500, "第 1 轮"), label(855, 500, f"第 {n} 轮", anchor="end")])
    svg(path, 526, "困难弯道完整判定耗时（毫秒）",
        f"同机分批回放，每组预热后测量 {n} 轮。每个点表示一次判定，两处目标都需得到朝向阻断证据。", items)


def summarize(data, accept):
    n = max(int(r["iter"]) for r in data)
    require(n >= (100 if accept else 1) and len(data) == 9 * (n + 1), "incomplete run")
    print("variant event n median_ms p95_ms max_ms over350 actions timeouts verified "
          "collect_ms verify_ms nav_ms time_limits expansion_limits")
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
            limits = ["-", "-"]
            if "time_limits" in group[0]:
                require(all(int(r["time_limits"]) + int(r["expansion_limits"]) ==
                            int(r["timeouts"]) for r in group), "unclassified timeout")
                limits = [sum(int(r[k]) for r in measured)
                          for k in ("time_limits", "expansion_limits")]
            else:
                require(not accept, "final capture must classify timeouts")
            verified = sum(r["verified"] == "1" for r in measured)
            other = [statistics.median(float(r[k]) for r in measured)
                     for k in ("collect_ms", "verify_ms", "navigation_ms")]
            print(variant, event, n, *[round(x, 3) for x in (statistics.median(costs), p95, max(costs))],
                  sum(t > 350 for t in costs), dict(actions), timeouts, verified if variant != "T7" else "-",
                  *[round(t, 4) for t in other], *limits)
            if variant == "T7":
                require(actions[target] == n and not timeouts, "T7 timeout or changed target")
                if event == "low_ne":
                    require(all(r["blocked"] == "2" for r in measured), "missing blocked Q")
                    if p95 > 300 or max(costs) > 350:
                        failed.append("T7 low_ne timing")
            elif (verified != n or actions[target] != n or max(costs) > 350 or
                  (event == "low_ne" and any(int(r["blocked"]) + int(r["timeouts"]) != 2
                                             for r in measured)) or
                  any(r["navigated"] != "1" for r in measured)):
                failed.append(f"{variant} {event}")
    if failed:
        print("Outside final targets in this sample", ", ".join(failed))
        require(not accept, "final acceptance failed")


if __name__ == "__main__":
    main()
