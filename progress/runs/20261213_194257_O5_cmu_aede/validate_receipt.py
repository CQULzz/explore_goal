"""Check O5 derived evidence with Python 3.9+. No ROS, CUDA or raw bags needed."""
import csv
import json
import math
from pathlib import Path
import statistics

HERE = Path(__file__).resolve().parent


def load(name):
    return json.loads((HERE / (name + ".json")).read_text(encoding="utf-8"))


def rows(name):
    with (HERE / (name + ".csv")).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def close(a, b):
    return math.isclose(float(a), float(b), abs_tol=2e-6)


def main():
    accepted = load("acceptance")
    frozen = load("frozen")
    replay = load("equivalence")
    logs = load("local_archives")
    inputs = load("inputs")
    stats = load("loop")
    phases = load("phases")
    video = load("verification")
    source = frozen["tree/tools/ht_cupy_bridge/warmup_cupy_mapper.py"]
    require(source == replay["sha256"]["warmup_cupy_mapper.py"], "different warmup code")
    require(logs["cold_before"]["sha256"] == replay["sha256"]["monitor.mcap"], "replay bag differs")
    require(replay["passed"] and replay["selected_pairs"] == 25, "replay missing")
    for key in ["repeat_baseline", "preheated"]:
        result = replay[key]
        require(result["frames"] == replay["baseline"]["frames"] and len(result["frames"]) == 25
                and result["shifts"] == 15, "trajectory mismatch")
        for layer in ("center", "base_rotation", "elevation_map", "observation_stamps",
                      "observation_variances", "normal_map", "elevation", "variance",
                      "observation_age", "observation_variance"):
            r = result["diffs"][layer]
            require(r["elements"] > 0 and r["unequal"] == r["nan_mask_mismatch"] == r["max_abs"] == 0,
                    "different values or NaNs in " + layer)
    require(inputs["paired_before"]["cache_digest"][0] == inputs["paired_after"]["cache_digest"][0],
            "different initial cache")
    shifts = rows("first_shifts")
    maps = rows("map_window")
    kernels = rows("kernel_cache")
    require(len({k["file"] for k in kernels}) == len(kernels) == 14, "missing rolling kernel")
    require(set(accepted["cold_kernels"]) == {k["file"] for k in kernels if k["first_before_shift"] == "1"}
            and accepted["ready_cold_digest_matches"] == len(accepted["cold_kernels"]) == 12,
            "cold kernel accounting")
    for k in kernels:
        require((k["before_ready"], k["after_ready"], k["full_ready"]) == ("0", "1", "1"),
                "rolling kernel not prepared")
    for run, key in [("paired_before", "before"), ("paired_after", "after"), ("long", "full")]:
        evidence = accepted[key]
        info = inputs[run]
        require(info["sim_inputs"] == inputs["paired_before"]["sim_inputs"], "different sim")
        require(info["localhost_only"] and info["domain"] == 93 and info["velocity"] == "/aede_o4/sim_velocity",
                "unexpected simulation profile")
        require(logs[run]["chunk_crcs"] == "passed" and logs[run]["messages"] > 0, "no capture check")
        require(sorted(evidence["sim_clean"]) == sorted(["vehicleSimulator", "sensorScanGeneration",
                "terrainAnalysis", "terrainAnalysisExt", "gzserver"]) and not evidence["sim_failed"]
                and not evidence["escalation"], "simulator shutdown")
        roles = {"monitor", "mapper", "sim", "decimate"}
        if key == "full":
            roles.update({"planner", "follower", "ht"})
        require(evidence["exits"] == dict.fromkeys(roles, 0), "process exit")
        trials = [r for r in shifts if r["run"] == run]
        require([int(r["index"]) for r in trials] == list(range(1, 15)), "incomplete shift log")
        require(close(evidence["first_ms"], trials[0]["ms"]) and evidence["first_ms"] > 0 and
                close(evidence["later_median_ms"], statistics.median(float(z["ms"]) for z in trials[1:])),
                "timing mismatch")
        if key != "before":
            require(evidence["first_ms"] < 350 and all(int(r["created"]) == 0 for r in trials),
                    "first move blocked or new kernels created")
            require(info["cache_digest"][2] == info["cache_digest"][3], "cache changed during motion")
        for stream in (["raw", "grid"] if key == "full" else ["raw"]):
            times = [float(r["relative_to_first_shift_s"]) for r in maps
                     if r["run"] == run and r["stream"] == stream]
            gap = min(x for x in times if x > evidence["first_ms"]/1000) - max(x for x in times if x < 0)
            require(close(evidence[("ht" if stream == "grid" else "raw")+"_gap_at_first_s"], gap)
                    and (key == "before" or gap < 3), "map gap mismatch")
    require(accepted["before"]["first_ms"] > accepted["after"]["first_ms"] and
            accepted["before"]["raw_gap_at_first_s"] > accepted["after"]["raw_gap_at_first_s"],
            "no benefit in controlled pair")
    require(accepted["full"]["cache"][0] == 0 and 600 <= accepted["full"]["wall_s"] <= 602 and
            close(accepted["full"]["model_travel_m"], stats["model"]["distance"]) and
            stats["issued"] > 0 and stats["model"]["distance"] > 0, "closed loop incomplete")
    require(video["video"]["decoded_all"] and video["mcap"]["sha256"] == logs["long"]["monitor.mcap"],
            "capture or playback incomplete")
    cycles, searches = rows("cycles"), rows("search")
    require(len(cycles) == stats["cycle_ms"][0] and len(searches) == stats["planner"]["selection_ms"][0],
            "wrong sample counts")
    require(sum(float(v["overall_ms"]) > 350 for v in cycles) == stats["over350_cycle"] and
            sum(float(v["ms"]) > 350 for v in searches) == stats["planner"]["over350"], "timing counts")
    for field in ("candidates", "round_trips", "filtered_by_return_check_count", "timeouts"):
        require(sum(int(r[field]) for r in searches) == stats["planner"][field], "counts differ for "+field)
    require(phases["windows"]["grid"]["n"] == stats["grid"] and
            phases["windows"]["raw"]["n"] == stats["raw"], "stream counts")
    print("PASS: 3 trials, 42 timed shifts, 14 kernels, 25 matched frames, MCAP receipts, video and runtime counts")


if __name__ == "__main__":
    main()
