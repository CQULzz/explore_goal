"""Explicit opt-in adapter for the pinned Jazzy CMU/Gazebo trial harness."""
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys

from experiment import ARMS, DURATION, ROOT, write_json
from terrain import BENDS

MODEL_SHA = "0a79b865d012aa633fbb9913fc4031908dfe188ec9e161ef5a3fbb34a3f8c4d4"
TOPICS = ("/endurance/registered_scan /state_estimation /state_estimation_at_scan /tf /tf_static "
          "/cmd_vel /way_point /ht_xytheta_path /tare_native_waypoint /ht_route_goal "
          "/tare_coverage_route /ht_execution_status /ht_follower_status /ht_execution_rejected_edge "
          "/ht_navigation_allowed /mission_state /mission_completed /runtime /runtime_breakdown "
          "/exploration_finish /ht_traversability/global_local /collision_cloud /rosout")


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def frozen_inputs(folder, rows):
    if not (ROOT / ".git").is_file():
        raise RuntimeError("Require a linked simulation development worktree")
    gitdir = (ROOT / (ROOT / ".git").read_text().strip().removeprefix("gitdir: ")).resolve()
    if (gitdir / "HEAD").read_text().strip() != "ref: refs/heads/codex/xytheta-exploration":
        raise RuntimeError("Wrong development branch")
    if any(os.getenv(k) for k in ("HT_XYTHETA_SIM_WORLD", "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS")):
        raise RuntimeError("Use an isolated simulation environment without inherited overrides")
    cmu, cupy = (Path(os.environ[key]) for key in ("HT_SIM_WS", "HT_CUPY_WS"))
    if not cmu.is_absolute() or not cupy.is_absolute():
        raise ValueError("Absolute simulation workspace paths required")
    bridge = ROOT / "tools/ht_cupy_bridge"
    tare = ROOT / "install_standalone/tare_planner"
    planner = tare / "lib/tare_planner/tare_planner_node"
    model = bridge / "student_best_epoch_weights.pth"
    inputs = [Path("/opt/ros/jazzy/setup.bash"), cmu / "install/setup.bash", cupy / "install/setup.bash",
              cmu / "install/vehicle_simulator/lib/vehicle_simulator/vehicleSimulator",
              ROOT / "install_standalone/setup.bash", planner, tare / "lib/tare_planner/xytheta_follower",
              tare / "share/tare_planner/explore_ht.launch.py",
              cupy / "install/elevation_mapping_cupy/lib/elevation_mapping_cupy/elevation_mapping_node",
              cupy / "config/trial_core.yaml", cupy / "config/trial_setup.yaml", cupy / "config/trial_plugins.yaml",
              model, bridge / "assets/lidar_downward.sdf", bridge / "cupy_to_ht.py",
              bridge / "cmu_xytheta.launch.py", bridge / "cmu_vehicle_downward.launch.py",
              bridge / "gz_sim_direct.launch.py", folder / "plan.json"]
    inputs.extend(ROOT / "presentations" / f"{name}.py" for name in
                  ("run_scheduled_comparison", "benchmark_probe", "paired_probe", "endurance_probe",
                   "stage_garage_pose"))
    for path in (ROOT / "src/tare_planner/include", ROOT / "src/tare_planner/src",
                 ROOT / "tools/xytheta_experiments", bridge, folder / "params", folder / "terrain"):
        inputs.extend(p for p in path.rglob("*") if p.suffix in (".h", ".cpp", ".py", ".sdf", ".world", ".dae", ".yaml"))
    for scene in {r["scenario"] for r in rows}:
        inputs += [tare / f"share/tare_planner/{scene}.yaml",
                   cmu / f"install/vehicle_simulator/share/vehicle_simulator/world/{scene}.world"]
    hashes = {str(p): digest(p) for p in sorted(set(inputs))}
    if hashes[str(model)] != MODEL_SHA or b"ht_xytheta_strategy" not in planner.read_bytes():
        raise RuntimeError("Unexpected HT checkpoint or stale TARE executable")
    return hashes


def check_result(folder, row, summary, first_pose):
    current = folder / "current"
    audit = json.loads((current / "shutdown.json").read_text())
    if audit[-1].get("remaining_live_descendants") != [] or any(
            a.get("signal") in {"SIGTERM", "SIGKILL"} for a in audit):
        raise RuntimeError("Incomplete or forced shutdown")
    if (summary["duration_s"] != DURATION or summary["sample_count"] < 1.7 * DURATION or
            min(summary["odom_count"], summary["registered_scans"], summary["ht_map_count"],
                summary["planner_runtime_count"]) <= 0):
        raise RuntimeError("Incomplete measurement or missing inputs")
    pose = summary["start_pose_xyyaw"]
    dx, dy, yaw = (x - y for x, y in zip(pose, first_pose))
    if not (all(map(math.isfinite, pose)) and math.hypot(dx, dy) <= 0.10 and
            abs(math.atan2(math.sin(yaw), math.cos(yaw))) <= 0.05):
        raise RuntimeError("Unpaired start pose")
    if not (folder / "evidence_bag/metadata.yaml").is_file() or not any(
            p.stat().st_size for p in (folder / "evidence_bag").glob("*.mcap")):
        raise RuntimeError("Missing bag evidence")
    log = (current / "tare.log").read_text(errors="replace")
    strategy = ARMS[row["arm"]]
    selections = [line for line in log.splitlines() if "XYTHETA_SELECTION " in line]
    if (not strategy and selections) or (strategy and
            (not selections or any(f"strategy={strategy} " not in line for line in selections))):
        raise RuntimeError("Unconfirmed strategy. Retain as an incomplete run")


def measure(harness, folder, row, domain):
    trial = harness.Trial(row["run_id"], folder / "current", domain)
    trial.env.update(ROS_LOCALHOST_ONLY="1", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                     HT_DIAGNOSTICS_DUMP=str(folder / "current/ht_diagnostics.json"),
                     HT_CONTEXT_DUMP=str(folder / "current/inference_context"),
                     CUPY_STATS_DUMP=str(folder / "current/cupy_processing_stats.json"))
    ros = harness.source("/opt/ros/jazzy/setup.bash", harness.CMU / "install/setup.bash")
    q = harness.q
    try:
        trial.start("record", ros + " exec ros2 bag record -s mcap --storage-preset-profile zstd_fast "
                    "--max-bag-duration 300 --disable-keyboard-controls -o " +
                    q(folder / "evidence_bag") + " --topics " + TOPICS)
        trial.start("health", ros + " exec python3 " + q(harness.HERE / "endurance_probe.py") +
                    " --output " + q(folder) + " --video-fps 15 --scenario " + q(row["scene"]))
        world = None if row["world"] == "CMU_NATIVE" else folder.parent / row["world"]
        result = harness.run_trial(trial, "current", DURATION, row["scenario"],
                                   ht_config=folder.parent / row["config"], sim_world=world)
        for name, process, _ in trial.processes:
            if name != "probe" and process.poll() is not None:
                raise RuntimeError(f"Premature exit: {name}")
        return result
    finally:
        trial.stop()


def run_authorized(folder, rows, domain):
    frozen = frozen_inputs(folder, rows)
    write_json(folder / "frozen.json", frozen)
    sys.path.insert(0, str(ROOT / "presentations"))
    import run_scheduled_comparison as harness
    starts = {}
    for row in rows:
        path = folder / row["run_id"]
        path.mkdir()
        write_json(path / "input.json", dict(row, domain=domain))
        try:
            if shutil.disk_usage(folder).free < 20 * 1024**3:
                raise RuntimeError("Less than 20 GiB free before next trial")
            if frozen_inputs(folder, rows) != frozen:
                raise RuntimeError("Changed inputs before measurement")
            result = measure(harness, path, row, domain)
            reference = ((0, 0, 0) if row["scene"] in BENDS else
                         starts.setdefault(row["scene"], result["start_pose_xyyaw"]))
            check_result(path, row, result, reference)
            if frozen_inputs(folder, rows) != frozen:
                raise RuntimeError("Changed inputs during measurement")
            write_json(path / "MEASURED.json", result)
        except BaseException as error:
            write_json(path / "INCOMPLETE.json", dict(error=repr(error)))
            raise
