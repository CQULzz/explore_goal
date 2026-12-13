"""In-process T8 acceptance. No middleware, simulator, network or child processes."""
import contextlib
import csv
import io
import json
import math
import runpy
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import MagicMock, patch

import experiment as exp
import simulation
import slope_check as slopes
import terrain


class PackageTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()

    def test_default_and_incomplete_authorization(self):
        with contextlib.redirect_stdout(io.StringIO()) as stream:
            exp.main([])
        self.assertEqual(json.loads(stream.getvalue())["status"], "PLAN_ONLY")
        for flags in (["--execute"], ["--authorized-simulation-only"],
                      ["--execute", "--authorized-simulation-only"]):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                exp.main([*flags, "--output", str(self.root / "never")])
        self.assertFalse((self.root / "never").exists())

    def test_balanced_matrix_and_native_switch(self):
        rows = exp.matrix()
        self.assertEqual(len(set(r["run_id"] for r in rows)), 80)
        self.assertEqual(set(r["seconds"] for r in rows), {600})
        for scene in exp.SCENES:
            groups = [exp.matrix(scene, n) for n in slopes.REPEATS]
            for group in groups:
                self.assertEqual({r["arm"] for r in group}, set(exp.ARMS))
                self.assertEqual(len({r["world"] for r in group}), 1)
            for col in zip(*groups):
                self.assertEqual(len({r["arm"] for r in col}), 4)
        ht = exp.ROOT / "src/tare_planner/src/ht_cost/ht_cost_map.cpp"
        self.assertIn('"ht_xytheta_exploration_enabled",false', ht.read_text(encoding="utf-8"))
        self.assertEqual(list(exp.ARMS.values()), [
            None, "ROUND_TRIP_ONLY", "AREA_SUPPLEMENT", "DIRECTIONAL_XYTHETA"])
        for arm, strategy in exp.ARMS.items():
            params = exp.parameters(arm)["/**"]["ros__parameters"]
            self.assertIs(params.pop("ht_xytheta_exploration_enabled"), arm != "native")
            self.assertEqual(params.pop("ht_xytheta_strategy", None), strategy)
            self.assertEqual(params, exp.COMMON)
            self.assertEqual(params["ht_min_probability"], .5)
            self.assertEqual(params["ht_score_semantics"], "configuration")
            self.assertEqual(params["max_reverse"], .25)

    def test_world_assets_and_no_overwrite(self):
        folder = self.root / "suite"
        with contextlib.redirect_stdout(io.StringIO()):
            exp.main(["--output", str(folder)])
        with self.assertRaises(FileExistsError):
            exp.prepare(folder, exp.matrix())
        self.assertEqual(len(list((folder / "params").glob("*.yaml"))), 4)
        for scene in terrain.BENDS:
            mesh = folder / "terrain" / f"{scene}.dae"
            tree = ET.parse(mesh)
            self.assertEqual(len(tree.find(".//{*}float_array").text.split()), 3 * terrain.SIDE**2)
            indices = list(map(int, tree.find(".//{*}p").text.split()))
            self.assertEqual(len(indices), 6 * (terrain.SIDE-1)**2)
            self.assertEqual((min(indices), max(indices)), (0, terrain.SIDE**2-1))
            world = ET.parse(mesh.with_suffix(".world"))
            self.assertEqual([uri.text for uri in world.iter("uri")], [mesh.as_uri()] * 2)
        for angle in terrain.SLOPES:
            world = ET.parse(folder / "terrain" / f"slope_{angle}.world")
            pitch = float(world.find(".//pose").text.split()[4])
            self.assertAlmostEqual(math.degrees(pitch), -angle)
            self.assertEqual(len(world.findall(".//box")), 2)

    def test_entrance_geometry_and_hidden_region(self):
        # All changed vertices are behind the 3 m inner bank from (0,0).
        changed = 0
        for i in range(-80, 81):
            for j in range(-80, 81):
                x, y = i / 5, j / 5
                zs = {terrain.height(scene, x, y) for scene in terrain.BENDS}
                if len(zs) > 1:
                    changed += 1
                    self.assertGreater(y, 7)
                    self.assertLess(x * 3.4 / y, 5.8)
                    self.assertGreater(terrain.height("open", x * 3.4 / y, 3.4), max(zs | {0.75}))
        self.assertGreater(changed, 0)
        self.assertEqual(len({terrain.height(s, 8, 8) for s in terrain.BENDS}), 3)

    def test_mocked_harness_config_wiring(self):
        # Call the real command builder with file-only doubles for all runtime dependencies.
        with patch.dict(sys.modules, {"psutil": MagicMock(), "yaml": MagicMock()}):
            source = exp.ROOT / "presentations/run_scheduled_comparison.py"
            harness = runpy.run_path(str(source))
        run_trial = harness["run_trial"]
        params_path = self.root / "install_standalone/tare_planner/share/tare_planner/forest.yaml"
        params_path.parent.mkdir(parents=True)
        params_path.write_text("{}", encoding="utf-8")
        trial = MagicMock(folder=self.root, env={})
        trial.run.return_value = "{}"
        trial.start.return_value.returncode = 0
        trial.start.return_value.pid = 1234

        def start(label, command):
            if label == "elevation":
                self.assertIn("warmup_cupy_mapper.py", command)
                Path(trial.env["CUPY_WARMUP_REPORT"]).write_text('{"pid":1234}')
                Path(trial.env["CUPY_READY_FILE"]).write_text("ready\n")
            return trial.start.return_value

        trial.start.side_effect = start
        world = self.root / "drop.world"
        (self.root / "sim.log").write_text(f"XYTHETA_SIM_WORLD={world}\n", encoding="utf-8")
        (self.root / "summary.json").write_text("{}", encoding="utf-8")
        with patch.dict(run_trial.__globals__, ROOT=self.root), patch("time.sleep"):
            run_trial(trial, "current", 600, "forest", ht_config=self.root / "return.yaml",
                      sim_world=world)
        commands = dict(c.args for c in trial.start.call_args_list)
        self.assertLess(list(commands).index("elevation"), list(commands).index("ht_bridge"))
        self.assertIn("drop.world", commands["sim"])
        self.assertIn("use_terrain_analysis:=false", commands["sim"])
        self.assertIn("--duration 600", commands["probe"])
        for name in ("xytheta_follower", "tare"):
            self.assertIn("return.yaml", commands[name])
            self.assertNotIn("drop.world", commands[name])

    def test_world_override_without_ros(self):
        module = MagicMock()
        module.generate_launch_description.side_effect = lambda: module.ExecuteProcess(
            name="gazebo", shell=True, cmd=["gz sim -s /cmu/forest.world"])
        world = self.root / "drop.world"
        world.touch()
        execute = module.ExecuteProcess
        with patch.dict(sys.modules, {"ament_index_python": MagicMock(),
                "ament_index_python.packages": MagicMock()}), \
                patch("importlib.machinery.SourceFileLoader.load_module", return_value=module), \
                patch.dict("os.environ", HT_XYTHETA_SIM_WORLD=str(world)), \
                contextlib.redirect_stdout(io.StringIO()):
            script = exp.ROOT / "tools/ht_cupy_bridge/gz_sim_direct.launch.py"
            runpy.run_path(str(script))["generate_launch_description"]()
        self.assertEqual(execute.call_args.kwargs["cmd"][-1], str(world))
        self.assertFalse(execute.call_args.kwargs["shell"])

    def test_single_message_and_one_byte_bag_rejected(self):
        current = self.root / "current"
        current.mkdir()
        (current / "shutdown.json").write_text('[{"remaining_live_descendants":[]}]')
        (current / "tare.log").write_text("")
        bag = self.root / "evidence_bag"
        bag.mkdir()
        (bag / "metadata.yaml").touch()
        (bag / "fake.mcap").write_bytes(b"?")
        summary = dict(duration_s=600, sample_count=1200, odom_count=1, registered_scans=1,
                       ht_map_count=1, planner_runtime_count=1, start_pose_xyyaw=[0, 0, 0])
        with self.assertRaises(RuntimeError):
            simulation.check_result(self.root, dict(arm="native"), summary, [0, 0, 0])

    @staticmethod
    def shutdown():
        return [dict(label=name, pid=i, returncode=0)
                for i, name in enumerate(sorted(simulation.PROCESSES), 1)] + [
                    dict(remaining_live_descendants=[])]

    def test_exit_codes_and_missing_processes(self):
        audit = self.shutdown()
        proc = next(p for p in audit if p.get("label") == "health")
        proc["returncode"] = -2
        with self.assertRaises(RuntimeError):
            simulation.check_shutdown(audit)
        interrupt = dict(label="health", pid=proc["pid"], signal="SIGINT")
        simulation.check_shutdown([interrupt] + audit)
        for bad in (audit[1:], [dict(interrupt, signal="SIGTERM")] + audit,
                    [interrupt] + audit[:-1] + [dict(remaining_live_descendants=[5])]):
            with self.assertRaises(RuntimeError):
                simulation.check_shutdown(bad)
        for code in (None, 1, -9, 139):
            proc["returncode"] = code
            with self.assertRaises(RuntimeError):
                simulation.check_shutdown([interrupt] + audit)

    def test_incomplete_run_and_pose_mismatch(self):
        current = self.root / "current"
        current.mkdir()
        (current / "shutdown.json").write_text(json.dumps(self.shutdown()))
        (current / "measurement_started.json").write_text(json.dumps(
            dict(wall_time=1000., start_pose_xyyaw=[0, 0, 0])))
        (current / "timeseries.csv").write_text("t_s\n" + "".join(f"{i/2}\n" for i in range(1200)))
        log = current / "tare.log"
        log.write_text("XYTHETA_SELECTION strategy=AREA_SUPPLEMENT kind=NONE")
        summary = dict(duration_s=600, sample_count=1200, elapsed_s=600.01,
                       measurement_wall_start_s=1000., start_pose_xyyaw=[0, 0, 0],
                       distance_m=0., input_windows={})
        for name, (_, hz, _) in simulation.STREAMS.items():
            summary[name] = int(hz * 600)
            summary["input_windows"][name] = dict(first_s=0., last_s=600.-1/hz, max_gap_s=1/hz)
        row = dict(arm="area")
        with patch.object(simulation, "check_bag") as check_bag:
            simulation.check_result(self.root, row, summary, [0, 0, 0])
            check_bag.assert_called_once()
            for bad, reference in ((dict(duration_s=599), [0, 0, 0]), ({}, [0.2, 0, 0]),
                                   (dict(ht_map_count=0), [0, 0, 0]), (dict(elapsed_s=42), [0, 0, 0]),
                                   (dict(elapsed_s=math.nan), [0, 0, 0])):
                with self.assertRaises(RuntimeError):
                    simulation.check_result(self.root, row, dict(summary, **bad), reference)
            for name in simulation.STREAMS:
                with self.assertRaises(RuntimeError):
                    simulation.check_result(self.root, row, dict(summary, **{name: 1}), [0, 0, 0])
                for field, value in (("first_s", 25.), ("last_s", 450.), ("max_gap_s", 90.)):
                    with patch.dict(summary["input_windows"][name], {field: value}):
                        with self.assertRaises(RuntimeError):
                            simulation.check_result(self.root, row, summary, [0, 0, 0])
            with self.assertRaises(RuntimeError):
                simulation.check_result(self.root, dict(arm="native"), summary, [0, 0, 0])
            (current / "timeseries.csv").write_text("t_s\n" + "0\n" * 1200)
            with self.assertRaises(RuntimeError):
                simulation.check_result(self.root, row, summary, [0, 0, 0])

    def test_bag_topic_coverage_and_splits(self):
        bag = self.root / "evidence_bag"
        bag.mkdir()
        path = bag / "split.mcap"
        path.write_bytes(b"?")
        topics, events = [], []
        for name, (topic, rate, _) in simulation.STREAMS.items():
            hz = 1 if name == "registered_scans" else rate
            events.extend((topic, 1000. + i/hz) for i in range(int(hz*600)))
            topics.append(dict(topic_metadata=dict(name=topic), message_count=int(hz*600)))
        meta = dict(storage_identifier="mcap", message_count=len(events),
                    topics_with_message_count=topics, relative_file_paths=[path.name])
        with patch.object(simulation, "read_metadata", return_value=meta):
            with self.assertRaisesRegex(RuntimeError, "Invalid MCAP"):
                simulation.check_bag(bag, 1000., 600.)
            with patch.object(simulation, "messages", return_value=events):
                simulation.check_bag(bag, 1000., 600.)
                with self.assertRaises(RuntimeError):
                    simulation.check_bag(bag, 1300., 600.)
                with patch.dict(meta, message_count=5):
                    with self.assertRaises(RuntimeError):
                        simulation.check_bag(bag, 1000., 600.)
                events[-1] = (events[-1][0], 1700.)  # packet outside the measurement window
                with self.assertRaises(RuntimeError):
                    simulation.check_bag(bag, 1000., 600.)
                path.unlink()
                with self.assertRaises(RuntimeError):
                    simulation.check_bag(bag, 1000., 600.)

    def test_recorder_cleanup_and_terrain_selection(self):
        harness = MagicMock()
        harness.source.return_value = "source fake &&"
        harness.q.side_effect = str
        harness.HERE = harness.CMU = self.root
        harness.run_trial.side_effect = RuntimeError("mock probe timeout")
        for scene in ("screen", "campus"):
            row = exp.matrix(scene, 1)[0]
            trial = harness.Trial.return_value
            trial.reset_mock()
            with self.assertRaisesRegex(RuntimeError, "mock probe timeout"):
                simulation.measure(harness, self.root / row["run_id"], row, 71)
            trial.stop.assert_called_once()
            commands = dict(c.args for c in trial.start.call_args_list)
            self.assertIn("bag record -s mcap", commands["record"])
            self.assertIn("endurance_probe.py", commands["health"])
            call = harness.run_trial.call_args
            self.assertEqual(call.args[1:], ("current", 600, row["scenario"]))
            self.assertEqual(call.kwargs["ht_config"], self.root / "params/native.yaml")
            self.assertEqual(call.kwargs["sim_world"],
                             self.root / "terrain/screen.world" if scene == "screen" else None)

    def test_exception_preserves_failed_run(self):
        rows = exp.matrix("open", 1)
        with patch.dict(sys.modules, run_scheduled_comparison=MagicMock()), \
                patch.object(simulation, "frozen_inputs", return_value={}), \
                patch.object(simulation.shutil, "disk_usage", return_value=MagicMock(free=10**12)), \
                patch.object(simulation, "measure", side_effect=RuntimeError("mock failure")), \
                self.assertRaisesRegex(RuntimeError, "mock failure"):
            simulation.run_authorized(self.root, rows, 71)
        self.assertTrue((self.root / rows[0]["run_id"] / "INCOMPLETE.json").is_file())
        self.assertFalse((self.root / rows[1]["run_id"]).exists())

    def trace(self, records):
        path = self.root / "traces.csv"
        with path.open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(slopes.FIELDS)
            writer.writerows(records)
        return slopes.analyze(path, self.scores)

    @staticmethod
    def samples(keys):
        for angle, yaw, repeat, action in keys:
            direction = 1 if yaw == 0 else -1
            for step in range(25):
                x = direction * step / 10 * (1 if action == "forward" else -1)
                if repeat == 2 and action == "reverse":
                    x = 0  # a constructed timeout with the same HT score
                yield ["SYNTHETIC_CONSTRUCTED", angle, yaw, repeat, action, step/2,
                       x, 0., .4+x*math.tan(math.radians(angle)), math.radians(yaw), 0.,
                       -direction*math.radians(angle), 0]

    def test_independent_slope_outcomes(self):
        result = self.trace(self.samples(slopes.plan()))
        self.assertEqual(len(result["trials"]), 64)
        self.assertFalse(result["missing_trials"])
        group = [x for x in result["trials"] if x["slope_deg"] == 25 and x["yaw_deg"] == 0]
        self.assertEqual({x["body"] for x in group}, {0.1056195})
        self.assertEqual({x["opposite"] for x in group}, {0.9551121})
        self.assertEqual({x["outcome"] for x in group}, {"pass", "timeout"})
        reverse = [r for r in result["metrics"] if r["slope_deg"] == 25 and
                   r["rule"] == "body" and r["action"] == "reverse"][0]
        self.assertEqual((reverse["false_positive"], reverse["false_negative"]), (1, 3))

    def test_bad_slope_inputs(self):
        samples = list(self.samples(slopes.plan()[:2]))
        self.assertEqual(len(self.trace(samples)["missing_trials"]), 62)
        for bad in (samples[:25], samples[1:], samples[:27], samples[:5]+samples[6:], samples*2):
            with self.assertRaises(ValueError):
                self.trace(bad)
        for column, value in [(0, "CMU_KINEMATIC"), (8, 1), (6, float("nan")), (9, math.pi)]:
            bad = [s.copy() for s in samples]
            bad[25][column] = value
            with self.assertRaises(ValueError):
                self.trace(bad)

    def test_slope_contact_drift_and_heading_wrap(self):
        samples = list(self.samples(slopes.plan()[8:10]))
        for row in samples:
            row[9] = -math.pi  # same attitude on the other side of the branch cut
        self.assertEqual({x["outcome"] for x in self.trace(samples)["trials"]}, {"pass"})
        samples[3][-1] = 1
        samples[28][7] = .4
        self.assertEqual({x["outcome"] for x in self.trace(samples)["trials"]},
                         {"contact_or_tilt", "drift"})


def check(scores, out):
    PackageTests.scores = scores
    stream = io.StringIO()
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(PackageTests)
    with patch("subprocess.Popen", side_effect=AssertionError("No external processes")) as proc, \
            patch("os.system", side_effect=AssertionError("No shell commands")) as shell:
        result = unittest.TextTestRunner(stream=stream, verbosity=2).run(suite)
        proc.assert_not_called()
        shell.assert_not_called()
    (out / "t8_checks.log").write_text(stream.getvalue(), encoding="utf-8")
    if not result.wasSuccessful() or result.skipped or not result.testsRun:
        raise RuntimeError(stream.getvalue())
    rows = exp.matrix()
    plan = dict(status="PLAN_ONLY", trials=rows, params={k: exp.parameters(k) for k in exp.ARMS},
                bends=terrain.BENDS, slope_pairs=len(slopes.plan()) // 2, trace_header=slopes.FIELDS)
    (out / "t8_plan.json").write_text(json.dumps(plan, indent=2, ensure_ascii=False) + "\n",
                                       encoding="utf-8")
    print(f"[PASS] T8: {result.testsRun} in-process checks, {len(rows)} planned runs, no launches")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: test_experiment.py <slope_scores.csv> <report_dir>")
    output = Path(sys.argv[2])
    output.mkdir(parents=True, exist_ok=True)
    check(Path(sys.argv[1]), output)
