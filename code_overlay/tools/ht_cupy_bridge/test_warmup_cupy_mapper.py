"""Exercise simulated CuPy startup without ROS, CUDA, or child processes."""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

with patch.object(sys, "path", [str(Path(__file__).resolve().parents[2]), *sys.path]):
    from presentations import run_scheduled_comparison as schedule
    from tools.ht_cupy_bridge import warmup_cupy_mapper as startup


class StartupTests(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.trial = Mock(folder=Path(scratch.name))
        self.ready = self.trial.folder / "cupy.ready"
        self.report = self.trial.folder / "cupy_warmup.json"
        env = patch.dict(os.environ, CUPY_WARMUP_REPORT=str(self.report))
        env.start()
        self.addCleanup(env.stop)

    def test_private_map_and_complete_warmup_before_ready(self):
        param = SimpleNamespace(layers=[])
        moves, events = [], []

        def factory(config):
            self.assertEqual(config.layers, [])
            config.layers.append("height")
            scratch = config is not param
            events.append("scratch" if scratch else "live")
            return SimpleNamespace(cell_n=293, resolution=.041,
                                   move_to=lambda p, r: moves.append((p, r)) if scratch else self.fail())

        mapper = SimpleNamespace(ElevationMap=factory)

        def entry():
            mapper.ElevationMap(param)
            self.assertTrue(self.report.is_file())
            self.ready.write_text("ready\n")
            events.append("ready")

        def sync():
            events.append(len(moves))

        with patch("builtins.print"):
            startup.run_mapper(mapper, entry, sync)
        self.assertIs(mapper.ElevationMap, factory)
        self.assertEqual(events, ["scratch", 0, len(moves), "live", "ready"])
        self.assertEqual(param.layers, ["height"])
        for p, rotation in moves:
            self.assertEqual((p.dtype, rotation.dtype), (np.float32, np.float32))
            self.assertEqual(p[2], 0.)
            np.testing.assert_array_equal(rotation, np.eye(3))
        delta = np.diff([p[:2] for p, _ in moves], axis=0, prepend=[[0., 0.]]) / .041
        offsets = np.rint(delta).astype(int)
        np.testing.assert_allclose(delta, offsets, atol=1e-5)
        self.assertTrue({(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1)} <= set(map(tuple, offsets)))
        self.assertTrue(np.any(np.abs(offsets) > 1))
        report = json.loads(self.report.read_text())
        self.assertEqual(report["offsets_cells"], offsets.tolist())
        self.assertEqual(report["cell_n"], 293)
        self.assertGreaterEqual(report["warmup_s"], report["shift_s"])
        schedule.wait_for_mapper(self.trial, self.ready, self.report, os.getpid(), timeout=0)

    def test_cuda_error_aborts_before_live_map_and_restores_factory(self):
        factory = Mock(return_value=Mock(cell_n=293, resolution=.041))
        mapper = SimpleNamespace(ElevationMap=factory)
        sync = Mock(side_effect=[None, RuntimeError("async CUDA error")])
        with self.assertRaisesRegex(RuntimeError, "async CUDA error"):
            startup.run_mapper(mapper, lambda: mapper.ElevationMap({}), sync)
        self.assertIs(mapper.ElevationMap, factory)
        factory.assert_called_once()
        self.assertFalse(self.report.exists())

    def test_reject_invalid_geometry(self):
        for n, step in [(3, .04), (293, 0.), (293, np.nan)]:
            with self.subTest(n=n, step=step), self.assertRaises(ValueError):
                startup.warmup(lambda _: Mock(cell_n=n, resolution=step), {}, self.fail)

    def test_wait_requires_ready_report_and_live_process(self):
        self.ready.write_text("starting")
        with self.assertRaises(TimeoutError):
            schedule.wait_for_mapper(self.trial, self.ready, self.report, 42, timeout=0)
        self.ready.write_text("ready\n")
        with self.assertRaises(RuntimeError):
            schedule.wait_for_mapper(self.trial, self.ready, self.report, 42, timeout=0)
        self.report.write_text('{"pid": 41}')
        with self.assertRaises(RuntimeError):
            schedule.wait_for_mapper(self.trial, self.ready, self.report, 42, timeout=0)
        self.report.write_text('{"pid": 42}')
        self.trial.check.side_effect = RuntimeError("mapper died")
        with self.assertRaisesRegex(RuntimeError, "mapper died"):
            schedule.wait_for_mapper(self.trial, self.ready, self.report, 42, timeout=0)

    def test_run_trial_refuses_old_evidence(self):
        self.trial.run.return_value = "{}"
        self.trial.env = {}
        for path in (self.ready, self.report):
            path.write_text("previous run")
            with self.subTest(path=path), patch.object(schedule.time, "sleep"), self.assertRaises(FileExistsError):
                schedule.run_trial(self.trial, "current", 1, scenario="tunnel")
            self.assertEqual(path.read_text(), "previous run")
            self.trial.start.assert_not_called()
            path.unlink()


if __name__ == "__main__":
    unittest.main()
