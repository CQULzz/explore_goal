"""O5 deterministic mapper replay on paired, recorded CMU AEDE Tunnel inputs.

Run from cmu_shift_p1, using a new absolute OUT each time:
    OUT="$(mktemp -d "$PWD/equiv.XXXXXXXX")" CMU_DOMAIN=91 ./runner "$PWD/equiv.py"
The runner enters the same mapper directory as the simulator. No executor spin,
sensor or simulator is required. GridMap output is collected in memory.
"""
import gc
import hashlib
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

if (os.environ.get("ROS_DOMAIN_ID"), os.environ.get("ROS_LOCALHOST_ONLY")) != ("91", "1"):
    raise RuntimeError("Use ./runner with CMU_DOMAIN=91 on loopback")
if not __debug__:
    raise RuntimeError("Run with assertions enabled")
HERE = Path(__file__).resolve().parent
OUT = Path(os.environ["OUT"]).resolve()
SOURCE = HERE / "cold_before/monitor.mcap"
CORE, SETUP = Path("trial_core.yaml").resolve(), Path("slow_setup.yaml").resolve()
LAYERS = ("elevation", "variance", "observation_age", "observation_variance")
# Zero-based frames around each recorded arc, including both stationary ends.
INDICES = (0, *range(28, 40), *range(88, 99), 133)
sys.path.insert(0, str(HERE.parent / "repair-utils/evidence-deps"))

import cupy as cp
from mcap.reader import make_reader
import numpy as np
import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from elevation_mapping_cupy import elevation_mapping_ros as mapper
import warmup_cupy_mapper as startup


def digest(file):
    h = hashlib.sha256()
    with Path(file).open("rb") as stream:
        for data in iter(lambda: stream.read(1 << 20), b""):
            h.update(data)
    return h.hexdigest()


def ns(msg):
    return int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)


def inputs():
    scans, poses = {}, {}
    with SOURCE.open("rb") as stream:
        reader = make_reader(stream, validate_crcs=True)
        for _, ch, m in reader.iter_messages(topics=["/registered_scan", "/state_estimation_at_scan"]):
            dst = scans if ch.topic == "/registered_scan" else poses
            assert m.publish_time not in dst
            dst[m.publish_time] = m.data
    assert len(scans) == 134 and scans.keys() == poses.keys()
    times = sorted(scans)
    return [(times[i], scans[times[i]], poses[times[i]]) for i in INDICES]


def restore_pair(pair):
    t, cloud, pose = pair
    scan = deserialize_message(cloud, PointCloud2)
    odom = deserialize_message(pose, Odometry)
    assert ns(scan) == ns(odom) == t
    assert scan.header.frame_id == odom.header.frame_id == "map"
    assert odom.child_frame_id == "sensor_at_scan"
    # CMU's pose at scan time, including roll and pitch. No TF interpolation.
    tf = TransformStamped()
    tf.header = odom.header
    tf.child_frame_id = "sensor"
    p = odom.pose.pose.position
    v = tf.transform.translation
    v.x, v.y, v.z = p.x, p.y, p.z
    tf.transform.rotation = odom.pose.pose.orientation
    return scan, tf


def state(m, msg=None):
    cp.cuda.runtime.deviceSynchronize()
    arrays = {name: cp.asnumpy(getattr(m, name)) for name in
              ("center", "base_rotation", "elevation_map", "observation_stamps",
               "observation_variances", "normal_map")}
    if msg is None:
        np.testing.assert_array_equal(arrays["center"], np.zeros(3))
        np.testing.assert_array_equal(arrays["base_rotation"], np.eye(3))
        assert np.all(arrays["elevation_map"][3] == 1)
        assert np.all(arrays["elevation_map"][1] == m.initial_variance)
        assert not np.any(arrays["elevation_map"][2])
        assert np.isnan(arrays["observation_stamps"]).all()
        assert np.isnan(arrays["observation_variances"]).all()
        return arrays
    assert tuple(msg.layers) == LAYERS and len(msg.data) == 4
    p = msg.info.pose.position
    np.testing.assert_array_equal([p.x, p.y], arrays["center"][:2])
    for name, layer in zip(LAYERS, msg.data):
        arrays[name] = np.asarray(layer.data, np.float32).reshape(291, 291, order="F").copy()
    valid = np.isfinite(arrays["elevation"])
    assert valid.any() and not valid.all()
    for name in LAYERS[1:]:
        assert np.isfinite(arrays[name][valid]).all()
    return arrays


def compare(expected, actual, totals, frame):
    assert actual.keys() == expected.keys()
    for name, a in expected.items():
        b = actual[name]
        assert a.shape == b.shape and a.dtype == b.dtype
        d = totals.setdefault(name, dict(elements=0, unequal=0, nan_mask_mismatch=0, max_abs=0.))
        d["elements"] += a.size
        mismatch = (a != b) & ~(np.isnan(a) & np.isnan(b))
        if not mismatch.any():
            continue
        d.setdefault("first_difference", frame)
        d["unequal"] += int(mismatch.sum())
        d["nan_mask_mismatch"] += int((np.isnan(a) != np.isnan(b)).sum())
        finite = mismatch & np.isfinite(a) & np.isfinite(b)
        if finite.any():
            delta = np.abs(a[finite].astype(float) - b[finite].astype(float))
            d["max_abs"] = max(d["max_abs"], float(delta.max()))


def replay(data, reference, mode):
    print("replaying", mode, flush=True)
    node = mapper.ElevationMappingNode()
    diffs = {}
    trace = []
    try:
        m = node.map
        assert m.cell_n == 293 and m.fusion_backend == "deterministic"
        assert node.base_frame == "sensor"
        messages = []
        node.map_publishers["elevation_map_raw"] = SimpleNamespace(publish=messages.append)
        snapshot = state(m)
        if mode == "baseline":
            reference.append(snapshot)
        else:
            compare(reference[0], snapshot, diffs, "initial")
        last = snapshot["center"][:2]
        for i, pair in enumerate(data, 1):
            scan, tf = restore_pair(pair)
            node.tf_buffer.set_transform(tf, "AEDE_recorded_at_scan")
            node.pointcloud_callback(scan, "cmu_scan")
            assert node.pointcloud_process_counter == i
            node.update_pose()
            node.update_variance()
            node.update_time()
            node.publish_map("elevation_map_raw")
            assert len(messages) == 1 and ns(messages[0]) == ns(scan)
            snapshot = state(m, messages.pop())
            pos, rot = node.transform_to_arrays(tf)
            np.testing.assert_allclose(snapshot["base_rotation"], rot, atol=1e-6, rtol=0)
            center = snapshot["center"][:2]
            assert np.all(np.abs(center - pos[:2]) < .501 * m.resolution)
            delta = np.rint((center - last) / m.resolution).astype(int)
            last = center
            trace.append(dict(frame=INDICES[i-1], stamp_ns=ns(scan), delta_xy=delta.tolist(),
                              valid=int(np.isfinite(snapshot["elevation"]).sum())))
            if mode == "baseline":
                reference.append(snapshot)
            else:
                compare(reference[i], snapshot, diffs, INDICES[i-1])
        steps = np.array([item["delta_xy"] for item in trace])
        assert (steps.max(axis=0) > 0).all() and (steps.min(axis=0) < 0).all()
        return dict(frames=trace, shifts=int(np.any(steps, axis=1).sum()), diffs=diffs)
    finally:
        node.destroy_node()


def main():
    OUT.mkdir(exist_ok=True)
    for f in ("warmup.json", "equivalence.json"):
        if (OUT / f).exists():
            raise FileExistsError(OUT / f)
    os.environ.pop("CUPY_READY_FILE", None)
    os.environ["CUPY_WARMUP_REPORT"] = str(OUT / "warmup.json")
    data = inputs()
    files = (SOURCE, CORE, SETUP, __file__, mapper.__file__, startup.__file__)
    report = dict(sha256={Path(f).name: digest(f) for f in files},
                  recorded_pairs=134, selected_pairs=len(data), index_base=0,
                  inputs=["/registered_scan", "/state_estimation_at_scan"],
                  policy="Exact numeric equality including NaN positions; one pose/variance/time update per pair",
                  fusion="deterministic", layer_shape=[291, 291])
    baseline = []
    rclpy.init(args=["--ros-args", "-p", "core_param_file:=" + str(CORE), "-p", "setup_file:=" + str(SETUP)])
    try:
        report["baseline"] = replay(data, baseline, "baseline")
        gc.collect()
        report["repeat_baseline"] = replay(data, baseline, "repeat_baseline")
        gc.collect()
        original = mapper.ElevationMap

        def run_warm():
            report["preheated"] = replay(data, baseline, "preheated")

        startup.run_mapper(mapper, run_warm, cp.cuda.runtime.deviceSynchronize)
        assert mapper.ElevationMap is original and (OUT / "warmup.json").is_file()
    finally:
        rclpy.shutdown()
    report["passed"] = all(
        report[k]["frames"] == report["baseline"]["frames"] and
        all(d["unequal"] == 0 for d in report[k]["diffs"].values())
        for k in ("repeat_baseline", "preheated"))
    with (OUT / "equivalence.json").open("x") as f:
        json.dump(report, f, indent=2, allow_nan=False)
        f.write("\n")
    for k in ("repeat_baseline", "preheated"):
        print(k, "shifts", report[k]["shifts"], "diffs", report[k]["diffs"])
    if not report["passed"]:
        raise SystemExit("FAIL: nonidentical replay; see equivalence.json")
    print("PASS: initial state and", len(data), "matched frames per run")


if __name__ == "__main__":
    main()
