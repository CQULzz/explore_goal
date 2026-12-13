"""Offline S10 evidence test. Creates no ROS nodes and uses synthetic payloads."""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import MagicMock, patch
import runpy
import yaml
from mcap.writer import Writer
from mcap import __version__

tree = Path(sys.argv[1])
sys.path.insert(0, str(tree / "tools/xytheta_experiments"))
import simulation as s

# Load the actual callback class with middleware imports replaced.
stub = MagicMock()
stub.Probe = type("Base", (), dict(on_odom=lambda *_: None, on_runtime=lambda *_: None))
with patch.dict(sys.modules, {"benchmark_probe": stub, "rclpy": MagicMock(),
                              "nav_msgs": MagicMock(), "nav_msgs.msg": MagicMock()}):
    functions = runpy.run_path(str(tree / "presentations/paired_probe.py"))
probe = functions["PairedProbe"].__new__(functions["PairedProbe"])
probe.scan_times, probe.ht_map_times = [100., 101.], [101., 102.]
probe.odom_times, probe.runtime_times = [], []
with patch("time.monotonic", side_effect=[100., 101., 104., 105.]):
    for _ in range(2):
        probe.on_odom(None)
        probe.on_runtime(MagicMock(data=.2))
    probe.on_runtime(MagicMock(data=float("nan")))
assert set(probe.input_times()) == set(s.STREAMS)
assert functions["window"](probe.runtime_times, 100.) == dict(first_s=1., last_s=5., max_gap_s=4.)
print("PASS paired probe callback timings with middleware stubs")

with TemporaryDirectory() as folder:
    bag = Path(folder)
    events, topics = [], []
    for key, (topic, rate, _) in s.STREAMS.items():
        hz = 1 if key == "registered_scans" else rate
        count = int(600 * hz)
        topics.append(dict(topic_metadata=dict(name=topic), message_count=count))
        events.extend((int(1e9 * (1000 + i / hz)), topic) for i in range(count))
    paths = []
    for part in range(2):
        path = bag / f"synthetic_{part}.mcap"
        paths.append(path.name)
        writer = Writer(str(path), enable_data_crcs=True)
        writer.start(profile="ros2")
        schema = writer.register_schema(name="test_msgs/msg/Sample", encoding="ros2msg", data=b"uint32 data\n")
        channels = {topic: writer.register_channel(topic=topic, message_encoding="cdr", schema_id=schema)
                    for topic, _, _ in s.STREAMS.values()}
        for stamp, topic in sorted(events):
            if (stamp >= 1300 * 10**9) == bool(part):
                writer.add_message(channel_id=channels[topic], log_time=stamp, publish_time=stamp,
                                   data=b"\0\1\0\0\1\0\0\0")
        writer.finish()
    meta = dict(storage_identifier="mcap", relative_file_paths=paths, message_count=len(events),
                topics_with_message_count=topics)
    (bag / "metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=meta)))
    s.check_bag(bag, 1000., 600.)
    print("PASS MCAP", __version__, "ZSTD splits=2 messages=", len(events))
    data = path.read_bytes()
    for bad in (data[:-3], b"?", data[:len(data)//2] + bytes([data[len(data)//2] ^ 1]) + data[len(data)//2+1:]):
        path.write_bytes(bad)
        try:
            s.check_bag(bag, 1000., 600.)
        except RuntimeError as e:
            assert "Invalid MCAP" in str(e)
        else:
            raise AssertionError("bad MCAP accepted")
    print("PASS truncated, one-byte and corrupt split rejected")
