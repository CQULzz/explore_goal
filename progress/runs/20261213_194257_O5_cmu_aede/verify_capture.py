"""Read every recorded chunk with CRCs enabled and deserialize first + last of each channel."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def verify(folder):
    path = Path(folder)/'monitor.mcap'
    manifest = json.loads(path.with_suffix('.json').read_text())
    assert path.stat().st_size == manifest['bytes']
    observed, counts, last, klass, first_ns, last_ns = {}, Counter(), {}, {}, {}, {}
    with path.open('rb') as f:
        reader = make_reader(f, validate_crcs=True)
        assert reader.get_header().profile == 'ros2'
        summary = reader.get_summary()
        for schema, chan, msg in reader.iter_messages(log_time_order=False):
            topic = chan.topic
            assert schema.encoding == 'ros2msg' and schema.data
            assert chan.message_encoding == 'cdr'
            assert counts[topic] == msg.sequence
            assert last_ns.get(topic, 0) <= msg.log_time
            if not counts[topic]:
                klass[topic] = get_message(schema.name)
                deserialize_message(msg.data, klass[topic])
                first_ns[topic] = msg.log_time
                observed[topic] = schema.name
            last[topic] = msg.data
            last_ns[topic] = msg.log_time
            counts[topic] += 1
        assert summary.statistics.message_count == sum(counts.values())
        assert counts and dict(counts) == manifest['messages']
    for topic in counts:
        deserialize_message(last[topic], klass[topic])
    with path.open('rb') as f:
        h = hashlib.sha256()
        for b in iter(lambda: f.read(2**20), b''):
            h.update(b)
    return dict(bytes=path.stat().st_size, sha256=h.hexdigest(), profile='ros2',
                messages=sum(counts.values()), channels=len(counts), min_receipt_ns=min(first_ns.values()),
                max_receipt_ns=max(last_ns.values()), seconds=(max(last_ns.values())-min(first_ns.values()))/1e9,
                chunk_crcs='passed', count_match=True, samples_decoded='first and last per channel',
                per_topic={k:dict(messages=v, schema=observed[k], first_receipt_ns=first_ns[k],
                                  last_receipt_ns=last_ns[k], observed_callbacks=manifest['observed_callbacks'][k])
                           for k,v in counts.items()})


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('run', type=Path)
    args=ap.parse_args()
    print(json.dumps(verify(args.run),indent=2))
