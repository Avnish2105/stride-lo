#!/usr/bin/env python3
"""Dump the factors and odometry of a lo_replay output bag at full precision (one line per
message), for content comparisons that do not depend on lo_replay's output_hash.

  scripts/dump_replay_output.py OUT_BAG_DIR DUMP.txt
"""
import sys, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py import message_to_ordereddict
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
out = open(sys.argv[2], 'w')
while r.has_next():
    topic, data, t = r.read_next()
    if topic not in ('/stride_lo/factor', '/stride_lo/odometry'):
        continue
    msg = deserialize_message(data, get_message(types[topic]))
    out.write(f"{topic} {t} {message_to_ordereddict(msg)!r}\n")
