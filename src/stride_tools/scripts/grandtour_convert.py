#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 The stride-lo authors
"""Convert one GrandTour mission (ROS 1 per-sensor bags) into a ROS 2 bag STRIDE replays.

    grandtour_convert.py RAW_MISSION_DIR OUT_BAG [--pylib DIR] [--scan-period 0.1]

Inputs (RAW_MISSION_DIR/<stamp>_<stream>.bag, from kleinkram):
  livox          /boxi/livox/points  PointCloud2 (x y z intensity tag line timestamp[f64 ns])
  livox_imu      /boxi/livox/imu     Imu, frame livox_imu, m/s^2, 200 Hz
  tf_minimal     /tf_static          base -> box_base -> livox_lidar -> livox_imu, cpt7_imu, prism
  cpt7_ie_tc     /boxi/inertial_explorer/tc/odometry   GT, enu_origin -> cpt7_imu, 200 Hz
  anymal_state   /anymal/state_estimator/odometry      robot's leg+IMU estimator, odom -> base
  ap20_prism_position (optional)  /boxi/ap20/prism_position  total-station prism position

Output (ROS 2, sqlite3):
  /livox/lidar        livox_ros_driver2/CustomMsg, frame livox_lidar, timebase = header stamp,
                      bag receive time = stamp + scan period (when a live driver publishes it;
                      the source bags log receive time = stamp, so real arrival is unknown)
  /livox/imu          sensor_msgs/Imu (receive time = stamp)
  /tf_static          all static transforms of the mission
  /ground_truth/odom  nav_msgs/Odometry of `base` in enu_origin (T_enu_cpt7 * T_cpt7_base)
  /bridge/odom        the robot's state estimator (odom -> base): the gap bridge for scoring
  /ground_truth/prism geometry_msgs/PointStamped (if the mission has the prism bag)

Inputs are downloaded data: they are only parsed, never executed.
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np

STREAMS = {
    'livox': '/boxi/livox/points',
    'livox_imu': '/boxi/livox/imu',
    'tf_minimal': '/tf_static',
    'cpt7_ie_tc': '/boxi/inertial_explorer/tc/odometry',
    'anymal_state': '/anymal/state_estimator/odometry',
    'ap20_prism_position': '/boxi/ap20/prism_position',
}
CUSTOM_MSG = """std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
livox_ros_driver2/CustomPoint[] points
"""
CUSTOM_POINT = """uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""
PC2_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'),
                      ('tag', 'u1'), ('line', 'u1'), ('timestamp', '<f8')])
# CDR element: uint32 + 3 float32 + 3 uint8 = 19 bytes, next element 4-aligned -> 20-byte stride
CP_DTYPE = np.dtype({'names': ['offset_time', 'x', 'y', 'z', 'reflectivity', 'tag', 'line'],
                     'formats': ['<u4', '<f4', '<f4', '<f4', 'u1', 'u1', 'u1'],
                     'offsets': [0, 4, 8, 12, 16, 17, 18], 'itemsize': 20})


def stamp_ns(h):
    return int(h.stamp.sec) * 1_000_000_000 + int(h.stamp.nanosec)


def custom_msg_cdr(t0, frame, pts):
    """CDR (little endian) bytes of a livox_ros_driver2/CustomMsg."""
    sec, nsec = divmod(t0, 1_000_000_000)
    fb = frame.encode() + b'\0'
    out = bytearray(b'\x00\x01\x00\x00')            # encapsulation: CDR_LE
    body = bytearray(struct.pack('<iI', sec, nsec))
    body += struct.pack('<I', len(fb)) + fb
    body += b'\0' * ((-len(body)) % 8)               # align 8 for uint64 timebase
    body += struct.pack('<QIB3sI', t0, len(pts), 0, b'\0\0\0', len(pts))
    if len(pts):
        body += b'\0' * ((-len(body)) % 4)
        body += pts.tobytes()[:-1]                   # drop the last element's padding byte
    out += body
    return bytes(out)


def quat_to_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = 0.5 / np.sqrt(t + 1.0)
        q = [(R[2, 1] - R[1, 2]) * s, (R[0, 2] - R[2, 0]) * s, (R[1, 0] - R[0, 1]) * s, 0.25 / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k])
        q = [0.0] * 4
        q[i] = 0.25 * s
        q[j] = (R[j, i] + R[i, j]) / s
        q[k] = (R[k, i] + R[i, k]) / s
        q[3] = (R[k, j] - R[j, k]) / s
    q = np.array(q)
    return q / np.linalg.norm(q)


def T_of(tr):
    T = np.eye(4)
    T[:3, :3] = quat_to_R([tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w])
    T[:3, 3] = [tr.translation.x, tr.translation.y, tr.translation.z]
    return T


def chain(static, parent, child):
    """T_parent_child through the static tree (child walks up to a common ancestor)."""
    def up(f):
        path, T = {f: np.eye(4)}, np.eye(4)
        while f in static:
            p, Tpc = static[f]
            T = Tpc @ T
            f = p
            path[f] = T.copy()
        return path
    a, b = up(parent), up(child)   # a[f] = T_f_parent, b[f] = T_f_child
    common = next(f for f in b if f in a)
    return np.linalg.inv(a[common]) @ b[common]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('raw')
    ap.add_argument('out')
    ap.add_argument('--pylib', default=str(Path(__file__).resolve().parents[3] / 'data/grandtour/pylib'))
    ap.add_argument('--scan-period', type=float, default=0.1)
    ap.add_argument('--base-frame', default='base')
    ap.add_argument('--gt-frame', default='cpt7_imu')
    a = ap.parse_args()
    sys.path.insert(0, a.pylib)
    from rosbags.highlevel import AnyReader
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg

    ts = get_typestore(Stores.ROS2_JAZZY)
    ts.register({**get_types_from_msg(CUSTOM_POINT, 'livox_ros_driver2/msg/CustomPoint'),
                 **get_types_from_msg(CUSTOM_MSG, 'livox_ros_driver2/msg/CustomMsg')})
    T = ts.types
    Header, Time = T['std_msgs/msg/Header'], T['builtin_interfaces/msg/Time']
    Vec3, Quat = T['geometry_msgs/msg/Vector3'], T['geometry_msgs/msg/Quaternion']
    Point, Pose = T['geometry_msgs/msg/Point'], T['geometry_msgs/msg/Pose']

    def hdr(ns, frame):
        return Header(stamp=Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000), frame_id=frame)

    def odom_msg(ns, frame, child, p, q, cov=None, twist=None):
        PwC, TwC = T['geometry_msgs/msg/PoseWithCovariance'], T['geometry_msgs/msg/TwistWithCovariance']
        pose = PwC(pose=Pose(position=Point(x=float(p[0]), y=float(p[1]), z=float(p[2])),
                             orientation=Quat(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))),
                   covariance=np.asarray(cov if cov is not None else np.zeros(36), dtype=np.float64))
        tw = twist if twist is not None else TwC(
            twist=T['geometry_msgs/msg/Twist'](linear=Vec3(x=0.0, y=0.0, z=0.0), angular=Vec3(x=0.0, y=0.0, z=0.0)),
            covariance=np.zeros(36))
        return T['nav_msgs/msg/Odometry'](header=hdr(ns, frame), child_frame_id=child, pose=pose, twist=tw)

    raw = Path(a.raw)
    files = {}
    for s in STREAMS:
        hits = sorted(raw.glob(f'*_{s}.bag'))
        if hits:
            files[s] = hits[0]
    for need in ('livox', 'livox_imu', 'tf_minimal'):
        if need not in files:
            sys.exit(f'missing *_{need}.bag in {raw}')

    # static transforms (last value per child)
    static = {}
    with AnyReader([files['tf_minimal']]) as r:
        for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == '/tf_static']):
            for x in r.deserialize(rawm, c.msgtype).transforms:
                static[x.child_frame_id] = (x.header.frame_id, T_of(x.transform))

    out = Path(a.out)
    stats = {}
    with Writer(out, version=8, storage_plugin=StoragePlugin.SQLITE3) as w:
        def conn(topic, typ):
            return w.add_connection(topic, typ, typestore=ts)

        # ---- LiDAR
        c_lidar = conn('/livox/lidar', 'livox_ros_driver2/msg/CustomMsg')
        period_ns = int(round(a.scan_period * 1e9))
        t_first = None
        n = npts = 0
        with AnyReader([files['livox']]) as r:
            for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == STREAMS['livox']]):
                m = r.deserialize(rawm, c.msgtype)
                src = np.frombuffer(bytes(m.data), dtype=PC2_DTYPE) if m.point_step == 26 else None
                if src is None:
                    sys.exit(f'unexpected point layout (point_step {m.point_step})')
                t0 = stamp_ns(m.header)
                off = src['timestamp'].astype(np.int64) - t0
                if len(off) and off.min() < 0:      # never seen; keep timebase at the first point
                    t0 += int(off.min())
                    off -= off.min()
                pts = np.zeros(len(src), dtype=CP_DTYPE)
                pts['offset_time'] = off.astype(np.uint32)
                pts['x'], pts['y'], pts['z'] = src['x'], src['y'], src['z']
                pts['reflectivity'] = np.clip(src['intensity'], 0, 255).astype(np.uint8)
                pts['tag'], pts['line'] = src['tag'], src['line']
                w.write(c_lidar, t0 + period_ns, custom_msg_cdr(t0, 'livox_lidar', pts))
                t_first = t0 if t_first is None else t_first
                n += 1
                npts += len(src)
        stats['scans'] = n
        stats['points_per_scan'] = npts / max(n, 1)

        # ---- IMU
        c_imu = conn('/livox/imu', 'sensor_msgs/msg/Imu')
        n = 0
        with AnyReader([files['livox_imu']]) as r:
            for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == STREAMS['livox_imu']]):
                m = r.deserialize(rawm, c.msgtype)
                t = stamp_ns(m.header)
                o, g, l_ = m.orientation, m.angular_velocity, m.linear_acceleration
                msg = T['sensor_msgs/msg/Imu'](
                    header=hdr(t, m.header.frame_id),
                    orientation=Quat(x=o.x, y=o.y, z=o.z, w=o.w),
                    orientation_covariance=np.asarray(m.orientation_covariance, dtype=np.float64),
                    angular_velocity=Vec3(x=g.x, y=g.y, z=g.z),
                    angular_velocity_covariance=np.asarray(m.angular_velocity_covariance, dtype=np.float64),
                    linear_acceleration=Vec3(x=l_.x, y=l_.y, z=l_.z),
                    linear_acceleration_covariance=np.asarray(m.linear_acceleration_covariance, dtype=np.float64))
                w.write(c_imu, t, ts.serialize_cdr(msg, 'sensor_msgs/msg/Imu'))
                n += 1
        stats['imu'] = n

        # ---- /tf_static (once, at the first scan)
        c_tf = conn('/tf_static', 'tf2_msgs/msg/TFMessage')
        tfs = []
        for child, (parent, Tpc) in sorted(static.items()):
            q = R_to_quat(Tpc[:3, :3])
            tfs.append(T['geometry_msgs/msg/TransformStamped'](
                header=hdr(t_first, parent), child_frame_id=child,
                transform=T['geometry_msgs/msg/Transform'](
                    translation=Vec3(x=float(Tpc[0, 3]), y=float(Tpc[1, 3]), z=float(Tpc[2, 3])),
                    rotation=Quat(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3])))))
        w.write(c_tf, t_first - 1, ts.serialize_cdr(T['tf2_msgs/msg/TFMessage'](transforms=tfs),
                                                    'tf2_msgs/msg/TFMessage'))

        # ---- ground truth: base pose in enu_origin
        if 'cpt7_ie_tc' in files:
            T_gt_base = chain(static, a.gt_frame, a.base_frame)
            c_gt = conn('/ground_truth/odom', 'nav_msgs/msg/Odometry')
            n = 0
            with AnyReader([files['cpt7_ie_tc']]) as r:
                for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == STREAMS['cpt7_ie_tc']]):
                    m = r.deserialize(rawm, c.msgtype)
                    p, o = m.pose.pose.position, m.pose.pose.orientation
                    Tw = np.eye(4)
                    Tw[:3, :3] = quat_to_R([o.x, o.y, o.z, o.w])
                    Tw[:3, 3] = [p.x, p.y, p.z]
                    Tb = Tw @ T_gt_base
                    t = stamp_ns(m.header)
                    msg = odom_msg(t, m.header.frame_id, a.base_frame, Tb[:3, 3], R_to_quat(Tb[:3, :3]),
                                   cov=m.pose.covariance)
                    w.write(c_gt, t, ts.serialize_cdr(msg, 'nav_msgs/msg/Odometry'))
                    n += 1
            stats['gt'] = n

        # ---- bridge: the robot's own state estimator
        if 'anymal_state' in files:
            c_br = conn('/bridge/odom', 'nav_msgs/msg/Odometry')
            n = 0
            with AnyReader([files['anymal_state']]) as r:
                for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == STREAMS['anymal_state']]):
                    m = r.deserialize(rawm, c.msgtype)
                    p, o = m.pose.pose.position, m.pose.pose.orientation
                    t = stamp_ns(m.header)
                    # the twist is the deskew velocity when STRIDE uses this as graph_odom: keep it
                    tl, ta = m.twist.twist.linear, m.twist.twist.angular
                    tw = T['geometry_msgs/msg/TwistWithCovariance'](
                        twist=T['geometry_msgs/msg/Twist'](linear=Vec3(x=tl.x, y=tl.y, z=tl.z),
                                                           angular=Vec3(x=ta.x, y=ta.y, z=ta.z)),
                        covariance=np.asarray(m.twist.covariance, dtype=np.float64))
                    msg = odom_msg(t, m.header.frame_id, m.child_frame_id, [p.x, p.y, p.z], [o.x, o.y, o.z, o.w],
                                   cov=m.pose.covariance, twist=tw)
                    w.write(c_br, t, ts.serialize_cdr(msg, 'nav_msgs/msg/Odometry'))
                    n += 1
            stats['bridge'] = n

        # ---- total-station prism (position only)
        if 'ap20_prism_position' in files:
            c_pr = conn('/ground_truth/prism', 'geometry_msgs/msg/PointStamped')
            n = 0
            with AnyReader([files['ap20_prism_position']]) as r:
                for c, _, rawm in r.messages(connections=[c for c in r.connections if c.topic == STREAMS['ap20_prism_position']]):
                    m = r.deserialize(rawm, c.msgtype)
                    pt = m.point
                    t = stamp_ns(m.header)
                    msg = T['geometry_msgs/msg/PointStamped'](header=hdr(t, m.header.frame_id),
                                                              point=Point(x=pt.x, y=pt.y, z=pt.z))
                    w.write(c_pr, t, ts.serialize_cdr(msg, 'geometry_msgs/msg/PointStamped'))
                    n += 1
            stats['prism'] = n
    print('converted', raw.name, '->', out, ' '.join(f'{k}={v:.0f}' if isinstance(v, float) else f'{k}={v}'
                                                    for k, v in stats.items()), flush=True)


if __name__ == '__main__':
    main()
