#!/usr/bin/env python3
# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Voxel-persistence and near-field blind-spot point cloud filter node (ROS 1).

- Subscribes to `input` (/odin1/cloud_slam) and `odom` (/odin1/odometry).
- Publishes:
  * `output_topic` (/odin1/cloud_filtered) and `~cloud_filtered`: persistent + far-field points
  * `single_shot_topic` (~cloud_single_shot): single-frame transient points inside the active radius
  * `near_topic` (~cloud_near): near-field blind-spot points (d^2 < near_radius^2)
  * `trace_topic` (/odin_cloud_temporal_filter/trace): per-frame JSON statistics
"""

import json
import os
import sys
import time

for _env_key in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS',
                 'MKL_NUM_THREADS', 'NUMEXPR_NUM_THREADS'):
    os.environ.setdefault(_env_key, '1')

import numpy as np
import yaml

try:
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
except ImportError:
    rospy = None
    Odometry = None
    PointCloud2 = None
    String = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from slam_cloud_filter import (
    COLOR_NEAR_RGB_F32,
    COLOR_SINGLE_SHOT_RGB_F32,
    PersistVoxelFilter,
    pack_cloud,
    parse_pointcloud_xyz_rgb,
    unpack_cloud,
    voxel_keys,
)


FILTER_DEFAULTS = {
    'enable': True,
    'input': '/odin1/cloud_slam',
    'odom': '/odin1/odometry',
    'input_topic': '',
    'odom_topic': '',
    'output_topic': '/odin1/cloud_filtered',
    'single_shot_topic': '~cloud_single_shot',
    'near_topic': '~cloud_near',
    'trace_topic': '/odin_cloud_temporal_filter/trace',
    'expected_input_frame': 'odom',
    'res': 0.02,
    'window': 5,
    'persist': 2,
    'near_radius': 0.5,
    'active_radius': 2.0,
    'log_period_sec': 2.0,
}

CORE_KEYS = ('res', 'window', 'persist', 'near_radius', 'active_radius')


def _normalize_ros1_topic(topic):
    if topic.startswith('~/'):
        return '~' + topic[2:]
    return topic


def _valid_ros1_topic(topic):
    if not topic or any(c.isspace() for c in topic):
        return False
    if topic.startswith('/'):
        return len(topic) > 1
    if topic.startswith('~/'):
        return len(topic) > 2
    if topic.startswith('~'):
        return len(topic) > 1
    return False


def _resolve_topics(p):
    input_topic = p['input_topic'] if p.get('input_topic') else p['input']
    odom_topic = p['odom_topic'] if p.get('odom_topic') else p['odom']
    return _normalize_ros1_topic(input_topic), _normalize_ros1_topic(odom_topic)


def _stamp_to_sec_and_ns(stamp):
    if hasattr(stamp, 'to_nsec') and hasattr(stamp, 'to_sec'):
        return float(stamp.to_sec()), int(stamp.to_nsec())
    if hasattr(stamp, 'secs') and hasattr(stamp, 'nsecs'):
        return (
            float(stamp.secs) + float(stamp.nsecs) * 1e-9,
            int(stamp.secs) * 10**9 + int(stamp.nsecs),
        )
    return (
        float(stamp.sec) + float(stamp.nanosec) * 1e-9,
        int(stamp.sec) * 10**9 + int(stamp.nanosec),
    )


def validate_filter_parameters(parameters):
    unknown = set(parameters) - set(FILTER_DEFAULTS) - {'use_sim_time'}
    if unknown:
        raise ValueError(f'unknown SLAM filter parameters: {sorted(unknown)}')
    p = dict(FILTER_DEFAULTS, **parameters)
    for key, default in FILTER_DEFAULTS.items():
        if isinstance(default, float) and isinstance(p[key], int) and not isinstance(p[key], bool):
            p[key] = float(p[key])
        if type(p[key]) is not type(default):
            raise ValueError(f'{key} requires {type(default).__name__}')
    if 'use_sim_time' in p and not isinstance(p['use_sim_time'], bool):
        raise ValueError('use_sim_time requires bool')

    input_topic, odom_topic = _resolve_topics(p)
    output_topic = _normalize_ros1_topic(p['output_topic'])
    single_shot_topic = _normalize_ros1_topic(p['single_shot_topic'])
    near_topic = _normalize_ros1_topic(p['near_topic'])
    trace_topic = _normalize_ros1_topic(p['trace_topic'])
    for name, topic in (
        ('input', p['input_topic'] if p.get('input_topic') else p['input']),
        ('odom', p['odom_topic'] if p.get('odom_topic') else p['odom']),
        ('output_topic', p['output_topic']),
        ('single_shot_topic', p['single_shot_topic']),
        ('near_topic', p['near_topic']),
        ('trace_topic', p['trace_topic']),
    ):
        if not _valid_ros1_topic(topic):
            raise ValueError(f'{name} requires a valid ROS topic (/..., ~... or ~/...)')
    if input_topic.rstrip('/').endswith('/cloud_raw') or input_topic.rstrip('/').endswith('/raw'):
        raise ValueError('SLAM persistence filter requires cloud_slam, not ordered raw input')
    if len({input_topic, output_topic, single_shot_topic, near_topic, trace_topic}) != 5:
        raise ValueError('input, output, single_shot, near and trace topics must differ')
    if not np.isfinite(p['log_period_sec']) or p['log_period_sec'] < 0.0:
        raise ValueError('log_period_sec must be finite and nonnegative')
    return PersistVoxelFilter(**{key: p[key] for key in CORE_KEYS})


def check_stack_config(path):
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not document:
        raise ValueError('config must be a non-empty mapping')
    validate_filter_parameters(document)
    merged = dict(FILTER_DEFAULTS, **document)
    input_topic, odom_topic = _resolve_topics(merged)
    if input_topic != '/odin1/cloud_slam':
        raise ValueError('ROS 1 SLAM stack requires input: /odin1/cloud_slam')
    if odom_topic != '/odin1/odometry':
        raise ValueError('ROS 1 SLAM stack requires odom: /odin1/odometry')
    if _normalize_ros1_topic(merged['output_topic']) != '/odin1/cloud_filtered':
        raise ValueError('ROS 1 SLAM stack requires output_topic: /odin1/cloud_filtered')
    if _normalize_ros1_topic(merged['trace_topic']) != '/odin_cloud_temporal_filter/trace':
        raise ValueError('ROS 1 SLAM stack requires trace_topic: /odin_cloud_temporal_filter/trace')
    return merged


def passthrough_stats(count, has_odom=False, reason=''):
    return dict(
        input_points=count, valid_points=0, near_points=0, tracked_points=0,
        far_points=0, persistent_points=0, single_shot_points=0,
        filtered_points=0, removed_points=0, roi_points=0, kept_roi_points=0,
        window_frames=0, unique_window_voxels=0, has_odom=has_odom,
        warmup=True, reset_reason=reason,
    )


class OdinSlamTemporalFilter:
    def __init__(self, node_name='odin_cloud_temporal_filter', init_node=True):
        if rospy is None:
            raise ImportError('rospy and ROS 1 message packages are required to run OdinSlamTemporalFilter')
        if init_node:
            rospy.init_node(node_name)

        raw_private = rospy.get_param('~', {})
        if not isinstance(raw_private, dict):
            raw_private = {}
        p = dict(FILTER_DEFAULTS)
        for name, default in FILTER_DEFAULTS.items():
            p[name] = rospy.get_param(f'~{name}', default)
        for key, value in raw_private.items():
            if key not in p:
                p[key] = value
        self.core = validate_filter_parameters(p)
        self.enabled = p['enable']
        self.input_topic, self.odom_topic = _resolve_topics(p)
        self.input = self.input_topic
        self.res = self.core.res
        self.window = self.core.window
        self.persist = self.core.persist
        self.near_radius = self.core.near_radius
        self.active_radius = self.core.active_radius
        self.output_topic = _normalize_ros1_topic(p['output_topic'])
        self.single_shot_topic = _normalize_ros1_topic(p['single_shot_topic'])
        self.near_topic = _normalize_ros1_topic(p['near_topic'])
        self.trace_topic = _normalize_ros1_topic(p['trace_topic'])
        self.expected_frame = p['expected_input_frame']
        self.log_period = p['log_period_sec']

        self._odom_xy = None
        self.pose_xy = None
        self._warned_no_odom = False
        self._warned_frame = False
        self._warned_odom_frame = False
        self._frames = 0
        self._total_removed = 0
        self._last_warning = 0.0
        self.dt_sum = 0.0
        self.dt_max = 0.0

        self.publisher = rospy.Publisher(self.output_topic, PointCloud2, queue_size=1)
        private_filtered = '~cloud_filtered'
        if rospy.resolve_name(private_filtered) != rospy.resolve_name(self.output_topic):
            self.private_filtered_publisher = rospy.Publisher(
                private_filtered, PointCloud2, queue_size=1)
        else:
            self.private_filtered_publisher = None
        self.pub_filtered = self.private_filtered_publisher or self.publisher
        self.single_shot_publisher = rospy.Publisher(
            self.single_shot_topic, PointCloud2, queue_size=1)
        self.pub_single = self.single_shot_publisher
        self.near_publisher = rospy.Publisher(
            self.near_topic, PointCloud2, queue_size=1)
        self.pub_near = self.near_publisher
        self.trace_publisher = rospy.Publisher(self.trace_topic, String, queue_size=20)

        self.odom_subscription = rospy.Subscriber(
            self.odom_topic, Odometry, self.on_odom, queue_size=1, tcp_nodelay=True)
        self.subscription = rospy.Subscriber(
            self.input_topic, PointCloud2, self.on_cloud,
            queue_size=1, buff_size=2**24, tcp_nodelay=True)

        rospy.loginfo(
            '%s -> %s & ~cloud_filtered '
            '(res %.3f m, window %d, persist %d, near %.2f m, active %.2f m)',
            self.input_topic, self.output_topic,
            self.res, self.window, self.persist,
            self.near_radius, self.active_radius)

    def on_odom(self, message):
        pos = message.pose.pose.position
        ox, oy = float(pos.x), float(pos.y)
        if not (np.isfinite(ox) and np.isfinite(oy)):
            return
        self._odom_xy = (ox, oy)
        self.pose_xy = np.array([ox, oy], dtype=np.float64)
        if (not self._warned_odom_frame and message.header.frame_id
                and self.expected_frame and message.header.frame_id != self.expected_frame):
            self._warned_odom_frame = True
            rospy.logwarn("odom frame is '%s'", message.header.frame_id)

    _odom_callback = on_odom

    def on_cloud(self, message):
        t0 = time.perf_counter()
        stamp_sec, stamp_ns = _stamp_to_sec_and_ns(message.header.stamp)
        odom_xy = self._odom_xy
        if (self.expected_frame and message.header.frame_id != self.expected_frame
                and not self._warned_frame):
            self._warned_frame = True
            rospy.logwarn(
                "cloud frame is '%s', expected '%s'",
                message.header.frame_id, self.expected_frame)
        if odom_xy is None and not self._warned_no_odom:
            self._warned_no_odom = True
            rospy.logwarn('no odometry yet, near/active radius disabled')

        try:
            xyz, rgb = parse_pointcloud_xyz_rgb(message)
            filtered_mask, single_shot_mask, near_mask, stats = self.core.classify(
                xyz, odom_xy=odom_xy, enabled=self.enabled)
            filtered_msg = pack_cloud(
                message.header, xyz[filtered_mask], rgb[filtered_mask])
            single_shot_msg = pack_cloud(
                message.header, xyz[single_shot_mask],
                np.full(int(single_shot_mask.sum()), 0x00FF0000, dtype=np.uint32))
            near_msg = pack_cloud(
                message.header, xyz[near_mask],
                np.full(int(near_mask.sum()), 0x00FFFF00, dtype=np.uint32))
        except Exception as exc:
            self.core.reset()
            stats = passthrough_stats(
                int(message.width) * int(message.height),
                has_odom=odom_xy is not None,
                reason='exception')
            filtered_msg = message
            empty_xyz = np.empty((0, 3), dtype=np.float32)
            empty_u32 = np.empty(0, dtype=np.uint32)
            single_shot_msg = pack_cloud(message.header, empty_xyz, empty_u32)
            near_msg = pack_cloud(message.header, empty_xyz, empty_u32)
            now = time.monotonic()
            if now - self._last_warning >= self.log_period:
                rospy.logwarn('Persist filter exception, passthrough: %s', exc)
                self._last_warning = now

        self.publisher.publish(filtered_msg)
        if self.private_filtered_publisher is not None:
            self.private_filtered_publisher.publish(filtered_msg)
        self.single_shot_publisher.publish(single_shot_msg)
        self.near_publisher.publish(near_msg)

        self._frames += 1
        self._total_removed += stats['removed_points']
        dt = (time.perf_counter() - t0) * 1e3
        self.dt_sum += dt
        self.dt_max = max(self.dt_max, dt)
        if self._frames % 20 == 0:
            rospy.loginfo(
                'frames=%d pts=%d kept=%d single=%d near=%d ms avg=%.1f max=%.1f',
                self._frames, stats['valid_points'], stats['filtered_points'],
                stats['single_shot_points'], stats['near_points'],
                self.dt_sum / 20.0, self.dt_max)
            self.dt_sum = 0.0
            self.dt_max = 0.0

        trace = dict(
            stats,
            stamp=stamp_sec,
            stamp_ns=stamp_ns,
            frame=self._frames,
            algorithm='voxel_persistence_near_blindzone',
            fixed_frame=message.header.frame_id,
            enable=self.enabled,
            res=self.core.res,
            window=self.core.window,
            persist=self.core.persist,
            near_radius=self.core.near_radius,
            active_radius=self.core.active_radius,
            total_removed_points=self._total_removed,
            elapsed_ms=round(dt, 3),
        )
        self.trace_publisher.publish(String(data=json.dumps(trace, separators=(',', ':'))))

    _callback = on_cloud


PersistFilter = OdinSlamTemporalFilter
PersistFilterNode = OdinSlamTemporalFilter


def main(args=None, default_node_name='odin_cloud_temporal_filter'):
    argv = sys.argv[1:] if args is None else args
    if argv and argv[0] == '--check-config':
        if len(argv) != 2:
            raise SystemExit('usage: odin_slam_temporal_filter.py --check-config CONFIG.yaml')
        try:
            params = check_stack_config(argv[1])
        except (OSError, ValueError, TypeError, yaml.YAMLError) as exc:
            raise SystemExit(f'invalid SLAM filter configuration: {exc}') from exc
        print('SLAM filter configuration OK: algorithm=voxel_persistence_near_blindzone '
              f'res={params["res"]} window={params["window"]} persist={params["persist"]} '
              f'near={params["near_radius"]} active={params["active_radius"]}')
        return
    if hasattr(os, 'sched_getaffinity') and hasattr(os, 'sched_setaffinity'):
        try:
            cpus = os.sched_getaffinity(0)
            non_neupan = {c for c in cpus if c >= 2}
            if non_neupan and len(cpus) > 2:
                os.sched_setaffinity(0, non_neupan)
        except OSError:
            pass
    OdinSlamTemporalFilter(node_name=default_node_name)
    rospy.spin()


if __name__ == '__main__':
    main()
