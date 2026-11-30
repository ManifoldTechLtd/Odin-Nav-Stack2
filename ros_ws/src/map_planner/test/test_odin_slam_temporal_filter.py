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

import importlib.util
import json
from pathlib import Path
import struct
import subprocess
import sys
import types
import xml.etree.ElementTree as ET

import numpy as np
import pytest


PKG_ROOT = Path(__file__).parents[1]
SCRIPT = PKG_ROOT / 'scripts/odin_slam_temporal_filter.py'
CORE_SCRIPT = PKG_ROOT / 'scripts/slam_cloud_filter.py'
CONFIG = PKG_ROOT / 'config/odin_cloud_filter.yaml'
LAUNCH = PKG_ROOT / 'launch/whole.launch'


def load_module(name='ros1_odin_slam_temporal_filter_test'):
    assert SCRIPT.exists(), 'ROS 1 odin_slam_temporal_filter.py is missing'
    script_dir = str(SCRIPT.parent)
    if script_dir not in sys.path:
        sys.path.insert(0, script_dir)
    spec = importlib.util.spec_from_file_location(name, SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeStamp:
    def __init__(self, secs=0, nsecs=0):
        self.secs = int(secs)
        self.nsecs = int(nsecs)

    def to_sec(self):
        return float(self.secs) + float(self.nsecs) * 1e-9

    def to_nsec(self):
        return int(self.secs) * 10**9 + int(self.nsecs)

    def __eq__(self, other):
        return isinstance(other, FakeStamp) and self.secs == other.secs and self.nsecs == other.nsecs


class FakeHeader:
    def __init__(self, frame_id='odom', secs=0, nsecs=0):
        self.frame_id = frame_id
        self.stamp = FakeStamp(secs, nsecs)

    def __eq__(self, other):
        return (isinstance(other, FakeHeader)
                and self.frame_id == other.frame_id
                and self.stamp == other.stamp)


class FakePointField:
    FLOAT32 = 7
    UINT16 = 4

    def __init__(self, name='', offset=0, datatype=7, count=1):
        self.name = name
        self.offset = offset
        self.datatype = datatype
        self.count = count


class FakePointCloud2:
    def __init__(self, header=None, height=0, width=0, fields=None,
                 is_bigendian=False, point_step=0, row_step=0, data=b'', is_dense=False):
        self.header = header or FakeHeader()
        self.height = height
        self.width = width
        self.fields = list(fields) if fields is not None else []
        self.is_bigendian = is_bigendian
        self.point_step = point_step
        self.row_step = row_step
        self.data = data
        self.is_dense = is_dense


class FakeString:
    def __init__(self, data=''):
        self.data = data


class FakeOdometry:
    def __init__(self, x=0.0, y=0.0, frame_id='odom', secs=0, nsecs=0):
        self.header = FakeHeader(frame_id=frame_id, secs=secs, nsecs=nsecs)
        pos = types.SimpleNamespace(x=float(x), y=float(y), z=0.0)
        self.pose = types.SimpleNamespace(pose=types.SimpleNamespace(position=pos))


class FakePublisher:
    def __init__(self, topic, msg_type, queue_size=1):
        self.topic = topic
        self.msg_type = msg_type
        self.queue_size = queue_size
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class FakeSubscriber:
    def __init__(self, topic, msg_type, callback, **kwargs):
        self.topic = topic
        self.msg_type = msg_type
        self.callback = callback
        self.kwargs = kwargs


class FakeRospy:
    def __init__(self, params=None, node_name='odin_cloud_temporal_filter'):
        self.params = dict(params or {})
        self.node_name = node_name
        self.publishers = {}
        self.subscribers = {}
        self.warnings = []
        self.infos = []

    def init_node(self, name):
        self.node_name = name

    def get_param(self, key, default=None):
        if key == '~':
            return dict(self.params)
        if key.startswith('~'):
            key = key[1:]
        return self.params.get(key, default)

    def resolve_name(self, name):
        if name.startswith('~'):
            return f'/{self.node_name}/{name[1:]}'
        return name

    def Publisher(self, topic, msg_type, queue_size=1):
        pub = FakePublisher(topic, msg_type, queue_size=queue_size)
        self.publishers[topic] = pub
        return pub

    def Subscriber(self, topic, msg_type, callback, **kwargs):
        sub = FakeSubscriber(topic, msg_type, callback, **kwargs)
        self.subscribers[topic] = sub
        return sub

    def loginfo(self, msg, *args):
        self.infos.append(msg % args if args else msg)

    def logwarn(self, msg, *args):
        self.warnings.append(msg % args if args else msg)

    def spin(self):
        pass


def make_cloud_msg(points, index=1, frame='odom', custom_rgb=None):
    secs, nsecs = divmod(index * 10**8, 10**9)
    header = FakeHeader(frame_id=frame, secs=secs, nsecs=nsecs)
    if custom_rgb is not None:
        fields = [
            FakePointField(name='x', offset=0, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='y', offset=4, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='z', offset=8, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='rgb', offset=12, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='confidence', offset=16, datatype=FakePointField.UINT16, count=1),
        ]
        payload = b''.join(
            struct.pack('<fffIH', float(p[0]), float(p[1]), float(p[2]), int(rgb_val), 65530)
            for p, rgb_val in zip(points, custom_rgb)
        )
        return FakePointCloud2(
            header=header, height=1, width=len(points),
            point_step=18, row_step=len(payload), fields=fields, data=payload)
    fields = [
        FakePointField(name='x', offset=0, datatype=FakePointField.FLOAT32, count=1),
        FakePointField(name='y', offset=4, datatype=FakePointField.FLOAT32, count=1),
        FakePointField(name='z', offset=8, datatype=FakePointField.FLOAT32, count=1),
    ]
    payload = b''.join(struct.pack('<fff', float(p[0]), float(p[1]), float(p[2])) for p in points)
    return FakePointCloud2(
        header=header, height=1, width=len(points),
        point_step=12, row_step=len(payload), fields=fields, data=payload)


def unpack_records(cloud):
    assert cloud.point_step == 16
    assert [f.name for f in cloud.fields] == ['x', 'y', 'z', 'rgb']
    return np.frombuffer(
        cloud.data, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])


def build_fake_node(monkeypatch, params=None):
    module = load_module()
    core_mod = sys.modules['slam_cloud_filter']
    fake_rospy = FakeRospy(params=params)
    monkeypatch.setattr(module, 'rospy', fake_rospy)
    monkeypatch.setattr(module, 'PointCloud2', FakePointCloud2)
    monkeypatch.setattr(module, 'Odometry', FakeOdometry)
    monkeypatch.setattr(module, 'String', FakeString)
    monkeypatch.setattr(core_mod, 'PointCloud2', FakePointCloud2)
    monkeypatch.setattr(core_mod, 'PointField', FakePointField)
    monkeypatch.setattr(
        core_mod,
        'OUTPUT_FIELDS',
        [
            FakePointField(name='x', offset=0, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='y', offset=4, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='z', offset=8, datatype=FakePointField.FLOAT32, count=1),
            FakePointField(name='rgb', offset=12, datatype=FakePointField.FLOAT32, count=1),
        ],
    )
    node = module.OdinSlamTemporalFilter()
    return node, fake_rospy


@pytest.mark.parametrize('changes', [
    {'input': '/odin1/cloud_raw'},
    {'input_topic': '/manifold/cloud/raw'},
    {'res': 0.0},
    {'res': -0.02},
    {'res': float('nan')},
    {'window': 1},
    {'persist': 1},
    {'persist': 6, 'window': 5},
    {'near_radius': 2.5, 'active_radius': 2.0},
    {'enable': 'true'},
    {'output_topic': '/odin1/cloud_slam'},
    {'single_shot_topic': 'relative_topic'},
    {'near_topic': '~/'},
    {'unknown_parameter': 1},
    # Obsolete ROS 1 two-frame geometric temporal filter parameters must be rejected.
    {'roi_radius_m': 0.8},
    {'voxel_size_m': 0.03},
    {'min_range_drop_m': 0.10},
    {'angular_bin_deg': 0.5},
    {'fixed_frame': 'odom'},
    {'reference_frame': 'lidar'},
])
def test_bad_configuration_rejected(changes):
    module = load_module()
    with pytest.raises(ValueError):
        module.validate_filter_parameters(changes)


def test_navigation_yaml_uses_persist_filter_parameters():
    module = load_module()
    params = module.check_stack_config(CONFIG)
    assert params['input'] == '/odin1/cloud_slam'
    assert params['odom'] == '/odin1/odometry'
    assert params['output_topic'] == '/odin1/cloud_filtered'
    assert params['single_shot_topic'] == '~cloud_single_shot'
    assert params['near_topic'] == '~cloud_near'
    assert params['trace_topic'] == '/odin_cloud_temporal_filter/trace'
    assert params['res'] == pytest.approx(0.02)
    assert params['window'] == 5
    assert params['persist'] == 2
    assert params['near_radius'] == pytest.approx(0.0)
    assert params['active_radius'] == pytest.approx(2.0)


def test_cli_check_config_succeeds():
    proc = subprocess.run(
        [sys.executable, str(SCRIPT), '--check-config', str(CONFIG)],
        capture_output=True, text=True, check=False,
    )
    assert proc.returncode == 0, proc.stderr
    assert 'algorithm=voxel_persistence_near_blindzone' in proc.stdout
    assert 'near=0.0' in proc.stdout


def test_whole_launch_loads_persist_filter_yaml_without_obsolete_params():
    tree = ET.parse(LAUNCH)
    root = tree.getroot()
    filter_nodes = [
        node for node in root.findall('node')
        if node.attrib.get('name') == 'odin_cloud_temporal_filter'
    ]
    assert len(filter_nodes) == 1
    filter_node = filter_nodes[0]
    assert filter_node.attrib.get('type') == 'odin_slam_temporal_filter.py'
    rosparams = filter_node.findall('rosparam')
    assert any('odin_cloud_filter.yaml' in rp.attrib.get('file', '') for rp in rosparams)
    obsolete = {'roi_radius_m', 'voxel_size_m', 'min_range_drop_m', 'angular_bin_deg',
                'fixed_frame', 'reference_frame', 'tf_timeout_sec'}
    declared = {p.attrib.get('name') for p in filter_node.findall('param')}
    assert not (declared & obsolete)


def test_splits_near_single_shot_persistent_and_far_into_three_clouds(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch, params={
        'res': 0.02, 'window': 5, 'persist': 2,
        'near_radius': 0.5, 'active_radius': 2.0,
    })
    assert '/odin1/cloud_slam' in fake_rospy.subscribers
    assert '/odin1/odometry' in fake_rospy.subscribers
    assert fake_rospy.subscribers['/odin1/cloud_slam'].kwargs.get('buff_size') == 2**24

    node.on_odom(FakeOdometry(10.0, 0.0, secs=0, nsecs=10**8))
    pts = [[10.2, 0.0, 0.0], [11.0, 0.0, 0.0], [12.5, 0.0, 0.0]]
    colors = [0x010203, 0x112233, 0x445566]

    msg1 = make_cloud_msg(pts, index=1, custom_rgb=colors)
    node.on_cloud(msg1)

    rec_f = unpack_records(fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1])
    rec_priv = unpack_records(fake_rospy.publishers['~cloud_filtered'].messages[-1])
    rec_s = unpack_records(fake_rospy.publishers['~cloud_single_shot'].messages[-1])
    rec_n = unpack_records(fake_rospy.publishers['~cloud_near'].messages[-1])
    trace1 = json.loads(fake_rospy.publishers['/odin_cloud_temporal_filter/trace'].messages[-1].data)

    assert len(rec_f) == 1 and pytest.approx(float(rec_f['x'][0])) == 12.5
    assert int(rec_f['rgb'][0]) == 0x445566
    assert len(rec_priv) == 1
    assert len(rec_s) == 1 and pytest.approx(float(rec_s['x'][0])) == 11.0
    assert int(rec_s['rgb'][0]) == 0xFF0000
    assert len(rec_n) == 1 and pytest.approx(float(rec_n['x'][0])) == 10.2
    assert int(rec_n['rgb'][0]) == 0xFFFF00
    assert trace1['algorithm'] == 'voxel_persistence_near_blindzone'
    assert trace1['stamp'] == pytest.approx(0.1)
    assert trace1['stamp_ns'] == 10**8
    assert trace1['near_points'] == 1
    assert trace1['single_shot_points'] == 1
    assert trace1['persistent_points'] == 0
    assert trace1['far_points'] == 1

    pts2 = pts + [[11.5, 0.2, 0.0]]
    colors2 = colors + [0x778899]
    node.on_cloud(make_cloud_msg(pts2, index=2, custom_rgb=colors2))
    rec_f2 = unpack_records(fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1])
    rec_s2 = unpack_records(fake_rospy.publishers['~cloud_single_shot'].messages[-1])
    rec_n2 = unpack_records(fake_rospy.publishers['~cloud_near'].messages[-1])
    trace2 = json.loads(fake_rospy.publishers['/odin_cloud_temporal_filter/trace'].messages[-1].data)

    assert len(rec_f2) == 2
    np.testing.assert_allclose(rec_f2['x'], [11.0, 12.5])
    assert rec_f2['rgb'].tolist() == [0x112233, 0x445566]
    assert len(rec_s2) == 1 and pytest.approx(float(rec_s2['x'][0])) == 11.5
    assert int(rec_s2['rgb'][0]) == 0xFF0000
    assert len(rec_n2) == 1 and pytest.approx(float(rec_n2['x'][0])) == 10.2
    assert int(rec_n2['rgb'][0]) == 0xFFFF00
    assert trace2['persistent_points'] == 1
    assert trace2['single_shot_points'] == 1


def test_missing_odom_tracks_all_points_and_warns_once(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch, params={
        'res': 0.02, 'window': 5, 'persist': 2,
        'near_radius': 0.5, 'active_radius': 2.0,
    })
    pts = [[0.1, 0.0, 0.0], [5.0, 0.0, 0.0]]
    node.on_cloud(make_cloud_msg(pts, index=1))
    trace1 = json.loads(fake_rospy.publishers['/odin_cloud_temporal_filter/trace'].messages[-1].data)
    assert not trace1['has_odom']
    assert fake_rospy.publishers['~cloud_near'].messages[-1].width == 0
    assert fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1].width == 0
    assert fake_rospy.publishers['~cloud_single_shot'].messages[-1].width == 2
    assert node._warned_no_odom is True

    node.on_cloud(make_cloud_msg(pts, index=2))
    assert fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1].width == 2
    assert fake_rospy.publishers['~cloud_single_shot'].messages[-1].width == 0
    assert len([w for w in fake_rospy.warnings if 'no odometry' in w]) == 1


def test_non_odom_frame_warns_once_and_preserves_header(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch)
    node.on_odom(FakeOdometry(0.0, 0.0))
    node.on_cloud(make_cloud_msg([[3.0, 0.0, 0.0]], index=1, frame='lidar'))
    out = fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1]
    assert out.header.frame_id == 'lidar'
    assert out.width == 1
    assert node._warned_frame is True


def test_disabled_filter_passes_finite_points_and_clears_history(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch, params={'enable': False})
    node.on_cloud(make_cloud_msg([[0.2, 0.0, 0.0], [1.0, 0.0, 0.0]], index=1))
    assert fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1].width == 2
    assert fake_rospy.publishers['~cloud_single_shot'].messages[-1].width == 0
    assert fake_rospy.publishers['~cloud_near'].messages[-1].width == 0
    trace = json.loads(fake_rospy.publishers['/odin_cloud_temporal_filter/trace'].messages[-1].data)
    assert trace['removed_points'] == 0


def test_malformed_cloud_triggers_exception_passthrough_and_resets_history(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch)
    node.on_odom(FakeOdometry(0.0, 0.0))
    node.on_cloud(make_cloud_msg([[1.0, 0.0, 0.0]], index=1))
    assert len(node.core.history) == 1

    bad = FakePointCloud2(header=FakeHeader(secs=1), height=1, width=2, point_step=4, row_step=8, data=b'\x00' * 8)
    node.on_cloud(bad)
    assert node.core.history == []
    assert fake_rospy.publishers['/odin1/cloud_filtered'].messages[-1] is bad
    assert fake_rospy.publishers['~cloud_single_shot'].messages[-1].width == 0
    assert fake_rospy.publishers['~cloud_near'].messages[-1].width == 0
    trace = json.loads(fake_rospy.publishers['/odin_cloud_temporal_filter/trace'].messages[-1].data)
    assert trace['reset_reason'] == 'exception'


def test_ros2_style_private_topic_prefix_is_normalized_for_ros1(monkeypatch):
    node, fake_rospy = build_fake_node(monkeypatch, params={
        'single_shot_topic': '~/cloud_single_shot',
        'near_topic': '~/cloud_near',
    })
    assert node.single_shot_topic == '~cloud_single_shot'
    assert node.near_topic == '~cloud_near'
    assert '~cloud_single_shot' in fake_rospy.publishers
    assert '~cloud_near' in fake_rospy.publishers
