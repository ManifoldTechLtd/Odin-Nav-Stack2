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
from pathlib import Path
import struct

import numpy as np
import pytest

try:
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header
    HAS_ROS_MSGS = True
except ImportError:
    HAS_ROS_MSGS = False


SCRIPT = Path(__file__).parents[1] / 'scripts/slam_cloud_filter.py'


def load_module():
    assert SCRIPT.exists(), 'slam_cloud_filter.py is missing'
    spec = importlib.util.spec_from_file_location('ros1_slam_cloud_filter_unit', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_filter(**options):
    module = load_module()
    assert hasattr(module, 'PersistVoxelFilter'), 'PersistVoxelFilter is not implemented'
    assert module.SlamVoxelFilter is module.PersistVoxelFilter
    return module.PersistVoxelFilter(**options)


def test_voxel_key_matches_bit_packing():
    module = load_module()
    pts = np.array([
        [0.001, -0.001, 0.025],
        [0.040, 0.060, -0.040],
    ], dtype=np.float32)
    keys = module.PersistVoxelFilter.voxel_keys(pts, 0.02)
    q = np.floor(pts / 0.02).astype(np.int64)
    bias = 1 << 20
    expected = ((q[:, 0] + bias) << 42) | ((q[:, 1] + bias) << 21) | (q[:, 2] + bias)
    np.testing.assert_array_equal(keys, expected)
    assert keys.dtype == np.int64


def test_counts_frames_not_points_within_same_frame():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    # 4 points in the same 2cm voxel in a single frame must count as 1 frame hit, not 4.
    cluster_same_voxel = np.array([
        [1.001, 0.001, 0.101],
        [1.005, 0.002, 0.102],
        [1.009, 0.003, 0.103],
        [1.012, 0.004, 0.104],
    ], dtype=np.float32)
    filtered, single_shot, near, stats = flt.classify(cluster_same_voxel, odom_xy=(0.0, 0.0))
    assert not filtered.any()
    assert single_shot.all()
    assert not near.any()
    assert stats['tracked_points'] == 4
    assert stats['single_shot_points'] == 4
    assert stats['persistent_points'] == 0

    # Second frame hits the same voxel -> count reaches 2 >= persist, all 4 points become persistent.
    filtered, single_shot, near, stats = flt.classify(cluster_same_voxel, odom_xy=(0.0, 0.0))
    assert filtered.all()
    assert not single_shot.any()
    assert not near.any()
    assert stats['persistent_points'] == 4
    assert stats['single_shot_points'] == 0


def test_fifo_window_evicts_old_frame_sets():
    flt = make_filter(res=0.02, window=3, persist=2, near_radius=0.5, active_radius=2.0)
    target = np.array([[1.0, 0.0, 0.0]], dtype=np.float32)
    other = np.array([[1.5, 0.0, 0.0]], dtype=np.float32)

    filtered, single_shot, _, _ = flt.classify(target, odom_xy=(0.0, 0.0))
    assert not filtered[0] and single_shot[0]

    for _ in range(3):
        flt.classify(other, odom_xy=(0.0, 0.0))

    filtered, single_shot, _, _ = flt.classify(target, odom_xy=(0.0, 0.0))
    assert not filtered[0] and single_shot[0]


def test_near_blind_zone_is_excluded_from_tracking_and_filtered():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    pt = np.array([[10.3, 20.0, 0.0]], dtype=np.float32)
    for _ in range(4):
        filtered, single_shot, near, stats = flt.classify(pt, odom_xy=(10.0, 20.0))
        assert near.tolist() == [True]
        assert filtered.tolist() == [False]
        assert single_shot.tolist() == [False]
        assert stats['near_points'] == 1
        assert stats['tracked_points'] == 0

    filtered, single_shot, near, _ = flt.classify(pt, odom_xy=(9.3, 20.0))
    assert near.tolist() == [False]
    assert single_shot.tolist() == [True]
    assert filtered.tolist() == [False]


def test_far_points_passthrough_immediately_without_tracking():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    far_pt = np.array([[2.5, 0.0, 0.0]], dtype=np.float32)
    filtered, single_shot, near, stats = flt.classify(far_pt, odom_xy=(0.0, 0.0))
    assert filtered.tolist() == [True]
    assert single_shot.tolist() == [False]
    assert near.tolist() == [False]
    assert stats['far_points'] == 1
    assert stats['tracked_points'] == 0


def test_zero_or_negative_radii_and_missing_odom_behavior():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.0, active_radius=0.0)
    pts = np.array([[0.1, 0.0, 0.0], [10.0, 0.0, 0.0]], dtype=np.float32)
    filtered, single_shot, near, stats = flt.classify(pts, odom_xy=(0.0, 0.0))
    assert not near.any()
    assert single_shot.all()
    assert not filtered.any()
    assert stats['far_points'] == 0
    assert stats['tracked_points'] == 2

    flt_no_odom = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    filtered, single_shot, near, stats = flt_no_odom.classify(pts, odom_xy=None)
    assert not near.any()
    assert single_shot.all()
    assert not filtered.any()
    assert not stats['has_odom']
    assert stats['tracked_points'] == 2


def test_non_finite_points_are_dropped_from_all_three_outputs():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    pts = np.array([
        [np.nan, 0.0, 0.0],
        [1.0, np.inf, 0.0],
        [1.0, 0.0, -np.inf],
        [0.2, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [2.5, 0.0, 0.0],
    ], dtype=np.float32)
    filtered, single_shot, near, stats = flt.classify(pts, odom_xy=(0.0, 0.0))
    assert not (filtered[:3] | single_shot[:3] | near[:3]).any()
    assert near.tolist() == [False, False, False, True, False, False]
    assert single_shot.tolist() == [False, False, False, False, True, False]
    assert filtered.tolist() == [False, False, False, False, False, True]
    assert stats['input_points'] == 6
    assert stats['valid_points'] == 3


def test_disabled_filter_passes_finite_points_and_clears_history():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    pts = np.array([[0.2, 0.0, 0.0], [1.0, 0.0, 0.0], [np.nan, 0.0, 0.0]], dtype=np.float32)
    flt.classify(pts, odom_xy=(0.0, 0.0), enabled=True)
    assert len(flt.history) == 1
    filtered, single_shot, near, stats = flt.classify(pts, odom_xy=(0.0, 0.0), enabled=False)
    assert filtered.tolist() == [True, True, False]
    assert not single_shot.any()
    assert not near.any()
    assert flt.history == []
    assert stats['filtered_points'] == 2
    assert stats['removed_points'] == 0


def test_process_matches_classify():
    flt = make_filter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    pts = np.array([[0.2, 0.0, 0.0], [1.0, 0.0, 0.0], [2.5, 0.0, 0.0]], dtype=np.float32)
    keep1, stats1 = flt.process(pts, odom_xy=(0.0, 0.0))
    assert keep1.tolist() == [False, False, True]
    assert stats1['removed_points'] == 2
    keep2, stats2 = flt.process(pts, odom_xy=(0.0, 0.0))
    assert keep2.tolist() == [False, True, True]
    assert stats2['persistent_points'] == 1


@pytest.mark.skipif(not HAS_ROS_MSGS, reason='sensor_msgs.msg not available in environment')
def test_parse_and_pack_16byte_xyz_rgb_clouds():
    module = load_module()
    header = Header(frame_id='odom')
    if hasattr(header.stamp, 'secs'):
        header.stamp.secs = 123
        header.stamp.nsecs = 456
    else:
        header.stamp.sec = 123
        header.stamp.nanosec = 456
    fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name='confidence', offset=16, datatype=PointField.UINT16, count=1),
    ]
    rgb_bits = 0x112233
    rgb_f32 = np.uint32(rgb_bits).view(np.float32)
    raw_bytes = (
        struct.pack('<fff f H', 1.0, 2.0, 3.0, float(rgb_f32), 100)
        + struct.pack('<fff f H', float('nan'), 0.0, 0.0, float(rgb_f32), 50)
    )
    msg = PointCloud2(
        header=header, height=1, width=2, is_bigendian=False,
        point_step=18, row_step=36, is_dense=False, fields=fields, data=raw_bytes)

    xyz, rgb = module.parse_pointcloud_xyz_rgb(msg)
    assert xyz.shape == (2, 3)
    assert rgb.shape == (2,)
    assert int(rgb.view(np.uint32)[0]) == rgb_bits

    out_filtered = module.pack_xyz_rgb_cloud(header, xyz[:1], rgb[:1])
    assert out_filtered.header == header
    assert out_filtered.point_step == 16
    assert out_filtered.row_step == 16
    assert out_filtered.width == 1 and out_filtered.height == 1
    assert [f.name for f in out_filtered.fields] == ['x', 'y', 'z', 'rgb']
    unpacked = np.frombuffer(out_filtered.data, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    assert int(unpacked['rgb'][0]) == rgb_bits

    out_near = module.pack_xyz_rgb_cloud(header, xyz[:1], module.COLOR_NEAR_RGB_F32)
    unpacked_near = np.frombuffer(out_near.data, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    assert int(unpacked_near['rgb'][0]) == 0xFFFF00

    out_single = module.pack_xyz_rgb_cloud(header, xyz[:1], module.COLOR_SINGLE_SHOT_RGB_F32)
    unpacked_single = np.frombuffer(out_single.data, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
    assert int(unpacked_single['rgb'][0]) == 0xFF0000


def test_matches_ros2_core_outputs_exactly():
    ros2_script = Path(__file__).parents[4] / 'ros2_ws/src/map_planner/scripts/slam_cloud_filter.py'
    if not ros2_script.exists() or not HAS_ROS_MSGS:
        pytest.skip('ROS 2 slam_cloud_filter.py or sensor_msgs not available')
    ros1_mod = load_module()
    spec = importlib.util.spec_from_file_location('ros2_slam_cloud_filter_cmp', ros2_script)
    ros2_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ros2_mod)

    f1 = ros1_mod.PersistVoxelFilter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    f2 = ros2_mod.PersistVoxelFilter(res=0.02, window=5, persist=2, near_radius=0.5, active_radius=2.0)
    rng = np.random.default_rng(42)
    base = rng.uniform(-3.0, 3.0, size=(200, 3)).astype(np.float32)
    for step in range(8):
        noise = rng.uniform(-2.0, 2.0, size=(30, 3)).astype(np.float32)
        frame = np.vstack([base, noise, [[np.nan, 0.0, 0.0]]]).astype(np.float32)
        odom = (0.1 * step, -0.05 * step)
        r1 = f1.classify(frame, odom_xy=odom)
        r2 = f2.classify(frame, odom_xy=odom)
        for m1, m2 in zip(r1[:3], r2[:3]):
            np.testing.assert_array_equal(m1, m2)
        assert r1[3] == r2[3]


@pytest.mark.parametrize('options', [
    {'res': 0.0},
    {'res': -0.01},
    {'res': np.nan},
    {'window': 1},
    {'window': True},
    {'persist': 1},
    {'persist': 6, 'window': 5},
    {'persist': False},
    {'near_radius': np.nan},
    {'active_radius': np.inf},
    {'near_radius': 2.5, 'active_radius': 2.0},
])
def test_invalid_parameters_rejected(options):
    with pytest.raises(ValueError):
        make_filter(**options)


def test_bad_xyz_shape_raises():
    flt = make_filter()
    with pytest.raises(ValueError):
        flt.process(np.zeros((3, 2)))
