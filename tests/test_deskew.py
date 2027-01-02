"""Deskew math on a synthetic rotating scene (no hardware, no ROS)."""

import numpy as np
import pytest

from lumirion_vlp16 import velodyne as vlp
from lumirion_vlp16.deskew import (HeadModel, cloud_point_times, deskew_points,
                                   single_angle_points)
from lumirion_vlp16.encoder import EncoderTrack
from lumirion_vlp16.geometry import (look_rotation, matrix_to_quat, matrix_to_rpy,
                                     pose_from_config, quat_to_matrix, rpy_to_matrix)
from lumirion_vlp16.pipeline import deskew_scan, sweep_masks
from lumirion_vlp16.pointcloud import array_to_cloud_parts, cloud_to_array, make_struct

import synthetic as syn

T0 = 1000.0


@pytest.fixture(scope='module')
def scan():
    motion = syn.HeadMotion()
    head = syn.head_model()
    packets, stamps = syn.generate_vlp16(1.2, motion, head, t0=T0)
    et, ea = syn.encoder_samples(motion, -0.1, 1.4, t0=T0)
    return motion, head, packets, stamps, EncoderTrack(et, ea)


def test_packet_roundtrip_geometry():
    """Encoded distances decode to points on the ray, quantised to 2 mm."""
    az = np.arange(12) * 0.4 + 359.0
    dist = np.linspace(1.0, 50.0, 12 * 32).reshape(12, 32)
    dec = vlp.decode_packet(vlp.encode_packet(az, dist, device_time_us=42))
    assert dec.device_time_us == 42
    assert len(dec.xyz) == 12 * 32
    lasers = np.tile(np.arange(32) % 16, 12)
    r = np.linalg.norm(dec.xyz - vlp.laser_origin(lasers), axis=1)
    assert np.allclose(r, dist.ravel(), atol=0.0011)
    assert dec.t_offset_us.max() == pytest.approx(11 * vlp.BLOCK_US + vlp.FIRING_US + 15 * 2.304)
    assert np.all((dec.azimuth_deg >= 0) & (dec.azimuth_deg < 360))


def test_device_clock_mapping_removes_jitter():
    rng = np.random.default_rng(5)
    dev_us = (3_599_000_000 + np.arange(5000) * 1327.104).astype(np.int64) % 3_600_000_000
    true_host = 50.0 + np.arange(5000) * 1327.104e-6
    host = true_host + 3e-4 + rng.exponential(2e-3, 5000)
    mapped = vlp.DeviceClockMapper(window_s=2.0).fit(dev_us, host)
    err = mapped - (true_host + 3e-4)
    assert np.max(np.abs(err)) < 2e-4          # host jitter was up to ~15 ms


def test_deskew_recovers_scene(scan):
    motion, head, packets, stamps, enc = scan
    lidar = vlp.decode_scan(packets, stamps)
    lidar['time'] = lidar['time'] - 3e-4      # remove the simulated latency floor
    out = deskew_scan(lidar, enc, head, min_range=0.5)
    err = syn.surface_distance(out['xyz'])
    assert len(err) > 100_000
    assert np.median(err) < 0.004
    assert np.percentile(err, 99) < 0.03

    # The same points with one head angle per 100 ms scan are visibly smeared.
    t = lidar['time']
    scan_id = np.floor((t - t.min()) / 0.1)
    smeared = []
    for k in np.unique(scan_id)[:5]:
        m = scan_id == k
        smeared.append(single_angle_points(lidar['xyz'][m], float(t[m].mean()), enc, head))
    smeared = np.concatenate(smeared)
    # Floor/ceiling points stay on their planes under any rotation about Z, so
    # judge the smear on walls and objects.
    off_floor = (np.abs(smeared[:, 2] - syn.ROOM_MIN[2]) > 0.1) & \
        (np.abs(smeared[:, 2] - syn.ROOM_MAX[2]) > 0.1)
    base_err = syn.surface_distance(smeared[off_floor])
    assert np.median(base_err) > 0.03
    assert np.median(base_err) > 20 * np.median(err)


def test_deskew_sign_and_offset_conventions():
    enc = EncoderTrack(np.array([0.0, 1.0]), np.array([0.0, np.pi / 2]))
    pts = np.array([[1.0, 0.0, 0.0]])
    plain = HeadModel()
    p, theta, ok = deskew_points(pts, np.array([1.0]), enc, plain)
    assert ok.all() and theta[0] == pytest.approx(np.pi / 2)
    assert p[0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)
    inv = HeadModel(invert_rotation=True, angle_offset_rad=np.pi)
    p, _, _ = deskew_points(pts, np.array([1.0]), enc, inv)
    assert p[0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)   # -90 + 180 = +90
    p, _, _ = deskew_points(pts, np.array([0.5]), enc, plain, time_offset=0.5)
    assert p[0] == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)


def test_encoder_unwraps_wrapped_angles():
    t = np.linspace(0, 2, 401)
    wrapped = np.mod(3.0 * t, 2 * np.pi)
    enc = EncoderTrack(t, wrapped)
    assert enc.angle_at(1.9) == pytest.approx(5.7, abs=1e-9)
    assert enc.velocity_at(1.0) == pytest.approx(3.0, rel=1e-6)


def test_pointcloud2_path_matches_packet_path(scan):
    """The live path (velodyne_pointcloud XYZIRT cloud) gives the same result."""
    motion, head, packets, stamps, enc = scan
    lidar = vlp.decode_scan(packets[:76], stamps[:76])   # ~100 ms = one VLP scan
    t = lidar['time']
    first, last = float(t.min()), float(t.max())
    arr = make_struct(x=lidar['xyz'][:, 0].astype(np.float32),
                      y=lidar['xyz'][:, 1].astype(np.float32),
                      z=lidar['xyz'][:, 2].astype(np.float32),
                      intensity=lidar['intensity'].astype(np.float32),
                      ring=lidar['ring'].astype(np.uint16),
                      time=(t - first).astype(np.float32))

    class Field:
        def __init__(self, f):
            self.name, self.offset, self.datatype, self.count = f.name, f.offset, f.datatype, 1

    class Msg:
        pass
    fields, step, data = array_to_cloud_parts(arr)
    msg = Msg()
    msg.fields = [Field(f) for f in fields]
    msg.point_step, msg.data, msg.width, msg.height = step, data, len(arr), 1
    msg.row_step, msg.is_bigendian = step * len(arr), False
    back = cloud_to_array(msg)
    assert np.array_equal(back['ring'], arr['ring'])

    # Driver stamps with the first packet: receipt ~ one scan later -> "relative".
    t_rel = cloud_point_times(back, stamp=first, receipt=last + 0.002)
    assert np.allclose(t_rel, t, atol=1e-6)
    # Driver stamps with the last packet but counts time from the first.
    t_last = cloud_point_times(back, stamp=last, receipt=last + 0.002)
    assert np.allclose(t_last, t, atol=1e-6)
    xyz = np.column_stack([back['x'], back['y'], back['z']]).astype(np.float64)
    p, _, _ = deskew_points(xyz, t_rel, enc, head)
    keep = np.linalg.norm(xyz, axis=1) > 0.5
    assert np.median(syn.surface_distance(p[keep])) < 0.004


def test_sweep_split():
    theta = np.deg2rad(np.linspace(0, 800, 1000))
    masks = sweep_masks(theta, np.arange(1000.0), 360.0)
    assert len(masks) == 3
    assert sum(m.sum() for m in masks) == 1000


def test_rotation_helpers_roundtrip():
    R = rpy_to_matrix(0.3, -0.7, 2.1)
    assert np.allclose(rpy_to_matrix(*matrix_to_rpy(R)), R)
    assert np.allclose(quat_to_matrix(*matrix_to_quat(R)), R)
    T = pose_from_config([1, 2, 3, *matrix_to_quat(R)])
    assert np.allclose(T[:3, :3], R) and np.allclose(T[:3, 3], [1, 2, 3])
    L = look_rotation(90.0, 0.0, 0.0)          # looking along +Y, upright
    assert np.allclose(L[:, 2], [0, 1, 0], atol=1e-12)
    assert np.allclose(L[:, 1], [0, 0, -1], atol=1e-12)   # image down = world down
    assert np.isclose(np.linalg.det(L), 1.0)
