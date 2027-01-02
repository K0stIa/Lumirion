"""Live deskew core fed like the ROS node: velodyne_pointcloud-style clouds
(time relative to the stamp) and encoder JointStates arriving in order."""

import numpy as np
import pytest

from lumirion_vlp16 import velodyne as vlp
from lumirion_vlp16.live import LiveDeskewer
from lumirion_vlp16.pointcloud import make_struct

import synthetic as syn

T0 = 1000.0


@pytest.fixture(scope='module')
def stream():
    motion = syn.HeadMotion(omega=np.deg2rad(90.0), amp=np.deg2rad(3.0))
    head = syn.head_model()
    packets, stamps = syn.generate_vlp16(4.2, motion, head, t0=T0)
    lidar = vlp.decode_scan(packets, stamps)
    enc_t, enc_a = syn.encoder_samples(motion, -0.2, 4.6, t0=T0)
    # Cut into 0.1 s clouds stamped with their last point (driver default).
    clouds = []
    edges = np.arange(T0, lidar['time'].max(), 0.1)
    for a, b in zip(edges[:-1], edges[1:]):
        m = (lidar['time'] >= a) & (lidar['time'] < b)
        stamp = float(lidar['time'][m].max())
        arr = make_struct(x=lidar['xyz'][m, 0].astype(np.float32),
                          y=lidar['xyz'][m, 1].astype(np.float32),
                          z=lidar['xyz'][m, 2].astype(np.float32),
                          intensity=lidar['intensity'][m].astype(np.float32),
                          ring=lidar['ring'][m].astype(np.uint16),
                          time=(lidar['time'][m] - stamp).astype(np.float32))
        clouds.append((arr, stamp))
    return head, clouds, enc_t, enc_a


def test_live_deskew_and_sweeps(stream):
    head, clouds, enc_t, enc_a = stream
    live = LiveDeskewer(head, min_range=0.5, sweep_deg=180.0, stamp_mode='relative')
    ei = 0
    outs, sweeps = [], []
    for arr, stamp in clouds:
        receipt = stamp + 0.003
        # encoder samples that have arrived by the time the cloud arrives
        while ei < len(enc_t) and enc_t[ei] <= receipt + 0.004:
            live.add_encoder(enc_t[ei], enc_a[ei])
            ei += 1
        live.add_cloud(arr, stamp, receipt)
        o, s = live.process(now=receipt)
        outs += o
        sweeps += s
    while ei < len(enc_t):
        live.add_encoder(enc_t[ei], enc_a[ei])
        ei += 1
    o, s = live.process(now=enc_t[-1])
    outs += o
    sweeps += s

    assert live.stats.clouds_out == len(clouds)
    assert live.stats.dropped_no_encoder == 0
    xyz = np.concatenate([c.xyz for c in outs])
    assert np.median(np.abs(syn.surface_distance(xyz))) < 0.005
    # ~380 deg of head travel at ~90 deg/s -> two complete 180 deg sweeps
    assert len(sweeps) == 2
    for sw in sweeps:
        assert abs(abs(sw.end_angle - sw.start_angle) - np.pi) < np.deg2rad(2.0)
        assert len(sw.xyz) > 100000
    assert sweeps[0].end_time <= sweeps[1].start_time


def test_live_sweep_cut_between_clouds(stream):
    """A sweep boundary that falls exactly between two clouds still reports its span."""
    head, clouds, enc_t, enc_a = stream
    live = LiveDeskewer(head, min_range=0.5, sweep_deg=20.0, stamp_mode='relative')
    for t, a in zip(enc_t, enc_a):
        live.add_encoder(t, a)
    for arr, stamp in clouds:
        live.add_cloud(arr, stamp, stamp + 0.003)
    _, sweeps = live.process(now=enc_t[-1])
    assert len(sweeps) > 10
    spans = np.rad2deg([abs(s.end_angle - s.start_angle) for s in sweeps])
    assert np.all(spans > 15.0) and np.all(spans < 20.0)


def test_live_drops_clouds_without_encoder(stream):
    head, clouds, enc_t, enc_a = stream
    live = LiveDeskewer(head, max_wait_s=0.5)
    arr, stamp = clouds[3]
    live.add_cloud(arr, stamp, stamp)
    assert live.process(now=stamp + 0.1) == ([], [])
    assert live.process(now=stamp + 1.0) == ([], [])
    assert live.stats.dropped_no_encoder == 1


def test_live_resets_when_time_jumps_back(stream):
    """Replaying a bag again (sim time restarts) starts over instead of rejecting
    every new encoder sample as older than the buffer."""
    head, clouds, enc_t, enc_a = stream
    live = LiveDeskewer(head, min_range=0.5, sweep_deg=0.0, stamp_mode='relative')
    for _ in range(2):
        for t, a in zip(enc_t[:400], enc_a[:400]):
            live.add_encoder(t, a)
        for arr, stamp in clouds[:5]:
            live.add_cloud(arr, stamp, stamp)
        live.process(now=enc_t[399])
    assert live.stats.clouds_out == 10


def _feed(live, clouds, enc_t, angle_of):
    """Feeds `clouds` with an encoder track whose angle is angle_of(t)."""
    sweeps = []
    for t in enc_t:
        live.add_encoder(t, angle_of(t))
    for arr, stamp in clouds:
        live.add_cloud(arr, stamp, stamp + 0.003)
        sweeps += live.process(now=stamp + 0.003)[1]
    return sweeps


def test_live_memory_is_bounded_while_the_head_stands_still(stream):
    """A parked head never completes a sweep; the open sweep must not grow forever."""
    head, clouds, enc_t, _ = stream
    cap = 200_000
    live = LiveDeskewer(head, min_range=0.5, stamp_mode='relative', max_sweep_points=cap)
    per_cloud = max(len(arr) for arr, _ in clouds)
    sweeps = _feed(live, clouds, enc_t, lambda t: 0.3)
    assert live.stats.clouds_out == len(clouds)
    assert sum(len(arr) for arr, _ in clouds) > 3 * cap
    assert live.open_sweep_points <= cap + per_cloud
    assert sweeps == []
    assert live.stats.idle_points_dropped > cap


def test_live_slow_scan_is_cut_into_sweeps_without_losing_points(stream):
    """A sweep that outgrows the cap while the head turns is published early."""
    head, clouds, enc_t, _ = stream
    cap = 200_000
    live = LiveDeskewer(head, min_range=0.5, stamp_mode='relative', max_sweep_points=cap)
    sweeps = _feed(live, clouds, enc_t, lambda t: np.deg2rad(5.0) * (t - T0))
    assert len(sweeps) >= 3
    assert live.stats.sweeps_cut_short == len(sweeps)
    assert live.stats.idle_points_dropped == 0
    kept = sum(len(s.xyz) for s in sweeps) + live.open_sweep_points
    reference = LiveDeskewer(head, min_range=0.5, stamp_mode='relative', sweep_deg=0.0)
    for t in enc_t:
        reference.add_encoder(t, np.deg2rad(5.0) * (t - T0))
    for arr, stamp in clouds:
        reference.add_cloud(arr, stamp, stamp + 0.003)
    total = sum(len(c.xyz) for c in reference.process(now=enc_t[-1])[0])
    assert kept == total
    for a, b in zip(sweeps[:-1], sweeps[1:]):
        assert a.end_time <= b.start_time


def test_live_first_sweep_after_parking_is_a_full_turn(stream):
    """Points taken while parked must not use up the room of the sweep that follows."""
    head, clouds, enc_t, _ = stream
    t0, t1 = clouds[0][1], clouds[-1][1]
    t_go = 0.5 * (t0 + t1)
    total = sum(len(arr) for arr, _ in clouds)
    cap = int(0.6 * total)  # the turn alone fits, the turn plus the parked half does not
    rate = 2.0 * np.pi / (0.4 * (t1 - t0))
    live = LiveDeskewer(head, min_range=0.5, stamp_mode='relative', max_sweep_points=cap,
                        idle_keep_s=0.05 * (t1 - t0))
    sweeps = _feed(live, clouds, enc_t, lambda t: 0.3 + rate * max(0.0, t - t_go))
    assert len(sweeps) == 1
    assert live.stats.sweeps_cut_short == 0
    assert abs(sweeps[0].end_angle - sweeps[0].start_angle) > np.deg2rad(359.0)
    assert live.stats.idle_points_dropped > 0
