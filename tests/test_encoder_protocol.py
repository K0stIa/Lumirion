"""Teensy serial protocol, clock sync and trigger -> frame matching."""

import math

import numpy as np
import pytest

from encoder_bridge.clock_sync import ClockSync
from encoder_bridge.teensy_protocol import (
    EncoderSample, TriggerSample, is_stop, make_frame, parse_line, trigger_rate_rad_s,
    valid_command)
from lumirion_vlp16 import triggers


def test_parse_frames():
    enc, err = parse_line(make_frame('E,12345678901234,12.5000,2.000'))
    assert err is None and isinstance(enc, EncoderSample)
    assert enc.t_device_s == pytest.approx(12345678.901234)
    assert enc.angle_deg == 12.5 and enc.rpm == 2.0 and not enc.legacy

    trig, err = parse_line(make_frame('T,7,5000000,2000,30.0000,30.0120,0'))
    assert isinstance(trig, TriggerSample)
    assert trig.seq == 7 and trig.kind == 'crossing'
    assert trig.t_mid_device_s == pytest.approx(5.001)
    assert math.degrees(trigger_rate_rad_s(trig)) == pytest.approx(12.0)

    legacy, err = parse_line('$1142165,-64687.33,0.02*' + '%02X' % _cs('1142165,-64687.33,0.02'))
    assert legacy.legacy and legacy.t_device_s == pytest.approx(1142.165)

    assert parse_line('$E,1,2,3*00')[1].startswith('checksum_mismatch')
    assert parse_line('# STOPPED')[1] == 'invalid_format'
    assert parse_line(make_frame('E,1,2'))[1].startswith('wrong_field_count')
    assert parse_line(make_frame('E,x,2,3'))[1] == 'parse_error'


def _cs(payload):
    c = 0
    for b in payload.encode():
        c ^= b
    return c


def test_valid_commands():
    for ok in ['x', 'r', 'm', 's', '+', '-', 'v2.5', 'v-3', 't30', 't30,15', 't 22.5, -7.5',
               'i10', 'i10,1500', 'e2000', 'k500', 'p1', 'f', 'z', 'h200', '?', 'w', 'w0', 'w3000']:
        assert valid_command(ok), ok
    for bad in ['', 'q', 'x1', 'v', 't', 'i-10', 'rm -rf', 'v2.5;x']:
        assert not valid_command(bad), bad


def test_stop_commands_are_recognised():
    for stop in ['x', ' x ', 'v0', 'v 0', 'v0.0', 'v-0']:
        assert is_stop(stop), stop
    for go in ['r', 'v2', 'v0.5', 'i10', 'w', 't0']:
        assert not is_stop(go), go


def test_clock_sync_drift_and_latency():
    rng = np.random.default_rng(1)
    offset0, drift = 1.7e9, 40e-6  # 40 ppm fast host clock relative to the Teensy
    sync = ClockSync(window_s=30.0)
    errs = []
    for k in range(120 * 200):
        dev = 10.0 + k / 200.0
        true_host = dev + offset0 + drift * dev
        latency = 0.0004 + rng.exponential(0.002)  # USB/scheduler jitter, never negative
        if rng.random() < 0.01:
            latency += 0.05  # occasional executor stall
        sync.add(dev, true_host + latency)
        if dev > 20.0:
            errs.append(sync.to_host(dev) - true_host)
    errs = np.abs(np.array(errs))
    assert np.median(errs) < 0.0008
    assert errs.max() < 0.003


def test_clock_sync_first_samples():
    sync = ClockSync()
    assert not sync.ready
    sync.add(1.0, 101.01)
    sync.add(1.005, 101.006)
    assert sync.to_host(1.005) == pytest.approx(101.006)


def test_trigger_frames_match_camera_stamps():
    """Camera frames (stamped late, some dropped) pair one-to-one with Teensy triggers."""
    rng = np.random.default_rng(3)
    trig_t = 100.0 + np.cumsum(rng.uniform(0.18, 0.32, 80))  # irregular: angle-driven
    keep = rng.random(len(trig_t)) > 0.1
    latency = 0.031
    frame_t = trig_t[keep] + latency + rng.normal(0, 0.0005, keep.sum())
    off = triggers.estimate_offset(frame_t, trig_t, tol=0.004)
    assert off == pytest.approx(latency, abs=0.002)
    pairs = triggers.match(frame_t, trig_t, off, tol=0.004)
    assert len(pairs) == keep.sum()
    assert all(np.nonzero(keep)[0][fi] == ti for fi, ti in pairs)
