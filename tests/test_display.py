"""Viewer colour modes and the headless export of tools/view_scan.py."""

import numpy as np

from lumirion_vlp16.display import display_colors, has_thermal, thermal_label
from lumirion_vlp16.ply import read_ply, write_ply

import view_scan


def fields(n=200, temperature=True):
    rng = np.random.default_rng(0)
    heat = rng.random(n).astype(np.float32)
    heat[:20] = np.nan
    f = {
        'x': rng.random(n).astype(np.float32), 'y': rng.random(n).astype(np.float32),
        'z': rng.random(n).astype(np.float32),
        'intensity': (rng.random(n) * 100).astype(np.float32),
        'red': np.full(n, 100, np.uint8), 'green': np.full(n, 100, np.uint8),
        'blue': np.full(n, 100, np.uint8), 'rgb_hits': np.ones(n, np.uint16),
        'thermal': heat,
        'temperature': (20 + 30 * heat) if temperature else np.full(n, np.nan, np.float32),
    }
    f['rgb_hits'][5] = 0
    return f


def test_modes():
    f = fields()
    rgb = display_colors(f, 'rgb')
    assert np.allclose(rgb[0], 100 / 255) and not np.allclose(rgb[5], 100 / 255)
    th = display_colors(f, 'thermal')
    assert th.shape == (200, 3) and np.allclose(th[0], th[1])          # NaN -> unseen colour
    hot, cold = np.nanargmax(f['thermal']), np.nanargmin(f['thermal'])
    assert th[hot].sum() > th[cold].sum()
    assert np.allclose(display_colors(f, 'intensity')[:, 0], display_colors(f, 'intensity')[:, 2])
    assert has_thermal(f) and 'C' in thermal_label(f)
    assert 'uncalibrated' in thermal_label(fields(temperature=False))


def test_export(tmp_path):
    f = fields()
    write_ply(tmp_path / 'scan.ply', f)
    view_scan.main([str(tmp_path / 'scan.ply'), '--export', str(tmp_path / 'out')])
    a = read_ply(tmp_path / 'out_rgb.ply')
    b = read_ply(tmp_path / 'out_thermal.ply')
    assert len(a['x']) == len(b['x']) == 200
    assert a['red'][0] == 100 and b['red'].dtype == np.uint8
