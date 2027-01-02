"""Per-point display colours for a scan PLY (used by tools/view_scan.py)."""

from __future__ import annotations

import numpy as np

from .thermal import INFERNO, IRONBOW, heat_colormap

MODES = ('rgb', 'thermal', 'intensity')
UNSEEN = (0.25, 0.25, 0.3)


def has_thermal(fields: dict) -> bool:
    return 'thermal' in fields and bool(np.isfinite(fields['thermal']).any())


def display_colors(fields: dict, mode: str, vmin: float | None = None,
                   vmax: float | None = None, palette: str = 'inferno') -> np.ndarray:
    """(N,3) float colours in 0..1.

    * ``rgb``: camera grey (mono IMX296, red=green=blue) or colour; points no
      frame saw are dark blue-grey.
    * ``thermal``: temperature (deg C) if calibrated, else relative heat, through
      a colormap with 2-98 % auto range unless ``vmin``/``vmax`` are given.
    * ``intensity``: VLP-16 reflectivity as grey.
    """
    n = len(fields['x'])
    if mode == 'rgb':
        if 'red' not in fields:
            return display_colors(fields, 'intensity')
        rgb = np.stack([fields['red'], fields['green'], fields['blue']], 1) / 255.0
        if 'rgb_hits' in fields:
            rgb[np.asarray(fields['rgb_hits']) == 0] = UNSEEN
        return rgb.astype(np.float64)
    if mode == 'thermal':
        lut = IRONBOW if palette == 'ironbow' else INFERNO
        temp = fields.get('temperature')
        vals = temp if temp is not None and np.isfinite(temp).any() else fields.get('thermal')
        if vals is None:
            return np.tile(UNSEEN, (n, 1))
        return heat_colormap(vals, vmin, vmax, lut=lut, missing=UNSEEN)
    if mode == 'intensity':
        if 'intensity' not in fields:
            return np.full((n, 3), 0.7)
        i = np.asarray(fields['intensity'], dtype=np.float64)
        hi = max(np.percentile(i, 99), 1e-6)
        g = np.clip(i / hi, 0, 1)
        return np.repeat(g[:, None], 3, axis=1)
    raise ValueError(f'mode must be one of {MODES}')


def thermal_label(fields: dict) -> str:
    temp = fields.get('temperature')
    if temp is not None and np.isfinite(temp).any():
        lo, hi = np.nanpercentile(temp, [2, 98])
        return f'temperature {lo:.1f}..{hi:.1f} C'
    return 'relative heat (uncalibrated)'
