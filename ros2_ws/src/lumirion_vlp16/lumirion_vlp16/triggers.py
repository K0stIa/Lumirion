"""Pair hardware-triggered camera frames with the Teensy's trigger records.

The Teensy pulses the IMX296's XTR input at chosen head angles and reports
``(time, head angle)`` for every pulse.  The camera driver stamps frames on its
own terms (libcamera SensorTimestamp, possibly re-based by camera_ros), so the
two series differ by an unknown, roughly constant offset plus a little jitter,
and either side can miss entries (dropped frames, triggers sent before the
stream started).

``estimate_offset`` finds the offset by voting over all pairwise differences;
because triggers are close to periodic, offsets one period away also score
well, so ties are broken towards ``prior`` (0 when both are on the ROS clock).
``match`` then pairs one-to-one within ``tol``.
"""

from __future__ import annotations

import numpy as np


def estimate_offset(frame_times, trigger_times, tol: float = 0.004, prior: float = 0.0,
                    max_abs: float = 0.5, tie_ratio: float = 0.9,
                    max_n: int = 600) -> float | None:
    """Offset ``d`` such that ``frame_time ~= trigger_time + d``."""
    f = np.sort(np.asarray(frame_times, dtype=np.float64))[:max_n]
    t = np.sort(np.asarray(trigger_times, dtype=np.float64))
    if len(f):
        t = t[(t >= f[0] - prior - max_abs) & (t <= f[-1] - prior + max_abs)]
    if len(f) == 0 or len(t) == 0:
        return None
    diffs = (f[:, None] - t[None, :]).ravel()
    diffs = diffs[np.abs(diffs - prior) <= max_abs]
    if len(diffs) == 0:
        return None
    diffs.sort()
    # Votes for each candidate = number of differences within +-tol of it.
    hi = np.searchsorted(diffs, diffs + tol, side='right')
    lo = np.searchsorted(diffs, diffs - tol, side='left')
    votes = hi - lo
    best = votes.max()
    good = np.nonzero(votes >= tie_ratio * best)[0]
    pick = good[np.argmin(np.abs(diffs[good] - prior))]
    window = diffs[lo[pick]:hi[pick]]
    return float(np.median(window))


def match(frame_times, trigger_times, offset: float, tol: float = 0.004):
    """One-to-one nearest pairing. Returns list of (frame_idx, trigger_idx)."""
    f = np.asarray(frame_times, dtype=np.float64)
    t = np.asarray(trigger_times, dtype=np.float64) + offset
    if len(f) == 0 or len(t) == 0:
        return []
    order_t = np.argsort(t)
    ts = t[order_t]
    pos = np.searchsorted(ts, f)
    cand = []
    for fi, p in enumerate(pos):
        for j in (p - 1, p):
            if 0 <= j < len(ts):
                d = abs(ts[j] - f[fi])
                if d <= tol:
                    cand.append((d, fi, int(order_t[j])))
    cand.sort()
    used_f, used_t, pairs = set(), set(), []
    for _, fi, ti in cand:
        if fi in used_f or ti in used_t:
            continue
        used_f.add(fi)
        used_t.add(ti)
        pairs.append((fi, ti))
    pairs.sort()
    return pairs


def trigger_spacing_for_coverage(fov_deg: float, overlap: float = 0.3) -> float:
    """Largest head-angle step between triggers that still overlaps by ``overlap``."""
    return fov_deg * (1.0 - overlap)


def horizontal_fov_deg(sensor_width_mm: float, focal_mm: float) -> float:
    return float(np.rad2deg(2 * np.arctan(sensor_width_mm / (2 * focal_mm))))
