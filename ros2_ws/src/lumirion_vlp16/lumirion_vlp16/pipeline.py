"""Offline scan assembly: deskew -> sweep -> camera frames -> colorize -> PLY fields.

Format-agnostic: :mod:`.bag` fills a :class:`ScanData` from an MCAP rosbag, the
tests fill it from a synthetic scene.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .colorize import CameraFrame, ViewIndex, colorize, to_uint8_rgb, view_inconsistency
from .config import CameraSetup
from .deskew import HeadModel, deskew_points
from .encoder import EncoderTrack
from .pointcloud import range_mask, voxel_downsample_indices
from .thermal import (PALETTES, TwoPointCalibration, agc_compensate, apply_masks,
                      deinterlace_field, image_to_heat, is_frozen)
from .triggers import estimate_offset, match


@dataclass
class TriggerRecords:
    """Teensy trigger log: mid-exposure host time, encoder angle (rad) there."""
    times: np.ndarray
    angles: np.ndarray
    exposure_s: np.ndarray | None = None

    @classmethod
    def empty(cls) -> 'TriggerRecords':
        return cls(np.zeros(0), np.zeros(0), np.zeros(0))


@dataclass
class ScanData:
    encoder: EncoderTrack
    lidar: dict                                   # xyz (lidar frame), time, intensity, ring
    triggers: TriggerRecords = field(default_factory=TriggerRecords.empty)
    images: dict = field(default_factory=dict)    # camera name -> list[(stamp, ndarray)]


# -- lidar --------------------------------------------------------------------
def deskew_scan(lidar: dict, encoder: EncoderTrack, head: HeadModel, time_offset: float = 0.0,
                min_range: float = 0.0, max_range: float = np.inf) -> dict:
    xyz = np.asarray(lidar['xyz'], dtype=np.float64)
    keep = range_mask(xyz, min_range, max_range)
    t = np.asarray(lidar['time'], dtype=np.float64)
    keep &= encoder.covers(t + time_offset)
    pts, theta, _ = deskew_points(xyz[keep], t[keep], encoder, head, time_offset)
    out = {'xyz': pts, 'theta': theta, 'time': t[keep]}
    for k in ('intensity', 'ring'):
        if k in lidar:
            out[k] = np.asarray(lidar[k])[keep]
    return out


def sweep_masks(theta: np.ndarray, time: np.ndarray, sweep_deg: float) -> list[np.ndarray]:
    """Split points into consecutive sweeps of ``sweep_deg`` head rotation,
    counted from the head angle at the earliest point (head turning one way)."""
    if len(theta) == 0:
        return []
    if sweep_deg <= 0:
        return [np.ones(len(theta), dtype=bool)]
    progress = np.abs(theta - theta[np.argmin(time)])
    idx = np.floor(progress / np.deg2rad(sweep_deg)).astype(np.int64)
    return [idx == k for k in np.unique(idx)]


def select_points(scan: dict, mask: np.ndarray | None = None, voxel: float = 0.0) -> dict:
    m = np.ones(len(scan['xyz']), dtype=bool) if mask is None else mask
    sub = {k: v[m] for k, v in scan.items()}
    if voxel > 0:
        keep = voxel_downsample_indices(sub['xyz'], voxel)
        sub = {k: v[keep] for k, v in sub.items()}
    return sub


# -- camera frames ------------------------------------------------------------
def image_to_unit(img: np.ndarray, kind: str) -> np.ndarray:
    """Camera image -> float in 0..1; grey HxW for mono, HxWx3 for rgb."""
    a = np.asarray(img)
    scale = 255.0 if a.dtype == np.uint8 else (65535.0 if a.dtype == np.uint16 else 1.0)
    f = a.astype(np.float32) / scale
    if kind == 'rgb':
        return f if f.ndim == 3 else np.repeat(f[..., None], 3, axis=2)
    if f.ndim == 3:
        f = 0.299 * f[..., 0] + 0.587 * f[..., 1] + 0.114 * f[..., 2]
    return f


def build_triggered_frames(setup: CameraSetup, images: list, triggers: TriggerRecords,
                           encoder: EncoderTrack, head: HeadModel, allow_unmatched: bool = False):
    """Mono/RGB frames placed at the exact head angle of their trigger pulse."""
    stats = {'frames': len(images), 'matched': 0, 'offset_s': None}
    if not images:
        return [], stats
    stamps = np.array([s for s, _ in images])
    pairs = []
    if len(triggers.times):
        off = estimate_offset(stamps, triggers.times, tol=setup.match_tol_s)
        if off is not None:
            stats['offset_s'] = off
            pairs = match(stamps, triggers.times, off, setup.match_tol_s)
    by_frame = dict(pairs)
    stats['matched'] = len(pairs)
    frames = []
    for fi, (stamp, img) in enumerate(images):
        if fi % setup.stride:
            continue
        if fi in by_frame:
            ti = by_frame[fi]
            t = float(triggers.times[ti])
            theta = float(head.head_angle(triggers.angles[ti]))
            meta = {'trigger': ti}
        elif allow_unmatched or not setup.triggered:
            t = stamp + setup.time_offset_s
            if not encoder.covers(t):
                continue
            theta = float(head.head_angle(encoder.angle_at(t)))
            meta = {'trigger': None}
        else:
            continue
        if abs(np.rad2deg(encoder.velocity_at(t))) > setup.max_head_speed_deg_s:
            continue
        frames.append(CameraFrame(t, image_to_unit(img, setup.kind), setup.model,
                                  setup.T_head_cam, theta, meta=meta))
    return frames, stats


def thermal_palette(setup: CameraSetup):
    pal = setup.extra.get('palette', 'white_hot')
    if isinstance(pal, str) and pal not in PALETTES and pal.endswith('.npy'):
        return np.load(pal)
    return pal


class ThermalPreprocessor:
    """Streaming video frame -> heat image (deinterlace, palette inversion, OSD
    masks, resize). ``__call__`` returns None for frozen (NUC) frames, so it can
    run while a bag is read without keeping full-size video in memory."""

    def __init__(self, setup: CameraSetup):
        self.deint = str(setup.extra.get('deinterlace', 'none'))
        self.masks = setup.extra.get('masks') or []
        self.resize = setup.extra.get('resize')
        self.drop_frozen = bool(setup.extra.get('drop_frozen', True))
        self.palette = thermal_palette(setup)
        self.model = (setup.model.scaled(int(self.resize[0]), int(self.resize[1]))
                      if self.resize else setup.model)
        self._prev = None

    def __call__(self, img: np.ndarray) -> np.ndarray | None:
        frozen = self.drop_frozen and is_frozen(self._prev, img)
        self._prev = img
        if frozen:
            return None
        im = img
        if self.deint.startswith('field'):
            im = deinterlace_field(im, int(self.deint[-1]))
        heat = apply_masks(image_to_heat(im, self.palette), self.masks)
        if self.resize:
            heat = resize_nearest_nan(heat, int(self.resize[0]), int(self.resize[1]))
        return heat


def preprocess_thermal(setup: CameraSetup, images: list):
    """(stamp, video frame) list -> ((stamp, heat image) list, camera model at the
    working resolution). Drops frozen (NUC) frames."""
    pre = ThermalPreprocessor(setup)
    out = []
    for stamp, img in images:
        heat = pre(img)
        if heat is not None:
            out.append((stamp, heat))
    return out, pre.model


def resize_nearest_nan(img: np.ndarray, width: int, height: int) -> np.ndarray:
    """Area-average resize that keeps NaN-masked regions masked."""
    h, w = img.shape
    ys = (np.arange(height + 1) * h / height).astype(int)
    xs = (np.arange(width + 1) * w / width).astype(int)
    ok = np.isfinite(img)
    filled = np.where(ok, img, 0.0)
    cs = np.pad(filled.cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    cn = np.pad(ok.astype(np.float64).cumsum(0).cumsum(1), ((1, 0), (1, 0)))

    def box(c):
        return c[ys[1:, None], xs[None, 1:]] - c[ys[:-1, None], xs[None, 1:]] - \
            c[ys[1:, None], xs[None, :-1]] + c[ys[:-1, None], xs[None, :-1]]
    s = box(cs)
    n = box(cn)
    with np.errstate(invalid='ignore', divide='ignore'):
        out = s / n
    out[n < 0.5 * (h / height) * (w / width)] = np.nan
    return out.astype(np.float32)


def build_thermal_frames(setup: CameraSetup, heat_images: list, model, encoder: EncoderTrack,
                         head: HeadModel, time_offset: float | None = None):
    off = setup.time_offset_s if time_offset is None else time_offset
    frames = []
    for i, (stamp, heat) in enumerate(heat_images):
        if i % setup.stride:
            continue
        t = stamp + off
        if not encoder.covers(t):
            continue
        if abs(np.rad2deg(encoder.velocity_at(t))) > setup.max_head_speed_deg_s:
            continue
        frames.append(CameraFrame(t, heat, model, setup.T_head_cam,
                                  float(head.head_angle(encoder.angle_at(t)))))
    return frames


def estimate_thermal_offset(points: np.ndarray, setup: CameraSetup, heat_images: list, model,
                            encoder: EncoderTrack, head: HeadModel,
                            offsets=np.arange(-0.2, 0.2001, 0.01), max_points: int = 200_000):
    """Grid-search the thermal time offset that makes frames agree best."""
    pts = points
    if len(pts) > max_points:
        pts = pts[np.random.default_rng(0).choice(len(pts), max_points, replace=False)]
    index = ViewIndex(pts)
    scores = []
    for off in offsets:
        frames = build_thermal_frames(setup, heat_images, model, encoder, head, float(off))
        res = colorize(pts, frames, head, setup.zbuffer, keep_samples=True, index=index)
        scores.append(view_inconsistency(res, len(pts)))
    scores = np.asarray(scores)
    return float(offsets[int(np.argmin(scores))]), np.asarray(offsets), scores


# -- colorize + output --------------------------------------------------------
def colorize_scan(points: dict, head: HeadModel, mono: tuple | None = None,
                  thermal: tuple | None = None, thermal_calib: TwoPointCalibration | None = None,
                  agc: bool = False) -> dict:
    """PLY field dict for a deskewed (sub)scan.

    ``mono`` / ``thermal`` are ``(setup, frames)``.  Mono intensity goes into
    red=green=blue; an RGB camera fills them with colour.  ``thermal`` holds
    relative heat (0..1, AGC-harmonised if requested) and ``temperature``
    holds degrees C when a 2-point calibration is given (NaN otherwise).
    """
    xyz = points['xyz']
    n = len(xyz)
    fields = {
        'x': xyz[:, 0].astype(np.float32),
        'y': xyz[:, 1].astype(np.float32),
        'z': xyz[:, 2].astype(np.float32),
    }
    if 'intensity' in points:
        fields['intensity'] = np.asarray(points['intensity']).astype(np.float32)
    if 'ring' in points:
        fields['ring'] = np.asarray(points['ring']).astype(np.uint16)
    index = ViewIndex(xyz)
    rgb = np.full((n, 3), 128, dtype=np.uint8)
    rgb_hits = np.zeros(n, dtype=np.uint16)
    if mono and mono[1]:
        setup, frames = mono
        res = colorize(xyz, frames, head, setup.zbuffer, index=index)
        rgb = to_uint8_rgb(res.values)
        rgb_hits = np.minimum(res.hits, 65535).astype(np.uint16)
    fields['red'], fields['green'], fields['blue'] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    fields['rgb_hits'] = rgb_hits
    heat = np.full(n, np.nan, dtype=np.float32)
    th_hits = np.zeros(n, dtype=np.uint16)
    if thermal and thermal[1]:
        setup, frames = thermal
        transform = None
        if agc:
            probe = colorize(xyz, frames, head, setup.zbuffer, keep_samples=True, index=index)
            a, b = agc_compensate(probe.samples, n)

            def agc_transform(fi, vals, a=a, b=b):
                return vals * a[fi] + b[fi]
            transform = agc_transform
        res = colorize(xyz, frames, head, setup.zbuffer, value_transform=transform,
                       index=index)
        heat = res.values[:, 0].astype(np.float32)
        th_hits = np.minimum(res.hits, 65535).astype(np.uint16)
    fields['thermal'] = heat
    fields['temperature'] = (thermal_calib.to_celsius(heat).astype(np.float32)
                             if thermal_calib else np.full(n, np.nan, dtype=np.float32))
    fields['thermal_hits'] = th_hits
    return fields
