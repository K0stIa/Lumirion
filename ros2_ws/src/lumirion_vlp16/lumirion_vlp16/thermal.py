"""Thermal image handling for a cheap analog (CVBS) 256x192 core.

The core sends false-colour or grey *video*, not temperatures, so everything
here is "relative heat" in 0..1 unless a 2-point calibration maps it to
approximate degrees C.  That mapping is only meaningful if the core's gain and
palette are fixed (AGC off / manual range); see docs/THERMAL_CVBS.md.

Also contains the conversion for radiometric cameras (TOPDON TC001, FLIR
Lepton) so the same colorization path can store real temperatures.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml


# -- palettes -----------------------------------------------------------------
def _ramp(stops: list[tuple[float, tuple[float, float, float]]], n: int = 256) -> np.ndarray:
    pos = np.array([s[0] for s in stops])
    cols = np.array([s[1] for s in stops], dtype=np.float64)
    x = np.linspace(0, 1, n)
    return np.stack([np.interp(x, pos, cols[:, c]) for c in range(3)], axis=1)


# "Ironbow"/"iron" as used by most cheap cores: black-blue-magenta-orange-yellow-white.
# Approximate; extract the real one from the core's palette bar with lut_from_bar().
IRONBOW = _ramp([
    (0.00, (0.00, 0.00, 0.00)),
    (0.15, (0.13, 0.00, 0.45)),
    (0.35, (0.55, 0.00, 0.60)),
    (0.55, (0.86, 0.22, 0.17)),
    (0.75, (0.98, 0.58, 0.00)),
    (0.90, (1.00, 0.88, 0.18)),
    (1.00, (1.00, 1.00, 1.00)),
])
WHITE_HOT = np.repeat(np.linspace(0, 1, 256)[:, None], 3, axis=1)
BLACK_HOT = WHITE_HOT[::-1].copy()
# Viewer colormap for heat (perceptually ordered, approx. matplotlib "inferno").
INFERNO = _ramp([
    (0.00, (0.001, 0.000, 0.014)),
    (0.14, (0.120, 0.047, 0.283)),
    (0.29, (0.341, 0.062, 0.429)),
    (0.43, (0.550, 0.161, 0.506)),
    (0.57, (0.736, 0.216, 0.330)),
    (0.71, (0.904, 0.363, 0.153)),
    (0.86, (0.982, 0.624, 0.035)),
    (1.00, (0.988, 0.998, 0.645)),
])

PALETTES = {'white_hot': WHITE_HOT, 'black_hot': BLACK_HOT, 'ironbow': IRONBOW}


def lut_from_bar(img_rgb: np.ndarray, roi, hot_end: str = 'top', n: int = 256) -> np.ndarray:
    """Build a palette LUT from the colour bar the core draws on screen.

    ``roi = (x, y, w, h)`` around the bar; columns are averaged, rows resampled
    to ``n`` entries ordered cold -> hot.
    """
    x, y, w, h = [int(v) for v in roi]
    bar = img_rgb[y:y + h, x:x + w].astype(np.float64)
    if bar.max() > 1.5:
        bar /= 255.0
    vertical = h >= w
    prof = bar.mean(axis=1) if vertical else bar.mean(axis=0)
    if (vertical and hot_end == 'top') or (not vertical and hot_end == 'left'):
        prof = prof[::-1]
    src = np.linspace(0, 1, len(prof))
    dst = np.linspace(0, 1, n)
    return np.stack([np.interp(dst, src, prof[:, c]) for c in range(3)], axis=1)


def _nearest_lut_table(lut: np.ndarray, bits: int = 5) -> np.ndarray:
    """Quantised-RGB -> LUT index table, so inversion is one gather per pixel."""
    q = 1 << bits
    c = (np.arange(q) + 0.5) / q
    grid = np.stack(np.meshgrid(c, c, c, indexing='ij'), axis=-1).reshape(-1, 3)
    out = np.empty(len(grid), dtype=np.float32)
    for s in range(0, len(grid), 4096):
        d = ((grid[s:s + 4096, None, :] - lut[None, :, :]) ** 2).sum(-1)
        out[s:s + 4096] = np.argmin(d, axis=1) / (len(lut) - 1)
    return out.reshape(q, q, q)


_TABLE_CACHE: dict = {}


def image_to_heat(img: np.ndarray, palette='white_hot') -> np.ndarray:
    """False-colour / grey video frame -> relative heat 0..1 (float32).

    ``palette`` is a name from :data:`PALETTES` or an (n,3) LUT (cold -> hot,
    0..1).  Grey palettes use luminance directly; colour palettes invert by
    nearest LUT colour (noisy on analog video - prefer white_hot on the core).
    """
    im = np.asarray(img)
    scale = 255.0 if im.dtype == np.uint8 else (65535.0 if im.dtype == np.uint16 else 1.0)
    f = im.astype(np.float32) / scale
    name = palette if isinstance(palette, str) else None
    if name in ('white_hot', 'black_hot'):
        grey = f if f.ndim == 2 else (0.299 * f[..., 0] + 0.587 * f[..., 1] + 0.114 * f[..., 2])
        return (grey if name == 'white_hot' else 1.0 - grey).astype(np.float32)
    lut = PALETTES[name] if name else np.asarray(palette, dtype=np.float64)
    if f.ndim == 2:
        f = np.repeat(f[..., None], 3, axis=2)
    key = (name or id(palette))
    if key not in _TABLE_CACHE:
        _TABLE_CACHE[key] = _nearest_lut_table(lut)
    table = _TABLE_CACHE[key]
    q = table.shape[0]
    idx = np.clip((f * q).astype(np.int32), 0, q - 1)
    return table[idx[..., 0], idx[..., 1], idx[..., 2]]


def deinterlace_field(img: np.ndarray, field: int = 0) -> np.ndarray:
    """Keep one field of interlaced CVBS video and line-double it.

    The two fields are 20 ms (PAL) apart; on a rotating head they comb.  Line
    doubling keeps the frame size so the calibrated intrinsics still apply.
    """
    rows = img[field::2]
    out = np.repeat(rows, 2, axis=0)[:img.shape[0]]
    if out.shape[0] < img.shape[0]:
        out = np.concatenate([out, out[-1:]], axis=0)
    return out


def apply_masks(heat: np.ndarray, rects) -> np.ndarray:
    """Blank out on-screen display areas (crosshair, palette bar, battery icon)."""
    out = heat.astype(np.float32, copy=True)
    for x, y, w, h in rects or ():
        out[int(y):int(y + h), int(x):int(x + w)] = np.nan
    return out


def is_frozen(prev: np.ndarray | None, cur: np.ndarray, tol: float = 1.0) -> bool:
    """True when the core repeats a frame (shutter / NUC in progress).

    ``tol`` is the mean absolute difference in the image's own units (grey
    levels for 8-bit video); analog capture noise alone is about 1 level.
    """
    if prev is None or prev.shape != cur.shape:
        return False
    diff = np.abs(prev.astype(np.float32) - cur.astype(np.float32))
    return float(np.mean(diff)) < tol


# -- calibration --------------------------------------------------------------
@dataclass
class TwoPointCalibration:
    """Linear heat -> degrees C from two reference objects of known temperature.

    Valid only for the gain/palette setting it was measured with.  Pick
    references that bracket the scene (e.g. ice water ~0 C and a mug of hot
    water ~50 C, both covered with matte black tape, emissivity ~0.95).
    """
    heat_1: float
    temp_1: float
    heat_2: float
    temp_2: float

    def __post_init__(self):
        if abs(self.heat_2 - self.heat_1) < 1e-6:
            raise ValueError('reference heats are identical - no contrast between references')

    @property
    def gain(self) -> float:
        return (self.temp_2 - self.temp_1) / (self.heat_2 - self.heat_1)

    def to_celsius(self, heat) -> np.ndarray:
        return self.temp_1 + (np.asarray(heat, dtype=np.float64) - self.heat_1) * self.gain

    @classmethod
    def from_rois(cls, heat_img: np.ndarray, roi_1, temp_1: float, roi_2, temp_2: float):
        def mean(roi):
            x, y, w, h = [int(v) for v in roi]
            return float(np.nanmedian(heat_img[y:y + h, x:x + w]))
        return cls(mean(roi_1), float(temp_1), mean(roi_2), float(temp_2))

    @classmethod
    def from_yaml(cls, path) -> 'TwoPointCalibration':
        d = yaml.safe_load(Path(path).read_text())
        d = d.get('two_point', d)
        return cls(float(d['heat_1']), float(d['temp_1']), float(d['heat_2']), float(d['temp_2']))

    def to_yaml(self, path, extra: dict | None = None) -> None:
        d = {'two_point': {'heat_1': self.heat_1, 'temp_1': self.temp_1,
                           'heat_2': self.heat_2, 'temp_2': self.temp_2}}
        if extra:
            d.update(extra)
        Path(path).write_text(yaml.safe_dump(d, sort_keys=False))


# -- AGC ----------------------------------------------------------------------
def _fit_affine(v: np.ndarray, target: np.ndarray, w: np.ndarray, reg: float):
    A = np.array([[np.sum(w * v * v) + reg, np.sum(w * v)],
                  [np.sum(w * v), np.sum(w) + reg]])
    rhs = np.array([np.sum(w * v * target) + reg, np.sum(w * target)])
    return np.linalg.solve(A, rhs)


def agc_compensate(samples: list, n_points: int, ref_frame: int = 0, reg: float = 1e-3,
                   min_overlap: int = 20, lookback: int = 10, refine_iters: int = 10):
    """Per-frame affine correction ``heat' = a_k * heat + b_k`` from overlaps.

    When the core's automatic gain cannot be disabled, the same wall reads
    differently in consecutive frames.  Frames are chained in order: each frame
    is regressed onto the already-corrected values of the best-overlapping frame
    among the previous ``lookback`` ones (a turning head gives consecutive frames
    large overlaps), then a few joint refinement passes pull every frame towards
    the multi-view point means.  The result is expressed relative to
    ``ref_frame`` (its correction is the identity).  ``samples`` is
    ``ColorizeResult.samples`` (per frame: unique point indices, values, weights).

    Returns ``(a, b)`` arrays (length = number of frames).
    """
    nf = len(samples)
    a = np.ones(nf)
    b = np.zeros(nf)
    if nf == 0:
        return a, b
    for k in range(1, nf):
        idx_k, v_k, w_k = samples[k]
        best = None
        for j in range(max(0, k - lookback), k):
            common, ik, ij = np.intersect1d(idx_k, samples[j][0], assume_unique=True,
                                            return_indices=True)
            if len(common) >= min_overlap and (best is None or len(common) > len(best[1])):
                best = (j, ik, ij)
        if best is None:
            continue
        j, ik, ij = best
        target = a[j] * samples[j][1][ij] + b[j]
        try:
            a[k], b[k] = _fit_affine(v_k[ik], target, w_k[ik] * samples[j][2][ij], reg)
        except np.linalg.LinAlgError:
            pass
    counts = np.zeros(n_points, dtype=np.int32)
    for idx, _, _ in samples:
        counts[idx] += 1
    for _ in range(refine_iters):
        num = np.zeros(n_points)
        den = np.zeros(n_points)
        for k, (idx, vals, w) in enumerate(samples):
            num[idx] += w * (a[k] * vals + b[k])
            den[idx] += w
        m = num / np.maximum(den, 1e-12)
        for k, (idx, vals, w) in enumerate(samples):
            shared = counts[idx] >= 2
            if shared.sum() < min_overlap:
                continue
            try:
                a[k], b[k] = _fit_affine(vals[shared], m[idx[shared]], w[shared], reg)
            except np.linalg.LinAlgError:
                pass
    # Express relative to the reference frame: x' = (y - b_ref) / a_ref.
    a_ref, b_ref = a[ref_frame], b[ref_frame]
    return a / a_ref, (b - b_ref) / a_ref


# -- radiometric cameras (stretch goal) ---------------------------------------
def tc001_raw_to_celsius(raw: np.ndarray) -> np.ndarray:
    """TOPDON TC001 lower-half 16-bit image -> C (PyThermalCamera / LeoDJ)."""
    return raw.astype(np.float32) / 64.0 - 273.15


def tc001_split_frame(frame_yuyv: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Split the TC001 256x384 YUYV frame into (preview, raw uint16 thermal).

    Opened with ``CAP_PROP_CONVERT_RGB = 0`` the camera delivers 384 rows x 256
    columns x 2 bytes; the top half is the false-colour preview, the bottom half
    is little-endian 16-bit radiometric data.
    """
    h = frame_yuyv.shape[0] // 2
    preview = frame_yuyv[:h]
    lo = frame_yuyv[h:, :, 0].astype(np.uint16)
    hi = frame_yuyv[h:, :, 1].astype(np.uint16)
    return preview, lo | (hi << 8)


def lepton_raw_to_celsius(raw: np.ndarray) -> np.ndarray:
    """FLIR Lepton 3.5 radiometric Y16 (TLinear, 0.01 K resolution) -> C."""
    return raw.astype(np.float32) / 100.0 - 273.15


# -- viewer colormaps ---------------------------------------------------------
def heat_colormap(values: np.ndarray, vmin: float | None = None, vmax: float | None = None,
                  lut: np.ndarray = INFERNO, missing=(0.35, 0.35, 0.35)) -> np.ndarray:
    """Scalar heat/temperature -> (N,3) float colours; NaN -> grey."""
    v = np.asarray(values, dtype=np.float64)
    ok = np.isfinite(v)
    out = np.tile(np.asarray(missing, dtype=np.float64), (len(v), 1))
    if not ok.any():
        return out
    lo = np.nanpercentile(v[ok], 2) if vmin is None else vmin
    hi = np.nanpercentile(v[ok], 98) if vmax is None else vmax
    x = np.clip((v[ok] - lo) / max(hi - lo, 1e-9), 0, 1)
    pos = x * (len(lut) - 1)
    i = np.clip(np.floor(pos).astype(int), 0, len(lut) - 2)
    f = (pos - i)[:, None]
    out[ok] = (1 - f) * lut[i] + f * lut[i + 1]
    return out
