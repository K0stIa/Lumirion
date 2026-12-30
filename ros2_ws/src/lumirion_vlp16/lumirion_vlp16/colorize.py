"""Project deskewed points into camera frames and accumulate colour / heat.

Every camera rides on the rotating head, so a frame's pose in the base frame is::

    T_base_cam = Rz(theta_frame) @ T_head_cam

``theta_frame`` comes from the Teensy trigger record (mono camera: exact head
angle at mid-exposure) or from the encoder interpolated at the frame stamp plus
a calibrated time offset (thermal camera, which free-runs).

Occlusion uses a coarse z-buffer: the image is divided into ``bin_px`` square
bins, the nearest projected depth per bin is the visible surface, and a point
only takes the colour if it is within ``abs_tol + rel_tol * depth`` of it.
Bins should be about as large as the lidar point spacing in pixels, otherwise
background points show through the gaps between foreground points.

Adapted from the handheld Livox colorize_thermal.py (pose-nearest pairing,
z-buffer, RGB + temperature accumulation) for the rotating-head geometry.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .camera_model import CameraModel
from .deskew import HeadModel
from .geometry import invert_T, transform_points


@dataclass
class CameraFrame:
    time: float
    image: np.ndarray            # HxW scalar (grey / heat) or HxWx3 colour, float
    camera: CameraModel
    T_head_cam: np.ndarray
    head_angle: float            # head-model angle (rad) at mid-exposure
    weight: float = 1.0
    meta: dict = field(default_factory=dict)

    def T_base_cam(self, head: HeadModel) -> np.ndarray:
        return head.T_base_head(self.head_angle) @ self.T_head_cam


@dataclass
class ZBufferParams:
    bin_px: float = 6.0
    rel_tol: float = 0.02
    abs_tol: float = 0.05
    dilate: int = 0
    enabled: bool = True


def zbuffer_visible(u, v, z, valid, width: int, height: int, p: ZBufferParams) -> np.ndarray:
    if not p.enabled:
        return valid.copy()
    b = max(float(p.bin_px), 1.0)
    bw = int(np.ceil(width / b))
    bh = int(np.ceil(height / b))
    ui = np.clip(np.floor((u + 0.5) / b).astype(np.int64), 0, bw - 1)
    vi = np.clip(np.floor((v + 0.5) / b).astype(np.int64), 0, bh - 1)
    key = vi * bw + ui
    nearest = np.full(bw * bh, np.inf)
    np.minimum.at(nearest, key[valid], z[valid])
    if p.dilate > 0:
        grid = nearest.reshape(bh, bw)
        d = int(p.dilate)
        padded = np.pad(grid, d, constant_values=np.inf)
        out = grid.copy()
        for dy in range(-d, d + 1):
            for dx in range(-d, d + 1):
                out = np.minimum(out, padded[d + dy:d + dy + bh, d + dx:d + dx + bw])
        nearest = out.ravel()
    zmin = nearest[key]
    return valid & (z <= zmin * (1.0 + p.rel_tol) + p.abs_tol)


def sample_bilinear(img: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    h, w = img.shape[:2]
    x = np.clip(u, 0, w - 1)
    y = np.clip(v, 0, h - 1)
    x0 = np.floor(x).astype(np.int64)
    y0 = np.floor(y).astype(np.int64)
    x1 = np.minimum(x0 + 1, w - 1)
    y1 = np.minimum(y0 + 1, h - 1)
    fx = x - x0
    fy = y - y0
    im = img.astype(np.float64)
    if im.ndim == 3:
        fx = fx[:, None]
        fy = fy[:, None]
    top = im[y0, x0] * (1 - fx) + im[y0, x1] * fx
    bot = im[y1, x0] * (1 - fx) + im[y1, x1] * fx
    return top * (1 - fy) + bot * fy


def center_weight(u, v, cam: CameraModel, floor: float = 0.05) -> np.ndarray:
    """Down-weight the image periphery (distortion residuals, vignetting)."""
    cx, cy = cam.K[0, 2], cam.K[1, 2]
    rmax = np.hypot(max(cx, cam.width - cx), max(cy, cam.height - cy))
    r = np.hypot(u - cx, v - cy) / rmax
    return np.clip(1.0 - 0.8 * r * r, floor, 1.0)


@dataclass
class ColorizeResult:
    values: np.ndarray        # (N,C) weighted mean, NaN where never seen
    hits: np.ndarray          # (N,) number of frames that saw the point
    weight: np.ndarray        # (N,) accumulated weight
    samples: list | None = None   # per frame: (point_idx, value, weight)


class ViewIndex:
    """Points sorted by azimuth/elevation around the head axis, so each frame
    only projects the points inside its viewing cone."""

    NEAR_M = 1.0
    MARGIN = np.deg2rad(10.0)   # covers the camera's offset from the axis beyond NEAR_M

    def __init__(self, points_base: np.ndarray):
        p = np.asarray(points_base, dtype=np.float64)
        rho = np.hypot(p[:, 0], p[:, 1])
        self.az = np.arctan2(p[:, 1], p[:, 0])
        self.el = np.arctan2(p[:, 2], rho)
        self.order = np.argsort(self.az)
        self.az_sorted = self.az[self.order]
        self.is_near = np.linalg.norm(p, axis=1) < self.NEAR_M
        self.near = np.nonzero(self.is_near)[0]
        self.n = len(p)

    def candidates(self, T_base_cam: np.ndarray, half_angle: float) -> np.ndarray:
        axis = T_base_cam[:3, 2]
        e_c = np.arcsin(np.clip(axis[2], -1, 1))
        h = half_angle + self.MARGIN
        if abs(e_c) + h >= np.deg2rad(85.0):
            return np.arange(self.n)
        half_az = min(np.pi, h / np.cos(abs(e_c) + h))
        a_c = np.arctan2(axis[1], axis[0])
        if half_az >= np.pi:
            idx = np.arange(self.n)
        else:
            lo, hi = a_c - half_az, a_c + half_az
            parts = []
            for a0, a1 in ((lo, hi), (lo + 2 * np.pi, hi + 2 * np.pi),
                           (lo - 2 * np.pi, hi - 2 * np.pi)):
                i0 = np.searchsorted(self.az_sorted, a0)
                i1 = np.searchsorted(self.az_sorted, a1)
                if i1 > i0:
                    parts.append(self.order[i0:i1])
            idx = np.concatenate(parts) if parts else np.zeros(0, np.int64)
        idx = idx[(np.abs(self.el[idx] - e_c) <= h) & ~self.is_near[idx]]
        return np.concatenate([idx, self.near])


def camera_half_angle(cam: CameraModel) -> float:
    return float(min(np.arctan(cam._r_max), np.deg2rad(85.0)))


def project_frame(points_base: np.ndarray, frame: CameraFrame, head: HeadModel,
                  zb: ZBufferParams, index: ViewIndex | None = None):
    """Visible point indices and their pixel coordinates in one frame."""
    T_base_cam = frame.T_base_cam(head)
    cand = (index.candidates(T_base_cam, camera_half_angle(frame.camera))
            if index is not None else np.arange(len(points_base)))
    pts_cam = transform_points(invert_T(T_base_cam), points_base[cand])
    u, v, z, valid = frame.camera.project(pts_cam)
    vis = zbuffer_visible(u, v, z, valid, frame.camera.width, frame.camera.height, zb)
    return cand[vis], u[vis], v[vis]


def colorize(points_base: np.ndarray, frames: list[CameraFrame], head: HeadModel,
             zb: ZBufferParams | None = None, keep_samples: bool = False,
             value_transform=None, index: ViewIndex | None = None) -> ColorizeResult:
    """Weighted multi-view average of image values at each point.

    ``value_transform(frame_index, values)`` lets callers correct per-frame
    gain/offset (thermal AGC) before accumulation.
    """
    zb = zb or ZBufferParams()
    pts = np.asarray(points_base, dtype=np.float64)
    n = len(pts)
    if not frames:
        return ColorizeResult(np.full((n, 1), np.nan), np.zeros(n, np.int32), np.zeros(n))
    index = index or ViewIndex(pts)
    chans = 3 if frames[0].image.ndim == 3 else 1
    acc = np.zeros((n, chans))
    wsum = np.zeros(n)
    hits = np.zeros(n, dtype=np.int32)
    samples = [] if keep_samples else None
    for fi, fr in enumerate(frames):
        idx, u, v = project_frame(pts, fr, head, zb, index)
        vals = sample_bilinear(fr.image, u, v)
        if vals.ndim == 1:
            vals = vals[:, None]
        if value_transform is not None:
            vals = value_transform(fi, vals)
        finite = np.all(np.isfinite(vals), axis=1)
        idx, vals, u, v = idx[finite], vals[finite], u[finite], v[finite]
        w = center_weight(u, v, fr.camera) * fr.weight
        acc[idx] += vals * w[:, None]
        wsum[idx] += w
        hits[idx] += 1
        if keep_samples:
            samples.append((idx, vals[:, 0].copy(), w))
    with np.errstate(invalid='ignore', divide='ignore'):
        mean = acc / wsum[:, None]
    mean[wsum <= 0] = np.nan
    return ColorizeResult(mean, hits, wsum, samples)


def view_inconsistency(result: ColorizeResult, n_points: int, min_views: int = 2) -> float:
    """Mean weighted per-point variance across views (lower = better aligned).

    Used to estimate the thermal camera time offset: with the wrong offset the
    frames are placed at the wrong head angle and the same point gets
    different values from different frames.
    """
    if not result.samples:
        return float('inf')
    s1 = np.zeros(n_points)
    s2 = np.zeros(n_points)
    ws = np.zeros(n_points)
    cnt = np.zeros(n_points, dtype=np.int32)
    for idx, vals, w in result.samples:
        s1[idx] += w * vals
        s2[idx] += w * vals * vals
        ws[idx] += w
        cnt[idx] += 1
    m = cnt >= min_views
    if not m.any():
        return float('inf')
    mean = s1[m] / ws[m]
    var = s2[m] / ws[m] - mean * mean
    return float(np.mean(np.maximum(var, 0.0)))


def to_uint8_rgb(values: np.ndarray, fallback: float = 0.5) -> np.ndarray:
    """(N,1) grey or (N,3) colour in 0..1 -> (N,3) uint8; unseen points grey."""
    v = np.asarray(values, dtype=np.float64)
    if v.ndim == 1:
        v = v[:, None]
    if v.shape[1] == 1:
        v = np.repeat(v, 3, axis=1)
    v = np.where(np.isfinite(v), v, fallback)
    return np.clip(np.rint(v * 255.0), 0, 255).astype(np.uint8)
