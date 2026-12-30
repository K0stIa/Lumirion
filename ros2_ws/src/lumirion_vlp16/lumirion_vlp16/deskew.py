"""Head-motion deskew for a spinning lidar on a rotating head.

Model
-----
The scanner has three frames:

* ``base``   fixed to the tripod; the head turns about ``base`` +Z.
* ``head``   rotates with the motor; ``T_base_head(t) = Rz(theta(t))``.
* ``lidar``  (``velodyne``) rigidly mounted on the head: ``T_head_lidar``.

A lidar point measured at time ``t`` in the lidar frame lands in the base
frame at::

    p_base = Rz(theta(t)) @ (R_head_lidar @ p_lidar + t_head_lidar)
    theta(t) = sign * encoder_angle(t + time_offset) + angle_offset

``sign`` is -1 when ``invert_rotation`` is set (encoder counts the other way
from the right-hand rule about base +Z).  The VLP-16 driver already corrects
for the lidar's own 10 Hz spin; this module removes the much slower head
rotation that happens during each 100 ms scan and between scans.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .encoder import EncoderTrack
from .geometry import pose_from_config, rot_z, transform_points


@dataclass
class HeadModel:
    T_head_lidar: np.ndarray = field(default_factory=lambda: np.eye(4))
    invert_rotation: bool = False
    angle_offset_rad: float = 0.0

    @classmethod
    def from_config(cls, rig: dict) -> 'HeadModel':
        head = rig.get('head', {}) or {}
        lidar = rig.get('lidar', {}) or {}
        return cls(
            T_head_lidar=pose_from_config(lidar.get('T_head_lidar')),
            invert_rotation=bool(head.get('invert_rotation', False)),
            angle_offset_rad=float(np.deg2rad(head.get('angle_offset_deg', 0.0))),
        )

    def head_angle(self, encoder_angle) -> np.ndarray:
        sign = -1.0 if self.invert_rotation else 1.0
        return sign * np.asarray(encoder_angle, dtype=np.float64) + self.angle_offset_rad

    def T_base_head(self, theta: float) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = rot_z(theta)
        return T


def rotate_about_z(pts: np.ndarray, theta: np.ndarray) -> np.ndarray:
    c = np.cos(theta)
    s = np.sin(theta)
    out = np.empty_like(pts, dtype=np.float64)
    out[:, 0] = c * pts[:, 0] - s * pts[:, 1]
    out[:, 1] = s * pts[:, 0] + c * pts[:, 1]
    out[:, 2] = pts[:, 2]
    return out


def lidar_to_head(pts_lidar: np.ndarray, head: HeadModel) -> np.ndarray:
    return transform_points(head.T_head_lidar, pts_lidar)


def deskew_points(pts_lidar: np.ndarray, t: np.ndarray, encoder: EncoderTrack,
                  head: HeadModel, time_offset: float = 0.0):
    """Per-point deskew. Returns ``(pts_base, theta, in_range_mask)``."""
    t = np.asarray(t, dtype=np.float64) + time_offset
    theta = head.head_angle(encoder.angle_at(t))
    pts_base = rotate_about_z(lidar_to_head(pts_lidar, head), theta)
    return pts_base, theta, encoder.covers(t)


def single_angle_points(pts_lidar: np.ndarray, t_scan: float, encoder: EncoderTrack,
                        head: HeadModel, time_offset: float = 0.0) -> np.ndarray:
    """Baseline without per-point deskew: one head angle for the whole scan."""
    theta = float(head.head_angle(encoder.angle_at(t_scan + time_offset)))
    return rotate_about_z(lidar_to_head(pts_lidar, head), np.full(len(pts_lidar), theta))


STAMP_MODES = ('auto', 'relative', 'last_packet', 'absolute')


def cloud_point_times(points: np.ndarray, stamp: float, stamp_mode: str = 'auto',
                      receipt: float | None = None, scan_period: float = 0.1) -> np.ndarray:
    """Absolute per-point time (seconds) for a PointCloud2 from a spinning lidar.

    ``points`` is a structured array (see :mod:`.pointcloud`).  Supported fields:

    * ``time`` (float32, velodyne_pointcloud XYZIRT): seconds relative to a
      reference.  ``relative`` means ``stamp + time``.  Some driver versions
      stamp the cloud with the *last* packet while ``time`` counts from the
      *first* one; ``last_packet`` handles that (``stamp - max(time) + time``).
      ``auto`` picks between the two by comparing the stamp with the time the
      cloud was received (``receipt``, e.g. bag log time): a stamp that is a
      full scan period older than receipt means "first packet" semantics.
    * ``timestamp`` (float64, Hesai) or ``absolute``: absolute seconds.
    * neither: every point gets ``stamp``.
    """
    names = points.dtype.names or ()
    if stamp_mode not in STAMP_MODES:
        raise ValueError(f'stamp_mode must be one of {STAMP_MODES}')
    if 'timestamp' in names or stamp_mode == 'absolute':
        key = 'timestamp' if 'timestamp' in names else 'time'
        return points[key].astype(np.float64)
    if 'time' not in names:
        return np.full(len(points), float(stamp))
    rel = points['time'].astype(np.float64)
    if len(rel) == 0:
        return rel
    mode = stamp_mode
    if mode == 'auto':
        mode = 'relative'
        if receipt is not None and rel.min() >= -1e-6:
            span = max(float(rel.max()), 1e-3)
            lag = receipt - stamp
            if abs(lag) < 0.5 * min(span, scan_period):
                mode = 'last_packet'
    if mode == 'last_packet':
        return stamp - float(rel.max()) + rel
    return stamp + rel
