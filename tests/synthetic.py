"""Synthetic rotating-head scanner for hardware-free tests.

Scene (base frame, metres): a room box, an obstacle box standing on the floor
and a hot sphere.  A VLP-16 lying on its side spins at 600 rpm on a head that
turns about base +Z with a deliberately non-uniform speed; packets are
generated with the real VLP-16 firing-time model, so decode + deskew can be
checked against the known geometry.  Cameras are rendered by ray casting.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from lumirion_vlp16 import velodyne as vlp
from lumirion_vlp16.camera_model import CameraModel
from lumirion_vlp16.deskew import HeadModel
from lumirion_vlp16.geometry import invert_T, make_T, pose_from_config, transform_points

ROOM_MIN = np.array([-6.0, -5.0, -1.5])
ROOM_MAX = np.array([6.0, 5.0, 3.5])
BOX_MIN = np.array([2.0, -0.6, -1.5])
BOX_MAX = np.array([2.8, 0.6, 0.4])
SPHERE_C = np.array([-2.5, 2.2, 0.3])
SPHERE_R = 0.45

ID_ROOM, ID_BOX, ID_SPHERE = 0, 1, 2


def raycast(origins: np.ndarray, dirs: np.ndarray):
    """Nearest hit of rays (origins inside the room). Returns (t, surface_id)."""
    o = np.broadcast_to(origins, dirs.shape)
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / dirs
        t_hi = np.where(dirs > 0, (ROOM_MAX - o) * inv, (ROOM_MIN - o) * inv)
    t_hi = np.where(np.isfinite(t_hi), t_hi, np.inf)
    t = t_hi.min(axis=1)
    sid = np.full(len(t), ID_ROOM)

    with np.errstate(divide='ignore', invalid='ignore'):
        t1 = (BOX_MIN - o) * inv
        t2 = (BOX_MAX - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 1e-6) & (tmin < t)
    t = np.where(hit, tmin, t)
    sid = np.where(hit, ID_BOX, sid)

    oc = o - SPHERE_C
    b = np.einsum('ij,ij->i', oc, dirs)
    c = np.einsum('ij,ij->i', oc, oc) - SPHERE_R ** 2
    disc = b * b - c
    ts = -b - np.sqrt(np.maximum(disc, 0))
    hit = (disc > 0) & (ts > 1e-6) & (ts < t)
    t = np.where(hit, ts, t)
    sid = np.where(hit, ID_SPHERE, sid)
    return t, sid


def surface_distance(p: np.ndarray) -> np.ndarray:
    """Unsigned distance from points to the nearest scene surface."""
    d_room = np.minimum(np.abs(p - ROOM_MIN), np.abs(ROOM_MAX - p)).min(axis=1)
    q = np.maximum(BOX_MIN - p, 0) + np.maximum(p - BOX_MAX, 0)
    outside = np.linalg.norm(q, axis=1)
    inside = np.minimum(p - BOX_MIN, BOX_MAX - p).min(axis=1)
    d_box = np.where(outside > 0, outside, np.abs(inside))
    d_sph = np.abs(np.linalg.norm(p - SPHERE_C, axis=1) - SPHERE_R)
    return np.minimum(np.minimum(d_room, d_box), d_sph)


def surface_id(p: np.ndarray, tol: float = 0.02) -> np.ndarray:
    d_sph = np.abs(np.linalg.norm(p - SPHERE_C, axis=1) - SPHERE_R)
    q = np.maximum(BOX_MIN - p, 0) + np.maximum(p - BOX_MAX, 0)
    in_box = np.all((p >= BOX_MIN - tol) & (p <= BOX_MAX + tol), axis=1) & \
        (np.linalg.norm(q, axis=1) < tol)
    sid = np.full(len(p), ID_ROOM)
    sid[in_box] = ID_BOX
    sid[d_sph < tol] = ID_SPHERE
    return sid


def texture(p: np.ndarray, sid: np.ndarray) -> np.ndarray:
    """Smooth grey texture in 0..1 (box bright, sphere dark)."""
    g = 0.5 + 0.35 * np.sin(2 * np.pi * p[:, 0] / 1.3) * np.cos(2 * np.pi * p[:, 1] / 1.7) \
        * np.cos(2 * np.pi * p[:, 2] / 1.1)
    g = np.where(sid == ID_BOX, 0.95, g)
    return np.where(sid == ID_SPHERE, 0.08, g)


def heat(p: np.ndarray, sid: np.ndarray) -> np.ndarray:
    h = 0.25 + 0.04 * (p[:, 2] - ROOM_MIN[2])
    h = np.where(sid == ID_BOX, 0.55, h)
    return np.where(sid == ID_SPHERE, 0.95, h)


@dataclass
class HeadMotion:
    """theta(t) = theta0 + omega t + a sin(2 pi f t)  (radians)."""
    theta0: float = 0.2
    omega: float = np.deg2rad(60.0)
    amp: float = np.deg2rad(4.0)
    freq: float = 0.7

    def angle(self, t):
        t = np.asarray(t, dtype=np.float64)
        return self.theta0 + self.omega * t + self.amp * np.sin(2 * np.pi * self.freq * t)


DEFAULT_MOUNT = {'xyz': [0.0, 0.02, 0.05], 'rpy_deg': [0.0, -90.0, 0.0]}


def head_model(mount=DEFAULT_MOUNT) -> HeadModel:
    return HeadModel(T_head_lidar=pose_from_config(mount))


def generate_vlp16(duration: float, motion: HeadMotion, head: HeadModel, t0: float = 1000.0,
                   rng=None, latency=(3e-4, 4e-4), device_epoch_us: int = 1_234_567_890):
    """Packets, host stamps and ground truth for a scan of ``duration`` seconds."""
    rng = rng or np.random.default_rng(1)
    pkt_dt = vlp.BLOCKS * vlp.BLOCK_US * 1e-6
    n_pkt = int(duration / pkt_dt)
    deg_per_s = 3600.0
    packets, stamps = [], []
    for k in range(n_pkt):
        tp = k * pkt_dt
        block_t = tp + np.arange(vlp.BLOCKS) * vlp.BLOCK_US * 1e-6
        block_az = np.mod(17.0 + deg_per_s * block_t, 360.0)
        t_off, laser, az = vlp.packet_firing_layout(block_az)
        t_abs = tp + t_off * 1e-6
        theta = motion.angle(t_abs).ravel()
        dirs_l = vlp.laser_direction(az.ravel(), laser.ravel())
        orig_l = vlp.laser_origin(laser.ravel())
        T = head.T_head_lidar
        dirs_h = dirs_l @ T[:3, :3].T
        orig_h = orig_l @ T[:3, :3].T + T[:3, 3]
        c, s = np.cos(theta), np.sin(theta)

        def rz(v):
            return np.stack([c * v[:, 0] - s * v[:, 1], s * v[:, 0] + c * v[:, 1], v[:, 2]], 1)
        dist, _ = raycast(rz(orig_h), rz(dirs_h))
        dist = np.where(dist > 120.0, 0.0, dist).reshape(vlp.BLOCKS, vlp.CHANNELS)
        dev_us = int(device_epoch_us + tp * 1e6) % vlp.DeviceClockMapper.HOUR_US
        packets.append(vlp.encode_packet(block_az, dist, np.full(dist.shape, 50), dev_us))
        stamps.append(t0 + tp + latency[0] + rng.exponential(latency[1]))
    return packets, np.array(stamps)


def encoder_samples(motion: HeadMotion, t_start: float, t_end: float, t0: float = 1000.0,
                    rate: float = 200.0, noise_deg: float = 0.01, rng=None):
    rng = rng or np.random.default_rng(2)
    t = np.arange(t_start, t_end, 1.0 / rate)
    a = motion.angle(t) + np.deg2rad(noise_deg) * rng.standard_normal(len(t))
    return t0 + t, a


def render(camera: CameraModel, T_base_cam: np.ndarray, shade) -> np.ndarray:
    """Ray-cast image: ``shade(points, surface_id) -> values``."""
    rays = camera.pixel_rays().reshape(-1, 3)
    d = rays @ T_base_cam[:3, :3].T
    o = T_base_cam[:3, 3]
    t, sid = raycast(o[None, :], d)
    p = o + d * t[:, None]
    return shade(p, sid).reshape(camera.height, camera.width).astype(np.float32)


def sample_surface_points(n: int, rng=None) -> np.ndarray:
    """Points on all surfaces visible from near the origin (ray cast)."""
    rng = rng or np.random.default_rng(3)
    d = rng.standard_normal((n, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    t, _ = raycast(np.zeros((1, 3)), d)
    return d * t[:, None]


__all__ = [
    'raycast', 'surface_distance', 'surface_id', 'texture', 'heat', 'HeadMotion',
    'head_model', 'generate_vlp16', 'encoder_samples', 'render', 'sample_surface_points',
    'make_T', 'invert_T', 'transform_points',
]
