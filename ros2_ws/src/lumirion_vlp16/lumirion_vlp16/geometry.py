"""Rigid-body helpers shared by deskew, colorization and the ROS nodes.

Conventions
-----------
* 4x4 homogeneous matrices, ``T_a_b`` maps points expressed in frame ``b`` into
  frame ``a``:  ``p_a = T_a_b @ p_b``.
* Roll/pitch/yaw follow ROS (REP 103): ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``.
* Quaternions are ``(qx, qy, qz, qw)`` like ROS and koide3's
  direct_visual_lidar_calibration (``T_lidar_camera: [x, y, z, qx, qy, qz, qw]``).
"""

from __future__ import annotations

from typing import Mapping, Sequence

import numpy as np


def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_rpy(R: np.ndarray) -> tuple[float, float, float]:
    pitch = float(np.arcsin(np.clip(-R[2, 0], -1.0, 1.0)))
    if abs(np.cos(pitch)) < 1e-9:
        roll = 0.0
        yaw = float(np.arctan2(-R[0, 1], R[1, 1]))
    else:
        roll = float(np.arctan2(R[2, 1], R[2, 2]))
        yaw = float(np.arctan2(R[1, 0], R[0, 0]))
    return roll, pitch, yaw


def quat_to_matrix(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError('zero-length quaternion')
    x, y, z, w = q / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    tr = np.trace(R)
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        qw = (R[2, 1] - R[1, 2]) / s
        qx = 0.25 * s
        qy = (R[0, 1] + R[1, 0]) / s
        qz = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        qw = (R[0, 2] - R[2, 0]) / s
        qx = (R[0, 1] + R[1, 0]) / s
        qy = 0.25 * s
        qz = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        qw = (R[1, 0] - R[0, 1]) / s
        qx = (R[0, 2] + R[2, 0]) / s
        qy = (R[1, 2] + R[2, 1]) / s
        qz = 0.25 * s
    return float(qx), float(qy), float(qz), float(qw)


def make_T(R: np.ndarray | None = None, t: Sequence[float] | None = None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = np.asarray(t, dtype=np.float64)
    return T


def invert_T(T: np.ndarray) -> np.ndarray:
    R = T[:3, :3]
    t = T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    # Column form: (N,3) @ (3,3) through threaded BLAS is several times slower
    # on small ARM/VM cores than three broadcast multiply-adds.
    p = np.asarray(pts, dtype=np.float64)
    R = T[:3, :3]
    return p[:, 0:1] * R[:, 0] + p[:, 1:2] * R[:, 1] + p[:, 2:3] * R[:, 2] + T[:3, 3]


def pose_from_config(cfg) -> np.ndarray:
    """Build a 4x4 pose from any of the accepted config spellings.

    Accepted forms::

        {xyz: [x, y, z], rpy_deg: [r, p, y]}
        {xyz: [x, y, z], rpy: [r, p, y]}            # radians
        {xyz: [x, y, z], quat_xyzw: [qx, qy, qz, qw]}
        {matrix: [[...4x4...]]}
        {xyz: [x, y, z], look: {azimuth_deg, elevation_deg, roll_deg}}   # cameras
        [x, y, z, qx, qy, qz, qw]                    # direct_visual_lidar_calibration
        4x4 nested list / ndarray
    """
    if cfg is None:
        return np.eye(4)
    if isinstance(cfg, np.ndarray):
        arr = cfg.astype(np.float64)
        if arr.shape == (4, 4):
            return arr
        cfg = arr.tolist()
    if isinstance(cfg, Mapping):
        if 'matrix' in cfg:
            return pose_from_config(np.asarray(cfg['matrix'], dtype=np.float64))
        xyz = cfg.get('xyz', [0.0, 0.0, 0.0])
        if 'look' in cfg:
            lk = cfg['look']
            R = look_rotation(lk.get('azimuth_deg', 0.0), lk.get('elevation_deg', 0.0),
                              lk.get('roll_deg', 0.0))
        elif 'quat_xyzw' in cfg:
            R = quat_to_matrix(*cfg['quat_xyzw'])
        elif 'rpy_deg' in cfg:
            R = rpy_to_matrix(*np.deg2rad(np.asarray(cfg['rpy_deg'], dtype=np.float64)))
        elif 'rpy' in cfg:
            R = rpy_to_matrix(*cfg['rpy'])
        else:
            R = np.eye(3)
        return make_T(R, xyz)
    seq = list(cfg)
    if len(seq) == 7 and not isinstance(seq[0], (list, tuple)):
        return make_T(quat_to_matrix(*seq[3:7]), seq[:3])
    arr = np.asarray(seq, dtype=np.float64)
    if arr.shape == (4, 4):
        return arr
    raise ValueError(f'cannot interpret pose config: {cfg!r}')


def look_rotation(azimuth_deg: float, elevation_deg: float, roll_deg: float = 0.0) -> np.ndarray:
    """Optical-frame rotation (x right, y down, z forward) of a camera whose axis
    points at ``azimuth`` (from parent +X towards +Y) and ``elevation`` above the
    parent XY plane.  ``roll_deg = 90`` is a portrait mount (long image side
    vertical)."""
    az, el, ro = np.deg2rad([azimuth_deg, elevation_deg, roll_deg])
    f = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])
    up = np.array([0.0, 0.0, 1.0])
    r = np.cross(f, up)
    if np.linalg.norm(r) < 1e-9:
        r = np.array([np.sin(az), -np.cos(az), 0.0])
    r /= np.linalg.norm(r)
    d = np.cross(f, r)
    r2 = np.cos(ro) * r + np.sin(ro) * d
    d2 = -np.sin(ro) * r + np.cos(ro) * d
    return np.column_stack([r2, d2, f])


def pose_to_config(T: np.ndarray) -> dict:
    r, p, y = matrix_to_rpy(T[:3, :3])
    return {
        'xyz': [float(v) for v in T[:3, 3]],
        'rpy_deg': [float(np.rad2deg(v)) for v in (r, p, y)],
    }
