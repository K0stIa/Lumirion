"""Pinhole camera with OpenCV-compatible distortion, numpy only.

Models
------
* ``plumb_bob`` / ``rational_polynomial`` (OpenCV radtan, k1 k2 p1 p2 [k3 [k4 k5 k6]])
* ``equidistant`` / ``fisheye`` (OpenCV fisheye, k1..k4)

Intrinsics load from the ROS ``camera_info`` YAML written by
``camera_calibration`` / ``tools/calibrate_camera.py``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

RADTAN_MODELS = ('plumb_bob', 'rational_polynomial', 'radtan', 'pinhole')
FISHEYE_MODELS = ('equidistant', 'fisheye')


@dataclass
class CameraModel:
    width: int
    height: int
    K: np.ndarray
    dist: np.ndarray = field(default_factory=lambda: np.zeros(5))
    model: str = 'plumb_bob'

    def __post_init__(self):
        self.K = np.asarray(self.K, dtype=np.float64).reshape(3, 3)
        self.dist = np.asarray(self.dist, dtype=np.float64).ravel()
        if self.model not in RADTAN_MODELS + FISHEYE_MODELS:
            raise ValueError(f'unsupported distortion model {self.model!r}')
        self._r_max = self._max_valid_radius()

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float) -> 'CameraModel':
        f = (width / 2) / np.tan(np.deg2rad(hfov_deg) / 2)
        K = np.array([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1]])
        return cls(width, height, K)

    @classmethod
    def from_yaml(cls, path) -> 'CameraModel':
        data = yaml.safe_load(Path(path).read_text())
        return cls.from_dict(data)

    @classmethod
    def from_dict(cls, d: dict) -> 'CameraModel':
        def mat(key):
            v = d[key]
            return v['data'] if isinstance(v, dict) else v
        dist = mat('distortion_coefficients') if 'distortion_coefficients' in d else [0] * 5
        return cls(
            width=int(d['image_width']),
            height=int(d['image_height']),
            K=np.asarray(mat('camera_matrix'), dtype=np.float64),
            dist=np.asarray(dist, dtype=np.float64),
            model=d.get('distortion_model', 'plumb_bob'),
        )

    def to_dict(self, name: str = 'camera') -> dict:
        P = np.zeros((3, 4))
        P[:3, :3] = self.K
        return {
            'image_width': int(self.width),
            'image_height': int(self.height),
            'camera_name': name,
            'camera_matrix': {'rows': 3, 'cols': 3, 'data': self.K.ravel().tolist()},
            'distortion_model': self.model,
            'distortion_coefficients': {'rows': 1, 'cols': len(self.dist),
                                        'data': self.dist.tolist()},
            'rectification_matrix': {'rows': 3, 'cols': 3, 'data': np.eye(3).ravel().tolist()},
            'projection_matrix': {'rows': 3, 'cols': 4, 'data': P.ravel().tolist()},
        }

    def scaled(self, width: int, height: int) -> 'CameraModel':
        """Same camera at a different image resolution (e.g. after resizing)."""
        sx = width / self.width
        sy = height / self.height
        K = self.K.copy()
        K[0, 0] *= sx
        K[0, 2] = (K[0, 2] + 0.5) * sx - 0.5
        K[1, 1] *= sy
        K[1, 2] = (K[1, 2] + 0.5) * sy - 0.5
        return CameraModel(width, height, K, self.dist.copy(), self.model)

    # -- distortion ---------------------------------------------------------
    def _distort_normalized(self, x: np.ndarray, y: np.ndarray):
        d = self.dist
        if self.model in FISHEYE_MODELS:
            k = np.zeros(4)
            k[:min(4, len(d))] = d[:4]
            r = np.sqrt(x * x + y * y)
            th = np.arctan(r)
            th2 = th * th
            thd = th * (1 + k[0] * th2 + k[1] * th2 ** 2 + k[2] * th2 ** 3 + k[3] * th2 ** 4)
            scale = np.where(r > 1e-12, thd / np.maximum(r, 1e-12), 1.0)
            return x * scale, y * scale
        k = np.zeros(8)
        k[:min(8, len(d))] = d[:8]
        k1, k2, p1, p2, k3, k4, k5, k6 = k
        r2 = x * x + y * y
        radial = (1 + k1 * r2 + k2 * r2 ** 2 + k3 * r2 ** 3) / \
            (1 + k4 * r2 + k5 * r2 ** 2 + k6 * r2 ** 3)
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        return xd, yd

    def _max_valid_radius(self) -> float:
        """Largest undistorted normalized radius where the model is still monotonic
        and inside the image (with margin).  Points beyond it are rejected, so a
        polynomial that folds back on itself cannot paint far-off-axis points into
        the frame."""
        fx, fy = self.K[0, 0], self.K[1, 1]
        cx, cy = self.K[0, 2], self.K[1, 2]
        corner = max(np.hypot(max(cx, self.width - cx) / fx, max(cy, self.height - cy) / fy), 1e-3)
        r = np.linspace(0, corner * 4 + 1.0, 4000)
        xd, _ = self._distort_normalized(r, np.zeros_like(r))
        rising = np.diff(xd) > 0
        stop = np.argmin(rising) if not rising.all() else len(rising)
        r_mono = r[stop]
        beyond = np.nonzero(xd[:stop + 1] > corner * 1.15)[0]
        r_img = r[beyond[0]] if len(beyond) else r_mono
        return float(min(r_mono, r_img))

    def project(self, pts_cam: np.ndarray, min_depth: float = 0.05):
        """Project camera-frame points (x right, y down, z forward).

        Returns ``(u, v, z, valid)``; ``valid`` means in front of the camera, within
        the trusted distortion range and inside the image.
        """
        pts = np.asarray(pts_cam, dtype=np.float64)
        z = pts[:, 2]
        front = z > min_depth
        zs = np.where(front, z, 1.0)
        x = pts[:, 0] / zs
        y = pts[:, 1] / zs
        r = np.sqrt(x * x + y * y)
        ok = front & (r < self._r_max)
        xd, yd = self._distort_normalized(x, y)
        u = self.K[0, 0] * xd + self.K[0, 1] * yd + self.K[0, 2]
        v = self.K[1, 1] * yd + self.K[1, 2]
        inside = (u >= -0.5) & (v >= -0.5) & (u < self.width - 0.5) & (v < self.height - 0.5)
        return u, v, z, ok & inside

    def pixel_rays(self, step: int = 1, iterations: int = 20) -> np.ndarray:
        """Unit rays (H/step, W/step, 3) through pixel centres (undistorted
        iteratively).  Used by the synthetic renderer and calibration checks."""
        us = np.arange(0, self.width, step, dtype=np.float64)
        vs = np.arange(0, self.height, step, dtype=np.float64)
        uu, vv = np.meshgrid(us, vs)
        yd = (vv - self.K[1, 2]) / self.K[1, 1]
        xd = (uu - self.K[0, 2] - self.K[0, 1] * yd) / self.K[0, 0]
        x, y = xd.copy(), yd.copy()
        for _ in range(iterations):
            xx, yy = self._distort_normalized(x, y)
            x = x + (xd - xx)
            y = y + (yd - yy)
        d = np.stack([x, y, np.ones_like(x)], axis=-1)
        return d / np.linalg.norm(d, axis=-1, keepdims=True)
