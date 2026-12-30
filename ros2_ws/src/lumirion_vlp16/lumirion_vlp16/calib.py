"""Checkerboard camera calibration helpers (OpenCV): intrinsics for the IMX296
and the thermal core, and mono <-> thermal stereo extrinsics.

Thermal boards: a printed checkerboard is invisible in LWIR. Heat it (lamp, hair
dryer: black squares warm up more) or put foil on the black squares (foil
reflects the cold surroundings). Depending on palette and method the squares
can come out inverted; corner detection does not care, but ``invert`` helps
the classic detector on low-contrast frames.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .camera_model import FISHEYE_MODELS, CameraModel
from .geometry import invert_T

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def _need_cv2():
    if cv2 is None:
        raise ImportError('calibration needs OpenCV: pip install opencv-python')


@dataclass
class Board:
    cols: int      # inner corners along the long side
    rows: int
    square: float  # metres

    @property
    def size(self):
        return (self.cols, self.rows)

    def object_points(self) -> np.ndarray:
        obj = np.zeros((self.rows * self.cols, 3), np.float32)
        obj[:, :2] = np.mgrid[0:self.cols, 0:self.rows].T.reshape(-1, 2) * self.square
        return obj

    @classmethod
    def parse(cls, spec: str, square: float) -> 'Board':
        c, r = spec.lower().split('x')
        return cls(int(c), int(r), float(square))


def to_gray_u8(img: np.ndarray, invert: bool = False) -> np.ndarray:
    """Any camera image -> 8-bit grey with a robust 1-99 % stretch for >8 bit."""
    a = np.asarray(img)
    if a.ndim == 3:
        a = (0.299 * a[..., 0] + 0.587 * a[..., 1] + 0.114 * a[..., 2])
    if a.dtype != np.uint8:
        a = a.astype(np.float64)
        lo, hi = np.nanpercentile(a, [1, 99])
        a = np.clip((a - lo) / max(hi - lo, 1e-9) * 255.0, 0, 255)
    g = np.nan_to_num(a).astype(np.uint8)
    return 255 - g if invert else g


def find_corners(gray: np.ndarray, board: Board, upscale: int = 1) -> np.ndarray | None:
    """Sub-pixel inner corners (N,1,2 float32) in original pixel units, or None.

    ``upscale`` > 1 helps on 256x192 thermal frames."""
    _need_cv2()
    g = gray
    if upscale > 1:
        g = cv2.resize(gray, None, fx=upscale, fy=upscale, interpolation=cv2.INTER_CUBIC)
    corners = None
    if hasattr(cv2, 'findChessboardCornersSB'):
        ok, c = cv2.findChessboardCornersSB(
            g, board.size, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
        if ok:
            corners = c
    if corners is None:
        ok, c = cv2.findChessboardCorners(
            g, board.size, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok:
            return None
        win = max(3, int(round(min(g.shape) / 100)) | 1)
        corners = cv2.cornerSubPix(
            g, c, (win, win), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
    corners = corners.astype(np.float32).reshape(-1, 1, 2)
    if upscale > 1:
        corners = (corners + 0.5) / upscale - 0.5
    return corners


@dataclass
class IntrinsicsResult:
    model: CameraModel
    rms: float
    per_view: np.ndarray
    used: list


def calibrate_intrinsics(views: list, image_size: tuple, board: Board,
                         model: str = 'plumb_bob', reject_px: float | None = None
                         ) -> IntrinsicsResult:
    """``views`` = list of corner arrays; ``image_size`` = (width, height).

    With ``reject_px`` views whose RMS reprojection error exceeds it are dropped
    and the calibration is repeated once."""
    _need_cv2()
    obj = board.object_points()
    used = list(range(len(views)))
    for _ in range(2):
        objs = [obj] * len(used)
        imgs = [views[i] for i in used]
        if len(used) < 3:
            raise ValueError(f'need at least 3 board views, have {len(used)}')
        if model in FISHEYE_MODELS:
            K = np.eye(3)
            D = np.zeros((4, 1))
            flags = cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv2.fisheye.CALIB_FIX_SKEW
            rms, K, D, rv, tv = cv2.fisheye.calibrate(
                [o.reshape(-1, 1, 3).astype(np.float64) for o in objs],
                [c.reshape(-1, 1, 2).astype(np.float64) for c in imgs],
                image_size, K, D, flags=flags,
                criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-9))
            dist = D.ravel()
        else:
            flags = cv2.CALIB_RATIONAL_MODEL if model == 'rational_polynomial' else 0
            rms, K, D, rv, tv = cv2.calibrateCamera(objs, imgs, image_size, None, None,
                                                    flags=flags)
            dist = D.ravel()[:8 if flags else 5]
        per_view = np.array([_view_rms(obj, c, r, t, K, dist, model)
                             for c, r, t in zip(imgs, rv, tv)])
        if reject_px is None or (per_view <= reject_px).all():
            break
        keep = [u for u, e in zip(used, per_view) if e <= reject_px]
        if len(keep) < 3 or len(keep) == len(used):
            break
        used = keep
    cam = CameraModel(image_size[0], image_size[1], K, dist, model)
    return IntrinsicsResult(cam, float(rms), per_view, used)


def _view_rms(obj, corners, rvec, tvec, K, dist, model) -> float:
    if model in FISHEYE_MODELS:
        p, _ = cv2.fisheye.projectPoints(obj.reshape(-1, 1, 3).astype(np.float64), rvec, tvec,
                                         K, dist.reshape(-1, 1))
    else:
        p, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    d = p.reshape(-1, 2) - corners.reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(d * d, axis=1))))


def normalized_points(corners: np.ndarray, cam: CameraModel) -> np.ndarray:
    """Pixel corners -> undistorted normalized image coordinates (N,1,2)."""
    _need_cv2()
    c = corners.reshape(-1, 1, 2).astype(np.float64)
    if cam.model in FISHEYE_MODELS:
        return cv2.fisheye.undistortPoints(c, cam.K, cam.dist[:4].reshape(-1, 1))
    return cv2.undistortPoints(c, cam.K, cam.dist)


@dataclass
class StereoResult:
    T_a_b: np.ndarray  # pose of camera b in camera a's optical frame
    rms: float         # normalized-coordinate RMS (multiply by fx for ~pixels)
    pairs: int


def stereo_extrinsics(views_a: list, views_b: list, cam_a: CameraModel, cam_b: CameraModel,
                      board: Board) -> StereoResult:
    """Relative pose of two calibrated cameras from simultaneous board views."""
    _need_cv2()
    if len(views_a) != len(views_b) or len(views_a) < 3:
        raise ValueError('need >= 3 paired views')
    obj = board.object_points()
    na = [normalized_points(c, cam_a).astype(np.float32) for c in views_a]
    nb = [normalized_points(c, cam_b).astype(np.float32) for c in views_b]
    eye, zero = np.eye(3), np.zeros(5)
    rms, *_, R, T, _, _ = cv2.stereoCalibrate(
        [obj] * len(na), na, nb, eye, zero, eye, zero, (cam_a.width, cam_a.height),
        flags=cv2.CALIB_FIX_INTRINSIC,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-10))
    T_b_a = np.eye(4)
    T_b_a[:3, :3] = R
    T_b_a[:3, 3] = T.ravel()
    return StereoResult(invert_T(T_b_a), float(rms), len(na))
