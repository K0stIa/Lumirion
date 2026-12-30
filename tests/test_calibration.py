"""Checkerboard intrinsics and mono <-> thermal stereo on rendered boards."""

import numpy as np
import pytest

from lumirion_vlp16.camera_model import CameraModel
from lumirion_vlp16.geometry import invert_T, make_T, rpy_to_matrix
from lumirion_vlp16.thermal import TwoPointCalibration

cv2 = pytest.importorskip('cv2')
from lumirion_vlp16.calib import (Board, calibrate_intrinsics, find_corners,  # noqa: E402
                                  stereo_extrinsics, to_gray_u8)

BOARD = Board(9, 6, 0.04)


_RAYS = {}


def _rays(cam: CameraModel, ss: int) -> np.ndarray:
    key = (id(cam), ss)
    if key not in _RAYS:
        _RAYS[key] = cam.scaled(cam.width * ss, cam.height * ss).pixel_rays(iterations=8)
    return _RAYS[key]


def render_board(cam: CameraModel, T_cam_board: np.ndarray, ss: int = 2, invert=False):
    """Supersampled checkerboard image; board in its own XY plane, origin at the
    first inner corner (same convention as Board.object_points)."""
    rays = _rays(cam, ss)
    R, t = T_cam_board[:3, :3], T_cam_board[:3, 3]
    n = R[:, 2]
    denom = rays @ n
    s = (t @ n) / np.where(np.abs(denom) < 1e-9, 1e-9, denom)
    p = rays * s[..., None] - t
    q = p @ R  # board coordinates
    i = np.floor(q[..., 0] / BOARD.square + 1)
    j = np.floor(q[..., 1] / BOARD.square + 1)
    inside = (i >= 0) & (i <= BOARD.cols) & (j >= 0) & (j <= BOARD.rows) & (s > 0)
    margin = (i >= -1) & (i <= BOARD.cols + 1) & (j >= -1) & (j <= BOARD.rows + 1) & (s > 0)
    val = np.where(((i + j) % 2) == 0, 0.1, 0.9)
    img = np.where(inside, val, np.where(margin, 0.9, 0.5))
    if invert:
        img = 1.0 - img
    img = img.reshape(cam.height, ss, cam.width, ss).mean(axis=(1, 3))
    return np.clip(img * 255, 0, 255).astype(np.uint8)


def board_poses(rng, n, dist=(0.7, 1.1)):
    centre = np.array([BOARD.cols - 1, BOARD.rows - 1, 0]) * BOARD.square / 2
    poses = []
    for _ in range(n):
        R = rpy_to_matrix(*np.deg2rad(rng.uniform([-35, -35, -20], [35, 35, 20])))
        z = rng.uniform(*dist)
        off = rng.uniform([-0.12, -0.08], [0.12, 0.08])
        T = make_T(R, np.array([off[0], off[1], z]) - R @ centre)
        poses.append(T)
    return poses


def test_intrinsics_recovered():
    cam = CameraModel(728, 544, np.array([[406.0, 0, 362.0], [0, 406.0, 274.0], [0, 0, 1]]),
                      [-0.2, 0.04, 0.0, 0.0, 0.0])
    rng = np.random.default_rng(0)
    views = []
    for T in board_poses(rng, 14):
        c = find_corners(render_board(cam, T), BOARD)
        if c is not None:
            views.append(c)
    assert len(views) >= 10
    res = calibrate_intrinsics(views, (cam.width, cam.height), BOARD, reject_px=1.0)
    assert res.rms < 0.3
    assert res.model.K[0, 0] == pytest.approx(406.0, rel=0.01)
    assert res.model.K[0, 2] == pytest.approx(362.0, abs=3.0)
    assert res.model.dist[0] == pytest.approx(-0.2, abs=0.03)


def test_thermal_inverted_low_res_and_stereo():
    mono = CameraModel(728, 544, np.array([[406.0, 0, 363.5], [0, 406.0, 271.5], [0, 0, 1]]),
                       [-0.15, 0.03, 0.0, 0.0, 0.0])
    thermal = CameraModel.from_fov(256, 192, 42.0)
    T_mono_thermal = make_T(rpy_to_matrix(*np.deg2rad([1.0, -2.0, 0.5])),
                            np.array([0.035, 0.004, -0.002]))
    rng = np.random.default_rng(4)
    va, vb = [], []
    for T in board_poses(rng, 14, dist=(0.6, 0.9)):
        a = find_corners(render_board(mono, T), BOARD)
        T_th = invert_T(T_mono_thermal) @ T
        g = to_gray_u8(render_board(thermal, T_th, invert=True), invert=True)
        b = find_corners(g, BOARD, upscale=3)
        if a is not None and b is not None:
            va.append(a)
            vb.append(b)
    assert len(va) >= 8
    res = stereo_extrinsics(va, vb, mono, thermal, BOARD)
    assert np.allclose(res.T_a_b[:3, 3], T_mono_thermal[:3, 3], atol=0.003)
    dR = res.T_a_b[:3, :3].T @ T_mono_thermal[:3, :3]
    assert np.rad2deg(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))) < 0.3


def test_two_point_from_rois(tmp_path):
    heat = np.full((192, 256), 0.2, np.float32)
    heat[10:30, 10:30] = 0.3
    heat[100:120, 100:120] = 0.8
    cal = TwoPointCalibration.from_rois(heat, (10, 10, 20, 20), 20.0, (100, 100, 20, 20), 80.0)
    assert cal.to_celsius(np.array([0.55]))[0] == pytest.approx(50.0)
    cal.to_yaml(tmp_path / 'tp.yaml')
    assert TwoPointCalibration.from_yaml(tmp_path / 'tp.yaml').gain == pytest.approx(cal.gain)
