"""Projection, occlusion and colorization on a synthetic scene."""

import numpy as np
import pytest

from lumirion_vlp16 import velodyne as vlp
from lumirion_vlp16.camera_model import CameraModel
from lumirion_vlp16.colorize import CameraFrame, ZBufferParams, colorize
from lumirion_vlp16.config import CameraSetup
from lumirion_vlp16.encoder import EncoderTrack
from lumirion_vlp16.geometry import look_rotation, make_T, pose_from_config
from lumirion_vlp16.pipeline import (TriggerRecords, build_thermal_frames,
                                     build_triggered_frames, colorize_scan, deskew_scan,
                                     estimate_thermal_offset, preprocess_thermal,
                                     select_points)
from lumirion_vlp16.ply import read_ply, write_ply
from lumirion_vlp16.thermal import (IRONBOW, TwoPointCalibration, agc_compensate,
                                    heat_colormap, image_to_heat)

import synthetic as syn

T0 = 1000.0


def mono_camera():
    # IMX296 at quarter resolution with a barrel-distorting lens.
    K = np.array([[203.0, 0, 181.5], [0, 203.0, 135.5], [0, 0, 1]])
    return CameraModel(364, 272, K, [-0.22, 0.05, 0.0, 0.0, 0.0])


def thermal_camera():
    return CameraModel.from_fov(160, 120, 56.0)


def test_projection_matches_rays():
    cam = mono_camera()
    rays = cam.pixel_rays(step=7).reshape(-1, 3)
    u, v, z, ok = cam.project(rays * 3.0)
    vv, uu = np.mgrid[0:cam.height:7, 0:cam.width:7]
    assert ok.all()
    assert np.max(np.abs(u - uu.ravel())) < 1e-3
    assert np.max(np.abs(v - vv.ravel())) < 1e-3
    behind = cam.project(np.array([[0.0, 0.0, -1.0], [50.0, 0.0, 1.0]]))[3]
    assert not behind.any()   # behind the camera / far outside the lens model


def test_zbuffer_occlusion():
    """Wall points hidden behind the box must not take the box's colour."""
    cam = CameraModel.from_fov(320, 240, 70.0)
    T_base_cam = make_T(look_rotation(0.0, 0.0, 0.0), [0.0, 0.0, 0.0])   # looking along +X
    img = syn.render(cam, T_base_cam, syn.texture)
    # Far wall (x = 6) behind the box, plus the box's front face, both sampled
    # more densely than the z-buffer bins.
    wy, wz = np.meshgrid(np.arange(-3.0, 3.0, 0.03), np.arange(-1.5, 2.0, 0.03))
    wall = np.column_stack([np.full(wy.size, syn.ROOM_MAX[0]), wy.ravel(), wz.ravel()])
    by, bz = np.meshgrid(np.arange(-0.6, 0.6, 0.01), np.arange(-1.5, 0.4, 0.01))
    front = np.column_stack([np.full(by.size, syn.BOX_MIN[0]), by.ravel(), bz.ravel()])
    pts = np.concatenate([wall, front])
    frame = CameraFrame(0.0, img, cam, T_base_cam, head_angle=0.0)
    head = syn.head_model()
    sid = syn.surface_id(pts)
    _, hit_id = syn.raycast(np.zeros((1, 3)), pts / np.linalg.norm(pts, axis=1)[:, None])
    hidden = (sid == syn.ID_ROOM) & (hit_id == syn.ID_BOX)
    assert hidden.sum() > 200

    on = colorize(pts, [frame], head, ZBufferParams(bin_px=4))
    off = colorize(pts, [frame], head, ZBufferParams(enabled=False))
    assert (on.hits[hidden] == 0).mean() > 0.97
    assert (off.hits[hidden] > 0).mean() > 0.97
    assert np.nanmean(off.values[hidden, 0]) > 0.9           # box colour leaked
    vis = (on.hits > 0) & (sid != syn.ID_BOX)
    err = np.abs(on.values[vis, 0] - syn.texture(pts[vis], sid[vis]))
    assert np.median(err) < 0.02


@pytest.fixture(scope='module')
def scene():
    motion = syn.HeadMotion(omega=np.deg2rad(40.0), amp=np.deg2rad(3.0))
    head = syn.head_model()
    packets, stamps = syn.generate_vlp16(4.6, motion, head, t0=T0)
    et, ea = syn.encoder_samples(motion, -0.2, 5.0, t0=T0)
    enc = EncoderTrack(et, ea)
    lidar = vlp.decode_scan(packets, stamps)
    lidar['time'] -= 3e-4
    pts = select_points(deskew_scan(lidar, enc, head, min_range=0.5), voxel=0.015)
    return motion, head, enc, pts


def test_mono_trigger_colorization_end_to_end(scene):
    """Triggered mono frames -> grey in red=green=blue, matching the texture."""
    motion, head, enc, pts = scene
    cam = mono_camera()
    T_head_cam = pose_from_config({'xyz': [0.0, 0.03, 0.11],
                                   'look': {'azimuth_deg': 90.0, 'elevation_deg': 10.0,
                                            'roll_deg': 90.0}})
    setup = CameraSetup('mono', cam, T_head_cam, '/camera_mono/image_raw', kind='mono',
                        triggered=True, zbuffer=ZBufferParams(bin_px=3))
    # Teensy fires every 30 deg of head angle; frames arrive 23 ms later (+jitter),
    # a couple are dropped and an extra trigger fires before the stream started.
    t_grid = np.linspace(0.0, 4.4, 20000)
    ang = motion.angle(t_grid)
    cross = np.nonzero(np.diff(np.floor(np.rad2deg(ang) / 30.0)) != 0)[0]
    trig_t = T0 + t_grid[cross]
    trig_a = motion.angle(t_grid[cross])
    rng = np.random.default_rng(7)
    images = []
    for k, (tt, aa) in enumerate(zip(trig_t, trig_a)):
        if k in (0, 3):
            continue
        img = syn.render(cam, head.T_base_head(aa) @ T_head_cam, syn.texture)
        img8 = np.clip(np.rint(img * 255 + rng.normal(0, 1.0, img.shape)), 0, 255).astype(np.uint8)
        images.append((tt + 0.023 + rng.normal(0, 3e-4), img8))
    # Trigger angles are recorded in encoder units (identity head model here).
    triggers = TriggerRecords(trig_t, trig_a)
    frames, stats = build_triggered_frames(setup, images, triggers, enc, head)
    assert stats['matched'] == len(images)
    assert stats['offset_s'] == pytest.approx(0.023, abs=1e-3)
    assert all(abs(f.head_angle - trig_a[f.meta['trigger']]) < 1e-12 for f in frames)

    fields = colorize_scan(pts, head, mono=(setup, frames))
    seen = fields['rgb_hits'] > 0
    assert seen.mean() > 0.2      # camera VFOV does not reach zenith / nadir
    assert np.array_equal(fields['red'], fields['green'])
    assert np.array_equal(fields['red'], fields['blue'])
    sid = syn.surface_id(pts['xyz'])
    truth = syn.texture(pts['xyz'], sid)
    err = np.abs(fields['red'][seen] / 255.0 - truth[seen])
    assert np.median(err) < 0.02
    assert np.percentile(err, 90) < 0.06


def test_rgb_camera_path(scene):
    """CAM-IMX296Color-GS path: colour images fill red/green/blue separately."""
    motion, head, enc, pts = scene
    cam = mono_camera()
    T_head_cam = pose_from_config({'xyz': [0, 0.03, 0.11],
                                   'look': {'azimuth_deg': 90.0, 'elevation_deg': 0.0}})
    setup = CameraSetup('rgb', cam, T_head_cam, '/camera/image_raw', kind='rgb',
                        zbuffer=ZBufferParams(bin_px=3))

    def shade(p, sid):
        return syn.texture(p, sid)
    t = T0 + 1.0
    a = float(enc.angle_at(t))
    grey = syn.render(cam, head.T_base_head(a) @ T_head_cam, shade)
    rgb = np.stack([grey, 1.0 - grey, np.full_like(grey, 0.25)], axis=-1)
    frames, _ = build_triggered_frames(setup, [(t, (rgb * 255).astype(np.uint8))],
                                       TriggerRecords(np.array([t]), np.array([a])), enc, head)
    fields = colorize_scan(pts, head, mono=(setup, frames))
    seen = fields['rgb_hits'] > 0
    assert seen.sum() > 1000
    s = fields['red'][seen].astype(int) + fields['green'][seen].astype(int)
    assert np.median(np.abs(s - 255)) <= 3
    assert np.all(np.abs(fields['blue'][seen].astype(int) - 64) <= 2)


def thermal_video(motion, head, T_head_cam, cam, latency, duration=4.4, fps=25.0, seed=11):
    """Ironbow false-colour frames, stamped ``latency`` late."""
    rng = np.random.default_rng(seed)
    out = []
    for t in np.arange(0.05, duration, 1.0 / fps):
        a = motion.angle(t)
        h = syn.render(cam, head.T_base_head(a) @ T_head_cam, syn.heat)
        idx = np.clip(np.rint(h * 255), 0, 255).astype(int)
        img = (IRONBOW[idx] * 255 + rng.normal(0, 1.5, idx.shape + (3,)))
        out.append((T0 + t + latency, np.clip(img, 0, 255).astype(np.uint8)))
    return out


def test_thermal_palette_offset_and_calibration(scene):
    motion, head, enc, pts = scene
    cam = thermal_camera()
    T_head_cam = pose_from_config({'xyz': [0.035, 0.03, 0.11],
                                   'look': {'azimuth_deg': 90.0, 'elevation_deg': 5.0,
                                            'roll_deg': 90.0}})
    setup = CameraSetup('thermal', cam, T_head_cam, '/thermal/image_raw', kind='thermal',
                        time_offset_s=0.0, zbuffer=ZBufferParams(bin_px=2, abs_tol=0.08),
                        extra={'palette': 'ironbow', 'deinterlace': 'none',
                               'drop_frozen': False})
    video = thermal_video(motion, head, T_head_cam, cam, latency=0.08)
    heat_imgs, model = preprocess_thermal(setup, video)
    assert len(heat_imgs) == len(video)

    best, offs, scores = estimate_thermal_offset(pts['xyz'], setup, heat_imgs, model, enc, head,
                                                 offsets=np.arange(-0.16, 0.0001, 0.02),
                                                 max_points=60_000)
    assert best == pytest.approx(-0.08, abs=0.021)
    assert scores.min() < 0.5 * scores.max()

    setup.time_offset_s = best
    frames = build_thermal_frames(setup, heat_imgs, model, enc, head)
    calib = TwoPointCalibration(heat_1=0.25, temp_1=18.0, heat_2=0.95, temp_2=60.0)
    fields = colorize_scan(pts, head, thermal=(setup, frames), thermal_calib=calib)
    seen = fields['thermal_hits'] > 0
    sid = syn.surface_id(pts['xyz'])
    truth = syn.heat(pts['xyz'], sid)
    err = np.abs(fields['thermal'][seen] - truth[seen])
    assert np.median(err) < 0.03
    sphere = seen & (sid == syn.ID_SPHERE)
    assert sphere.sum() > 50
    assert np.median(fields['temperature'][sphere]) == pytest.approx(60.0, abs=3.0)
    assert np.isnan(fields['temperature'][~seen]).all()


def test_two_point_from_rois_and_palettes():
    heat = np.zeros((100, 100), np.float32)
    heat[10:20, 10:20] = 0.2
    heat[60:70, 60:70] = 0.8
    cal = TwoPointCalibration.from_rois(heat, (10, 10, 10, 10), 0.0, (60, 60, 10, 10), 50.0)
    assert cal.to_celsius(0.5) == pytest.approx(25.0)
    grey = np.arange(256, dtype=np.uint8)[None, :].repeat(4, 0)
    assert image_to_heat(grey, 'white_hot')[0, 200] == pytest.approx(200 / 255, abs=1e-6)
    assert image_to_heat(grey, 'black_hot')[0, 200] == pytest.approx(55 / 255, abs=1e-6)
    iron = (IRONBOW[np.arange(256)] * 255).astype(np.uint8)[None]
    inv = image_to_heat(iron, 'ironbow')[0]
    assert np.median(np.abs(inv - np.arange(256) / 255)) < 0.02
    cols = heat_colormap(np.array([0.0, 1.0, np.nan]), 0.0, 1.0)
    assert cols[0].sum() < 0.1 and cols[1].sum() > 2.0 and np.allclose(cols[2], 0.35)


def test_agc_compensation_makes_frames_agree():
    rng = np.random.default_rng(3)
    n_pts, n_frames = 3000, 12
    truth = rng.uniform(0.2, 0.9, n_pts)
    gains = rng.uniform(0.6, 1.4, n_frames)
    gains[0] = 1.0
    offsets = rng.uniform(-0.15, 0.15, n_frames)
    offsets[0] = 0.0
    samples = []
    for k in range(n_frames):
        # Overlapping windows of points, like consecutive frames on a turning head.
        idx = np.arange(k * 200, k * 200 + 900) % n_pts
        vals = (truth[idx] - offsets[k]) / gains[k] + rng.normal(0, 0.003, len(idx))
        samples.append((idx, vals, np.ones(len(idx))))

    def spread(a, b):
        acc = [[] for _ in range(n_pts)]
        for k, (idx, vals, _) in enumerate(samples):
            for i, v in zip(idx, a[k] * vals + b[k]):
                acc[i].append(v)
        return np.mean([np.std(x) for x in acc if len(x) > 1])
    a, b = agc_compensate(samples, n_pts, ref_frame=0)
    before = spread(np.ones(n_frames), np.zeros(n_frames))
    after = spread(a, b)
    assert after < before / 5
    for k, (idx, vals, _) in enumerate(samples):
        assert np.median(np.abs(a[k] * vals + b[k] - truth[idx])) < 0.02


def test_ply_roundtrip(tmp_path):
    fields = {'x': np.array([0.0, 1.0], np.float32), 'y': np.array([2.0, 3.0], np.float32),
              'z': np.array([4.0, 5.0], np.float32), 'red': np.array([1, 255], np.uint8),
              'green': np.array([2, 0], np.uint8), 'blue': np.array([3, 9], np.uint8),
              'thermal': np.array([0.5, np.nan], np.float32),
              'rgb_hits': np.array([1, 0], np.uint16)}
    for binary in (True, False):
        p = write_ply(tmp_path / f'a{binary}.ply', fields, binary=binary)
        back = read_ply(p)
        assert list(back) == list(fields)
        for k in fields:
            assert np.allclose(back[k], fields[k], equal_nan=True)
