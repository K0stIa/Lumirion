"""End to end through a synthetic MCAP bag: VLP-16 packets + encoder + Teensy
triggers + mono frames -> tools' offline pipeline -> PLY."""

import numpy as np
import pytest
import yaml

from lumirion_vlp16.bag import image_from_msg, read_scan
from lumirion_vlp16.camera_model import CameraModel
from lumirion_vlp16.geometry import pose_from_config
from lumirion_vlp16.offline import OfflineOptions, bag_to_ply
from lumirion_vlp16.ply import read_ply

import synthetic as syn

mcap_writer = pytest.importorskip('mcap_ros2.writer')

T0 = 1000.0
SEP = '=' * 80 + '\n'
TIME = 'MSG: builtin_interfaces/Time\nint32 sec\nuint32 nanosec\n'
HEADER = 'MSG: std_msgs/Header\nbuiltin_interfaces/Time stamp\nstring frame_id\n'
DEFS = {
    'velodyne_msgs/msg/VelodyneScan': (
        'std_msgs/Header header\nVelodynePacket[] packets\n' + SEP + HEADER + SEP + TIME + SEP
        + 'MSG: velodyne_msgs/VelodynePacket\nbuiltin_interfaces/Time stamp\nuint8[1206] data\n'),
    'sensor_msgs/msg/JointState': (
        'std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\n'
        'float64[] effort\n' + SEP + HEADER + SEP + TIME),
    'sensor_msgs/msg/Image': (
        'std_msgs/Header header\nuint32 height\nuint32 width\nstring encoding\n'
        'uint8 is_bigendian\nuint32 step\nuint8[] data\n' + SEP + HEADER + SEP + TIME),
}


def stamp(t):
    sec = int(np.floor(t))
    return {'sec': sec, 'nanosec': int(round((t - sec) * 1e9)) % 1_000_000_000}


def header(t, frame='base'):
    return {'stamp': stamp(t), 'frame_id': frame}


def camera():
    K = np.array([[203.0, 0, 181.5], [0, 203.0, 135.5], [0, 0, 1]])
    return CameraModel(364, 272, K, [-0.22, 0.05, 0.0, 0.0, 0.0])


MONO_POSE = {'xyz': [0.0, 0.03, 0.11],
             'look': {'azimuth_deg': 90.0, 'elevation_deg': 10.0, 'roll_deg': 90.0}}


@pytest.fixture(scope='module')
def bag(tmp_path_factory):
    d = tmp_path_factory.mktemp('bag')
    motion = syn.HeadMotion(omega=np.deg2rad(40.0), amp=np.deg2rad(3.0))
    head = syn.head_model()
    packets, pkt_stamps = syn.generate_vlp16(4.6, motion, head, t0=T0)
    enc_t, enc_a = syn.encoder_samples(motion, -0.2, 5.0, t0=T0)
    cam = camera()
    T_head_cam = pose_from_config(MONO_POSE)

    t_grid = np.linspace(0.0, 4.4, 20000)
    ang = motion.angle(t_grid)
    cross = np.nonzero(np.diff(np.floor(np.rad2deg(ang) / 30.0)) != 0)[0]
    trig_t = T0 + t_grid[cross]
    trig_a = motion.angle(t_grid[cross])
    rng = np.random.default_rng(5)

    path = d / 'scan.mcap'
    with open(path, 'wb') as f:
        w = mcap_writer.Writer(f)
        sch = {k: w.register_msgdef(k, v) for k, v in DEFS.items()}
        msgs = []
        for i in range(0, len(packets), 75):
            pk = [{'stamp': stamp(s), 'data': p}
                  for p, s in zip(packets[i:i + 75], pkt_stamps[i:i + 75])]
            t_last = pkt_stamps[min(i + 74, len(packets) - 1)]
            msgs.append((t_last + 0.002, '/velodyne_packets', 'velodyne_msgs/msg/VelodyneScan',
                         {'header': header(t_last, 'velodyne'), 'packets': pk}))
        for t, a in zip(enc_t, enc_a):
            msgs.append((t + 0.001, '/rotating_platform/joint_state', 'sensor_msgs/msg/JointState',
                         {'header': header(t), 'name': ['platform'], 'position': [float(a)],
                          'velocity': [0.7], 'effort': []}))
        for k, (tt, aa) in enumerate(zip(trig_t, trig_a)):
            msgs.append((tt + 0.002, '/rotating_platform/camera_trigger',
                         'sensor_msgs/msg/JointState',
                         {'header': header(tt, f'seq={k};flags=0'), 'name': ['platform'],
                          'position': [float(aa)], 'velocity': [0.7], 'effort': [0.002]}))
            if k == 2:
                continue  # dropped frame
            img = syn.render(cam, head.T_base_head(aa) @ T_head_cam, syn.texture)
            img8 = np.clip(np.rint(img * 255), 0, 255).astype(np.uint8)
            ts = tt + 0.027 + rng.normal(0, 3e-4)
            msgs.append((ts + 0.01, '/camera_mono/image_raw', 'sensor_msgs/msg/Image',
                         {'header': header(ts, 'camera_mono'), 'height': cam.height,
                          'width': cam.width, 'encoding': 'mono8', 'is_bigendian': 0,
                          'step': cam.width, 'data': img8.tobytes()}))
        msgs.sort(key=lambda m: m[0])
        for log_t, topic, typ, msg in msgs:
            ns = int(log_t * 1e9)
            w.write_message(topic, sch[typ], msg, log_time=ns, publish_time=ns)
        w.finish()

    (d / 'mono.yaml').write_text(yaml.safe_dump(cam.to_dict()))
    rig = {
        '_dir': str(d),
        'head': {'invert_rotation': False, 'angle_offset_deg': 0.0},
        'lidar': {'T_head_lidar': syn.DEFAULT_MOUNT, 'time_offset_s': 0.0,
                  'min_range': 0.5, 'max_range': 100.0},
        'sweep': {'sweep_deg': 360.0, 'voxel_m': 0.015},
        'cameras': {'mono': {'kind': 'mono', 'topic': '/camera_mono/image_raw',
                             'intrinsics': 'mono.yaml', 'T_head_cam': MONO_POSE,
                             'triggered': True, 'zbuffer': {'bin_px': 3}},
                    'thermal': {'enabled': False}},
    }
    return path, rig, len(trig_t)


def test_read_scan(bag):
    path, rig, n_trig = bag
    scan = read_scan(path, {'mono': ('/camera_mono/image_raw', None)})
    assert len(scan.triggers.times) == n_trig
    assert len(scan.images['mono']) == n_trig - 1
    assert scan.images['mono'][0][1].dtype == np.uint8
    assert len(scan.lidar['xyz']) > 50000
    assert scan.encoder.covers(np.array([T0 + 1.0])).all()


def test_bag_to_ply_mono(bag, tmp_path):
    path, rig, n_trig = bag
    out = tmp_path / 'scan.ply'
    logs = []
    res = bag_to_ply(path, rig, out, OfflineOptions(), log=logs.append)
    assert len(res) == 1 and res[0].stats['mono']['matched'] == n_trig - 1
    ply = read_ply(out)
    xyz = np.stack([ply['x'], ply['y'], ply['z']], 1).astype(np.float64)
    # Geometry: deskewed points lie on the scene surfaces.
    assert np.median(np.abs(syn.surface_distance(xyz))) < 0.01
    seen = ply['rgb_hits'] > 0
    assert seen.mean() > 0.2
    assert np.array_equal(ply['red'], ply['blue'])
    sid = syn.surface_id(xyz)
    err = np.abs(ply['red'][seen] / 255.0 - syn.texture(xyz[seen], sid[seen]))
    assert np.median(err) < 0.03
    assert np.all(np.isnan(ply['thermal']))


def test_bag_sweeps(bag, tmp_path):
    path, rig, _ = bag
    out = tmp_path / 'scan.ply'
    res = bag_to_ply(path, rig, out, OfflineOptions(use_mono=False, sweep='each',
                                                    sweep_deg=90.0), log=lambda *_: None)
    assert len(res) >= 2
    assert all(r.path.exists() and 'sweep' in r.path.name for r in res)


class _Img:
    def __init__(self, enc, h, w, step, data, big=0):
        self.encoding, self.height, self.width, self.step = enc, h, w, step
        self.data, self.is_bigendian = data, big


def test_image_decoding():
    mono16 = np.arange(12, dtype='<u2').reshape(3, 4)
    assert np.array_equal(image_from_msg(_Img('mono16', 3, 4, 8, mono16.tobytes())), mono16)
    bgr = np.zeros((2, 2, 3), np.uint8)
    bgr[..., 0] = 200
    assert image_from_msg(_Img('bgr8', 2, 2, 6, bgr.tobytes()))[0, 0, 2] == 200
    padded = np.zeros((2, 8), np.uint8)
    padded[:, :3] = 7
    assert image_from_msg(_Img('mono8', 2, 3, 8, padded.tobytes())).shape == (2, 3)
    yuyv = np.array([[128, 128, 128, 128]], np.uint8)  # grey pixel pair
    rgb = image_from_msg(_Img('yuyv', 1, 2, 4, yuyv.tobytes()))
    assert rgb.shape == (1, 2, 3) and np.all(rgb == 128)
