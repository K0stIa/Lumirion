"""Read a scanner rosbag (MCAP) into a :class:`~.pipeline.ScanData`.

Works without a ROS installation: messages are decoded with ``mcap_ros2`` from
the schemas stored in the bag.  Accepts a single ``.mcap`` file or a rosbag2
directory.

Topics (defaults match ``vlp16_scanner.launch.py``):

* encoder: ``/rotating_platform/joint_state`` (stamped, continuous rad);
  falls back to ``/rotating_platform/angle`` (Float64 deg, bag log time).
* lidar: ``/velodyne_packets`` (velodyne_msgs/VelodyneScan, preferred: exact
  per-firing timing from the device clock) or ``/velodyne_points``.
* triggers: ``/rotating_platform/camera_trigger`` (JointState, see encoder_node).
* cameras: ``sensor_msgs/Image`` or ``CompressedImage`` topics from the rig.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import numpy as np

from .deskew import cloud_point_times
from .encoder import EncoderTrack
from .pipeline import ScanData, TriggerRecords
from .pointcloud import cloud_to_array, xyz_of
from .velodyne import decode_scan

try:
    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory
except ImportError:  # pragma: no cover - reported when a bag is actually read
    make_reader = None
try:
    import cv2  # only needed for CompressedImage topics
except ImportError:  # pragma: no cover
    cv2 = None


@dataclass
class BagTopics:
    joint_state: str = '/rotating_platform/joint_state'
    angle: str = '/rotating_platform/angle'
    trigger: str = '/rotating_platform/camera_trigger'
    packets: str = '/velodyne_packets'
    points: str = '/velodyne_points'


def bag_files(path) -> list[Path]:
    p = Path(path)
    if p.is_dir():
        files = sorted(p.glob('*.mcap'))
        if not files:
            raise FileNotFoundError(f'no .mcap files in {p}')
        return files
    return [p]


def iter_messages(path, topics) -> Iterator[tuple[str, object, float]]:
    """Yields (topic, decoded message, log time in s) in log-time order per file."""
    if make_reader is None:
        raise ImportError('reading bags needs: pip install mcap mcap-ros2-support')
    for f in bag_files(path):
        with open(f, 'rb') as fh:
            reader = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, channel, message, msg in reader.iter_decoded_messages(topics=list(topics)):
                yield channel.topic, msg, message.log_time * 1e-9


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _yuv422_to_rgb(buf: np.ndarray, h: int, w: int, order: str) -> np.ndarray:
    a = buf[: h * w * 2].reshape(h, w // 2, 4).astype(np.float32)
    if order == 'yuyv':
        y0, u, y1, v = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    else:  # uyvy
        u, y0, v, y1 = a[..., 0], a[..., 1], a[..., 2], a[..., 3]
    y = np.stack([y0, y1], axis=-1).reshape(h, w)
    u = np.repeat(u, 2, axis=1) - 128.0
    v = np.repeat(v, 2, axis=1) - 128.0
    rgb = np.stack([y + 1.402 * v, y - 0.344136 * u - 0.714136 * v, y + 1.772 * u], axis=-1)
    return np.clip(rgb, 0, 255).astype(np.uint8)


def image_from_msg(msg) -> np.ndarray:
    """sensor_msgs/Image or CompressedImage -> HxW (mono) or HxWx3 RGB array."""
    if hasattr(msg, 'format') and not hasattr(msg, 'encoding'):
        if cv2 is None:
            raise ImportError('compressed image topics need opencv-python')
        img = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            raise ValueError(f'cannot decode compressed image ({msg.format})')
        return img[..., ::-1].copy() if img.ndim == 3 else img
    enc = msg.encoding.lower()
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    big = bool(getattr(msg, 'is_bigendian', 0))
    if enc in ('mono8', '8uc1', 'r8', 'y8'):
        return buf.reshape(h, step)[:, :w].copy()
    if enc in ('mono16', '16uc1', 'y10', 'y16'):
        dt = np.dtype('>u2' if big else '<u2')
        img = np.frombuffer(bytes(msg.data), dtype=dt).reshape(h, step // 2)[:, :w]
        return img.astype(np.uint16)
    if enc in ('rgb8', 'bgr8', '8uc3'):
        img = buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return img[..., ::-1].copy() if enc == 'bgr8' else img.copy()
    if enc in ('rgba8', 'bgra8'):
        img = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)[..., :3]
        return img[..., ::-1].copy() if enc == 'bgra8' else img.copy()
    if enc in ('yuyv', 'yuv422_yuy2'):
        return _yuv422_to_rgb(buf.reshape(h, step)[:, : w * 2].ravel(), h, w, 'yuyv')
    if enc in ('uyvy', 'yuv422'):
        return _yuv422_to_rgb(buf.reshape(h, step)[:, : w * 2].ravel(), h, w, 'uyvy')
    raise ValueError(f'unsupported image encoding {msg.encoding!r}')


def read_scan(path, cameras: dict | None = None, topics: BagTopics | None = None,
              stamp_mode: str = 'auto', min_range: float = 0.4, max_range: float = 130.0,
              t_start: float | None = None, t_end: float | None = None) -> ScanData:
    """Load encoder, lidar, triggers and camera images.

    ``cameras`` maps a camera name to ``(topic, reducer)``; ``reducer(img)``
    (optional) runs on each decoded frame and may return None to drop it — use
    it to shrink thermal video while reading.  Time limits apply to message
    stamps (host clock).
    """
    topics = topics or BagTopics()
    cameras = cameras or {}
    cam_by_topic = {t: (name, red) for name, (t, red) in cameras.items()}
    wanted = {topics.joint_state, topics.angle, topics.trigger, topics.packets, topics.points}
    wanted |= set(cam_by_topic)

    def in_range(t):
        return (t_start is None or t >= t_start) and (t_end is None or t <= t_end)

    js_t, js_a, ang_t, ang_a = [], [], [], []
    tr_t, tr_a, tr_e = [], [], []
    pkt_data, pkt_stamp = [], []
    clouds = []
    images = {name: [] for name in cameras}
    for topic, msg, log_t in iter_messages(path, wanted):
        if topic == topics.joint_state:
            if msg.position:
                js_t.append(stamp_s(msg.header))
                js_a.append(msg.position[0])
        elif topic == topics.angle:
            ang_t.append(log_t)
            ang_a.append(np.deg2rad(msg.data))
        elif topic == topics.trigger:
            t = stamp_s(msg.header)
            if msg.position and in_range(t):
                tr_t.append(t)
                tr_a.append(msg.position[0])
                tr_e.append(msg.effort[0] if msg.effort else 0.0)
        elif topic == topics.packets:
            for p in msg.packets:
                t = stamp_s(p)
                if in_range(t):
                    pkt_data.append(bytes(p.data))
                    pkt_stamp.append(t)
        elif topic == topics.points:
            t = stamp_s(msg.header)
            if in_range(t):
                arr = cloud_to_array(msg)
                clouds.append((arr, t, log_t))
        elif topic in cam_by_topic:
            t = stamp_s(msg.header)
            if not in_range(t):
                continue
            name, reducer = cam_by_topic[topic]
            img = image_from_msg(msg)
            if reducer is not None:
                img = reducer(img)
                if img is None:
                    continue
            images[name].append((t, img))

    if js_t:
        encoder = EncoderTrack(np.array(js_t), np.array(js_a))
    elif ang_t:
        encoder = EncoderTrack(np.array(ang_t), np.array(ang_a))
    else:
        raise ValueError(f'no encoder data on {topics.joint_state} or {topics.angle}')

    if pkt_data:
        lidar = decode_scan(pkt_data, pkt_stamp, min_range=min_range, max_range=max_range)
    elif clouds:
        lidar = _clouds_to_lidar(clouds, stamp_mode, min_range, max_range)
    else:
        raise ValueError(f'no lidar data on {topics.packets} or {topics.points}')

    triggers = TriggerRecords(np.array(tr_t), np.array(tr_a), np.array(tr_e))
    return ScanData(encoder=encoder, lidar=lidar, triggers=triggers, images=images)


def _clouds_to_lidar(clouds, stamp_mode, min_range, max_range) -> dict:
    xyz, t, inten, ring = [], [], [], []
    for arr, stamp, receipt in clouds:
        p = xyz_of(arr)
        r = np.linalg.norm(p, axis=1)
        ok = np.isfinite(r) & (r >= min_range) & (r <= max_range)
        times = cloud_point_times(arr, stamp, stamp_mode, receipt=receipt)
        xyz.append(p[ok])
        t.append(times[ok])
        names = arr.dtype.names
        inten.append(arr['intensity'][ok].astype(np.float32) if 'intensity' in names
                     else np.zeros(ok.sum(), np.float32))
        ring.append(arr['ring'][ok].astype(np.uint16) if 'ring' in names
                    else np.zeros(ok.sum(), np.uint16))
    return {'xyz': np.concatenate(xyz), 'time': np.concatenate(t),
            'intensity': np.concatenate(inten), 'ring': np.concatenate(ring)}
