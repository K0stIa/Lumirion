"""Velodyne VLP-16 packet decoding (and encoding, for synthetic tests).

Packet layout (VLP-16 user manual, "Data Packet Format"): 1206-byte UDP payload,
12 data blocks of 100 bytes, then a 4-byte timestamp (microseconds past the top
of the hour, time of the first firing in the packet) and two factory bytes
(return mode, product id).

Each block: flag 0xFFEE, azimuth (uint16, 0.01 deg), then 32 channel records of
(distance uint16 in 2 mm units, reflectivity uint8).  Records 0-15 are the first
firing sequence, 16-31 the second firing sequence of the same 16 lasers.

Timing (single return): firing sequences are 55.296 us apart, lasers within a
sequence 2.304 us apart, so a block spans 110.592 us.  In dual-return mode
blocks come in pairs (same firings, two returns).

Output coordinates follow the ROS velodyne_pointcloud convention:
``x = R cos(w) cos(a)``, ``y = -R cos(w) sin(a)``, ``z = R sin(w)`` with ``a`` the
azimuth (clockwise seen from above) and ``w`` the laser elevation.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

PACKET_SIZE = 1206
BLOCKS = 12
BLOCK_SIZE = 100
CHANNELS = 32
LASERS = 16
FIRING_US = 55.296
CHANNEL_US = 2.304
BLOCK_US = 2 * FIRING_US
DISTANCE_RES_M = 0.002
UPPER_BANK = 0xEEFF  # bytes FF EE read little-endian

RETURN_STRONGEST = 0x37
RETURN_LAST = 0x38
RETURN_DUAL = 0x39
PRODUCT_VLP16 = 0x22

# Laser id -> elevation (deg) and vertical offset (m), VLP-16 manual table 9-1.
VLP16_ELEVATION_DEG = np.array(
    [-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15], dtype=np.float64)
VLP16_VERT_OFFSET_M = np.array(
    [11.2, -0.7, 9.7, -2.2, 8.1, -3.7, 6.6, -5.1,
     5.1, -6.6, 3.7, -8.1, 2.2, -9.7, 0.7, -11.2], dtype=np.float64) * 1e-3
# velodyne_pointcloud's "ring": lasers re-numbered bottom (0) to top (15).
VLP16_RING = np.argsort(np.argsort(VLP16_ELEVATION_DEG)).astype(np.uint16)

_BLOCK_DTYPE = np.dtype([
    ('flag', '<u2'),
    ('azimuth', '<u2'),
    ('records', [('distance', '<u2'), ('reflectivity', 'u1')], (CHANNELS,)),
])
_PACKET_DTYPE = np.dtype([
    ('blocks', _BLOCK_DTYPE, (BLOCKS,)),
    ('timestamp', '<u4'),
    ('return_mode', 'u1'),
    ('product_id', 'u1'),
])
assert _PACKET_DTYPE.itemsize == PACKET_SIZE


def laser_direction(azimuth_deg, laser) -> np.ndarray:
    """Unit ray directions (N,3) in the velodyne frame."""
    a = np.deg2rad(np.asarray(azimuth_deg, dtype=np.float64))
    w = np.deg2rad(VLP16_ELEVATION_DEG[np.asarray(laser)])
    cw = np.cos(w)
    return np.stack([cw * np.cos(a), -cw * np.sin(a), np.sin(w)], axis=-1)


def laser_origin(laser, use_vert_offset: bool = True) -> np.ndarray:
    laser = np.asarray(laser)
    out = np.zeros(laser.shape + (3,))
    if use_vert_offset:
        out[..., 2] = VLP16_VERT_OFFSET_M[laser]
    return out


def _channel_layout(return_mode: int):
    """Per (block, channel) firing time (us from packet start) and laser id."""
    b = np.arange(BLOCKS)[:, None]
    c = np.arange(CHANNELS)[None, :]
    seq = c // LASERS
    laser = c % LASERS
    firing_block = b // 2 if return_mode == RETURN_DUAL else b
    t_us = firing_block * BLOCK_US + seq * FIRING_US + laser * CHANNEL_US
    return t_us.astype(np.float64), np.broadcast_to(laser, (BLOCKS, CHANNELS))


def _interpolated_azimuth(az_deg: np.ndarray, return_mode: int) -> np.ndarray:
    """Azimuth of every record, interpolated from the block azimuths."""
    step = 2 if return_mode == RETURN_DUAL else 1
    firing_az = az_deg[::step]
    diff = np.diff(firing_az)
    diff = (diff + 180.0) % 360.0 - 180.0
    if len(diff) == 0:
        diff = np.array([0.0])
    diff = np.concatenate([diff, diff[-1:]])
    per_block = np.repeat(diff, step)[:BLOCKS]
    t_us, _ = _channel_layout(return_mode)
    t_in_block = t_us - (np.arange(BLOCKS)[:, None] // step) * BLOCK_US
    az = az_deg[:, None] + per_block[:, None] * t_in_block / BLOCK_US
    return np.mod(az, 360.0)


@dataclass
class DecodedPacket:
    xyz: np.ndarray            # (M,3) float64 velodyne frame
    intensity: np.ndarray      # (M,) uint8
    ring: np.ndarray           # (M,) uint16, 0 = lowest laser (velodyne_pointcloud convention)
    t_offset_us: np.ndarray    # (M,) firing time relative to packet timestamp
    azimuth_deg: np.ndarray    # (M,)
    device_time_us: int        # microseconds past the hour
    return_mode: int


def decode_packet(data, min_range: float = 0.4, max_range: float = 130.0,
                  use_vert_offset: bool = True) -> DecodedPacket:
    buf = bytes(data)
    if len(buf) != PACKET_SIZE:
        raise ValueError(f'expected {PACKET_SIZE}-byte VLP-16 packet, got {len(buf)}')
    pkt = np.frombuffer(buf, dtype=_PACKET_DTYPE)[0]
    blocks = pkt['blocks']
    if not np.all(blocks['flag'] == UPPER_BANK):
        raise ValueError('bad block flag (not a VLP-16 data packet?)')
    mode = int(pkt['return_mode'])
    az_deg = blocks['azimuth'].astype(np.float64) / 100.0
    t_us, laser = _channel_layout(mode)
    az_all = _interpolated_azimuth(az_deg, mode)
    dist = blocks['records']['distance'].astype(np.float64) * DISTANCE_RES_M
    refl = blocks['records']['reflectivity']

    valid = (dist >= min_range) & (dist <= max_range)
    d = dist[valid]
    lz = laser[valid]
    dirs = laser_direction(az_all[valid], lz)
    xyz = dirs * d[:, None] + laser_origin(lz, use_vert_offset)
    return DecodedPacket(
        xyz=xyz,
        intensity=refl[valid].astype(np.uint8),
        ring=VLP16_RING[lz],
        t_offset_us=t_us[valid],
        azimuth_deg=az_all[valid],
        device_time_us=int(pkt['timestamp']),
        return_mode=mode,
    )


def encode_packet(block_azimuth_deg, distance_m, reflectivity=None, device_time_us: int = 0,
                  return_mode: int = RETURN_STRONGEST) -> bytes:
    """Build a VLP-16 packet. ``distance_m`` is (12,32); 0 means no return."""
    pkt = np.zeros(1, dtype=_PACKET_DTYPE)[0]
    blocks = pkt['blocks']
    blocks['flag'] = UPPER_BANK
    az = np.mod(np.asarray(block_azimuth_deg, dtype=np.float64), 360.0)
    blocks['azimuth'] = np.rint(az * 100.0).astype(np.uint16) % 36000
    d = np.asarray(distance_m, dtype=np.float64)
    raw = np.clip(np.rint(d / DISTANCE_RES_M), 0, 65535).astype(np.uint16)
    blocks['records']['distance'] = raw
    if reflectivity is not None:
        blocks['records']['reflectivity'] = np.asarray(reflectivity, dtype=np.uint8)
    pkt['timestamp'] = np.uint32(int(device_time_us) % 3_600_000_000)
    pkt['return_mode'] = return_mode
    pkt['product_id'] = PRODUCT_VLP16
    return pkt.tobytes()


def packet_firing_layout(block_azimuth_deg, return_mode: int = RETURN_STRONGEST):
    """(t_offset_us, laser, azimuth_deg) for every record of a packet, each (12,32).

    Used by the synthetic generator so the encoder and decoder share one model.
    """
    az = np.mod(np.asarray(block_azimuth_deg, dtype=np.float64), 360.0)
    az_q = np.rint(az * 100.0) / 100.0
    t_us, laser = _channel_layout(return_mode)
    return t_us, np.array(laser), _interpolated_azimuth(az_q, return_mode)


class DeviceClockMapper:
    """Map the VLP-16's microseconds-past-the-hour onto the host clock.

    Packet host stamps carry network/scheduling jitter; the device clock is
    clean but wraps every hour and has an unknown epoch.  We unwrap it and fit
    ``host = device + offset`` using the *lower envelope* of
    ``host_stamp - device_time`` (the least-delayed packets), which is robust to
    queueing delays.  ``window_s`` bounds the envelope so slow drift between the
    lidar oscillator and the host clock is followed.
    """

    HOUR_US = 3_600_000_000

    def __init__(self, window_s: float = 5.0):
        self.window_s = window_s

    def unwrap(self, device_us: np.ndarray) -> np.ndarray:
        d = np.asarray(device_us, dtype=np.float64)
        jumps = np.diff(d) < -self.HOUR_US / 2
        wraps = np.concatenate([[0], np.cumsum(jumps)])
        return d + wraps * self.HOUR_US

    def fit(self, device_us: np.ndarray, host_s: np.ndarray) -> np.ndarray:
        """Return host-clock seconds for each packet's device timestamp."""
        dev_s = self.unwrap(device_us) * 1e-6
        host_s = np.asarray(host_s, dtype=np.float64)
        off = host_s - dev_s
        n = len(off)
        if n == 0:
            return dev_s
        order = np.argsort(dev_s)
        dev_sorted = dev_s[order]
        off_sorted = off[order]
        env = np.empty(n)
        lo = 0
        hi = 0
        half = self.window_s / 2
        # Sliding-window minimum (two pointers + monotonic deque).
        dq: list[int] = []
        head = 0
        for i in range(n):
            while hi < n and dev_sorted[hi] <= dev_sorted[i] + half:
                while len(dq) > head and off_sorted[dq[-1]] >= off_sorted[hi]:
                    dq.pop()
                dq.append(hi)
                hi += 1
            while dev_sorted[lo] < dev_sorted[i] - half:
                lo += 1
            while dq[head] < lo:
                head += 1
            env[i] = off_sorted[dq[head]]
        mapped = np.empty(n)
        mapped[order] = dev_sorted + env
        return mapped


def decode_scan(packets, host_stamps, min_range: float = 0.4, max_range: float = 130.0,
                use_device_clock: bool = True, use_vert_offset: bool = True,
                clock_window_s: float = 5.0):
    """Decode a list of packets into arrays with absolute (host-clock) point time.

    ``host_stamps`` are the per-packet receive stamps (``VelodynePacket.stamp``).
    With ``use_device_clock`` the jitter-free device timestamps are mapped onto
    the host clock; otherwise the host stamp is treated as the first firing
    time of the packet.
    """
    decoded = [decode_packet(p, min_range, max_range, use_vert_offset) for p in packets]
    host = np.asarray(host_stamps, dtype=np.float64)
    if use_device_clock and decoded:
        dev = np.array([d.device_time_us for d in decoded], dtype=np.float64)
        start = DeviceClockMapper(clock_window_s).fit(dev, host)
    else:
        start = host
    xyz, inten, ring, t, az = [], [], [], [], []
    for d, t0 in zip(decoded, start):
        xyz.append(d.xyz)
        inten.append(d.intensity)
        ring.append(d.ring)
        t.append(t0 + d.t_offset_us * 1e-6)
        az.append(d.azimuth_deg)
    if not xyz:
        empty = np.zeros(0)
        return {'xyz': np.zeros((0, 3)), 'intensity': empty.astype(np.uint8),
                'ring': empty.astype(np.uint16), 'time': empty, 'azimuth': empty}
    return {
        'xyz': np.concatenate(xyz),
        'intensity': np.concatenate(inten),
        'ring': np.concatenate(ring),
        'time': np.concatenate(t),
        'azimuth': np.concatenate(az),
    }
