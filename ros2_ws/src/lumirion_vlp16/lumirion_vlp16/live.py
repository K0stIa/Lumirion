"""ROS-free core of the live deskew node: buffers encoder samples and lidar
clouds, deskews each cloud once the encoder covers all of its points, and
closes a merged cloud every ``sweep_deg`` of head rotation.

The open sweep holds at most ``max_sweep_points`` points. When it fills up
before the head has turned ``sweep_deg`` it is published early, or discarded
if the head has not moved, so memory stays bounded at any head speed."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from .deskew import HeadModel, cloud_point_times, deskew_points
from .encoder import EncoderTrack
from .pointcloud import range_mask, voxel_downsample_indices, xyz_of


@dataclass
class DeskewedCloud:
    stamp: float
    xyz: np.ndarray        # base frame
    time: np.ndarray       # absolute s
    theta: np.ndarray      # head angle per point, rad
    intensity: np.ndarray
    ring: np.ndarray


@dataclass
class Sweep:
    index: int
    start_time: float
    end_time: float
    start_angle: float
    end_angle: float
    xyz: np.ndarray
    time: np.ndarray
    intensity: np.ndarray
    ring: np.ndarray


@dataclass
class LiveStats:
    clouds_in: int = 0
    clouds_out: int = 0
    dropped_no_encoder: int = 0
    dropped_stale: int = 0
    sweeps: int = 0
    sweeps_cut_short: int = 0
    idle_points_dropped: int = 0


# An open sweep that has turned less than this (a few encoder counts) may
# belong to a parked head.
IDLE_TURN_RAD = np.deg2rad(0.25)


@dataclass
class LiveDeskewer:
    head: HeadModel
    time_offset: float = 0.0
    min_range: float = 0.0
    max_range: float = np.inf
    sweep_deg: float = 360.0
    voxel_m: float = 0.0
    stamp_mode: str = 'auto'
    buffer_s: float = 30.0
    max_wait_s: float = 1.0
    max_sweep_points: int = 10_000_000   # about 0.5 GB of open sweep
    # A sweep that has not started turning keeps only this much of its past, so
    # the turn that follows has the whole cap. Scans slower than IDLE_TURN_RAD
    # per idle_keep_s (0.04 rpm) lose the start of each sweep.
    idle_keep_s: float = 1.0
    stats: LiveStats = field(default_factory=LiveStats)

    def __post_init__(self):
        self.reset()

    def reset(self) -> None:
        """Drop all buffered encoder samples, clouds and the open sweep."""
        self._enc_t: deque = deque()
        self._enc_a: deque = deque()
        self._pending: deque = deque()   # (arr, stamp, receipt)
        self._acc: list = []             # DeskewedCloud parts of the open sweep
        self._sweep_start: float | None = None
        self._last_theta: float | None = None
        self._sweep_index = 0

    # -- input ----------------------------------------------------------------
    def add_encoder(self, t: float, angle: float) -> None:
        if self._enc_t and t < self._enc_t[-1] - self.max_wait_s:
            self.reset()  # time jumped back: bag restarted/looped or clock reset
        if self._enc_t and t <= self._enc_t[-1]:
            return
        self._enc_t.append(float(t))
        self._enc_a.append(float(angle))
        while self._enc_t and self._enc_t[-1] - self._enc_t[0] > self.buffer_s:
            self._enc_t.popleft()
            self._enc_a.popleft()

    def add_cloud(self, arr: np.ndarray, stamp: float, receipt: float | None = None) -> None:
        self.stats.clouds_in += 1
        self._pending.append((arr, float(stamp), receipt))

    @property
    def open_sweep_points(self) -> int:
        """Points buffered in the sweep that is still being collected."""
        return sum(len(p.xyz) for p in self._acc)

    def latest_angle(self) -> tuple[float, float] | None:
        """(time, head angle) of the newest encoder sample."""
        if not self._enc_t:
            return None
        return self._enc_t[-1], float(self.head.head_angle(self._enc_a[-1]))

    # -- processing -----------------------------------------------------------
    def process(self, now: float | None = None):
        """Returns (deskewed clouds, completed sweeps) ready since the last call."""
        out, sweeps = [], []
        while self._pending:
            arr, stamp, receipt = self._pending[0]
            if len(self._enc_t) < 2:
                if now is not None and now - stamp > self.max_wait_s:
                    self._pending.popleft()
                    self.stats.dropped_no_encoder += 1
                    continue
                break
            t = cloud_point_times(arr, stamp, self.stamp_mode, receipt) + self.time_offset
            t_hi = float(np.max(t)) if len(t) else stamp
            t_lo = float(np.min(t)) if len(t) else stamp
            if t_lo < self._enc_t[0]:
                self._pending.popleft()
                self.stats.dropped_stale += 1
                continue
            if t_hi > self._enc_t[-1]:
                if now is not None and now - t_hi > self.max_wait_s:
                    self._pending.popleft()
                    self.stats.dropped_no_encoder += 1
                    continue
                break  # wait for encoder samples past the end of this cloud
            self._pending.popleft()
            cloud = self._deskew(arr, t, stamp)
            if cloud is None:
                continue
            self.stats.clouds_out += 1
            out.append(cloud)
            sweeps.extend(self._accumulate(cloud))
        return out, sweeps

    def _track(self) -> EncoderTrack:
        return EncoderTrack(np.fromiter(self._enc_t, float), np.fromiter(self._enc_a, float))

    def _deskew(self, arr, t, stamp) -> DeskewedCloud | None:
        xyz = xyz_of(arr)
        keep = range_mask(xyz, self.min_range, self.max_range)
        if not keep.any():
            return None
        enc = self._track()
        pts, theta, _ = deskew_points(xyz[keep], t[keep], enc, self.head, 0.0)
        names = arr.dtype.names
        n = int(keep.sum())
        inten = (arr['intensity'][keep].astype(np.float32) if 'intensity' in names
                 else np.zeros(n, np.float32))
        ring = arr['ring'][keep].astype(np.uint16) if 'ring' in names else np.zeros(n, np.uint16)
        return DeskewedCloud(stamp, pts, t[keep] - self.time_offset, theta, inten, ring)

    def _accumulate(self, c: DeskewedCloud) -> list[Sweep]:
        if self.sweep_deg <= 0:
            return []
        done = []
        order = np.argsort(c.time, kind='stable')
        theta = c.theta[order]
        if self._sweep_start is None:
            self._sweep_start = float(theta[0])
        span = np.deg2rad(self.sweep_deg)
        progress = np.abs(theta - self._sweep_start)
        cut = np.nonzero(progress >= span)[0]
        while len(cut):
            k = int(cut[0])
            self._acc.append(_take(c, order[:k]))
            done.append(self._close(float(theta[k - 1]) if k else self._last_theta))
            order, theta = order[k:], theta[k:]
            self._sweep_start = float(theta[0])
            progress = np.abs(theta - self._sweep_start)
            cut = np.nonzero(progress >= span)[0]
        self._acc.append(_take(c, order))
        if len(theta):
            self._last_theta = float(theta[-1])
        if abs(self._last_theta - self._sweep_start) < IDLE_TURN_RAD:
            self._drop_idle_points()
        elif self.open_sweep_points > self.max_sweep_points:
            done.append(self._close(self._last_theta))
            self.stats.sweeps_cut_short += 1
            self._sweep_start = None
        return done

    def _drop_idle_points(self) -> None:
        newest = self._acc[-1].time.max() if len(self._acc[-1].time) else None
        points = self.open_sweep_points
        while len(self._acc) > 1:
            part = self._acc[0]
            stale = newest is not None and (not len(part.time)
                                            or newest - part.time.max() > self.idle_keep_s)
            if not stale and points <= self.max_sweep_points:
                break
            self._acc.pop(0)
            points -= len(part.xyz)
            self.stats.idle_points_dropped += len(part.xyz)

    def _close(self, end_angle: float) -> Sweep:
        parts = [p for p in self._acc if len(p.xyz)]
        self._acc = []
        xyz = np.concatenate([p.xyz for p in parts]) if parts else np.zeros((0, 3))
        time = np.concatenate([p.time for p in parts]) if parts else np.zeros(0)
        inten = np.concatenate([p.intensity for p in parts]) if parts else np.zeros(0, np.float32)
        ring = np.concatenate([p.ring for p in parts]) if parts else np.zeros(0, np.uint16)
        if self.voxel_m > 0 and len(xyz):
            idx = voxel_downsample_indices(xyz, self.voxel_m)
            xyz, time, inten, ring = xyz[idx], time[idx], inten[idx], ring[idx]
        sw = Sweep(self._sweep_index, float(time.min()) if len(time) else 0.0,
                   float(time.max()) if len(time) else 0.0, float(self._sweep_start),
                   end_angle, xyz, time, inten, ring)
        self._sweep_index += 1
        self.stats.sweeps += 1
        return sw


def _take(c: DeskewedCloud, idx: np.ndarray) -> DeskewedCloud:
    return DeskewedCloud(c.stamp, c.xyz[idx], c.time[idx], c.theta[idx], c.intensity[idx],
                         c.ring[idx])
