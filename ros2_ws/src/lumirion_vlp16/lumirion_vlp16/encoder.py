"""Head-angle time series (from /rotating_platform/joint_state or a bag)."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class EncoderTrack:
    """Continuous head angle sampled over time.

    ``times`` are seconds on the host clock (the same clock the lidar driver
    stamps packets with), ``angles`` are radians.  Wrapped input
    (0..2pi) is unwrapped on construction; already-continuous input from
    ``joint_state.position[0]`` passes through unchanged.
    """

    times: np.ndarray
    angles: np.ndarray

    def __post_init__(self):
        t = np.asarray(self.times, dtype=np.float64)
        a = np.asarray(self.angles, dtype=np.float64)
        if t.shape != a.shape or t.ndim != 1:
            raise ValueError('times and angles must be equal-length 1-D arrays')
        if len(t) < 2:
            raise ValueError('need at least two encoder samples')
        order = np.argsort(t, kind='stable')
        t, a = t[order], a[order]
        keep = np.concatenate([[True], np.diff(t) > 0])
        self.times = t[keep]
        self.angles = np.unwrap(a[keep])

    @property
    def start(self) -> float:
        return float(self.times[0])

    @property
    def end(self) -> float:
        return float(self.times[-1])

    def covers(self, t) -> np.ndarray:
        t = np.asarray(t, dtype=np.float64)
        return (t >= self.times[0]) & (t <= self.times[-1])

    def angle_at(self, t) -> np.ndarray:
        """Linearly interpolated angle; clamps outside the sampled range."""
        return np.interp(np.asarray(t, dtype=np.float64), self.times, self.angles)

    def velocity_at(self, t) -> np.ndarray:
        """Angular velocity in rad/s from central differences."""
        vel = np.gradient(self.angles, self.times)
        return np.interp(np.asarray(t, dtype=np.float64), self.times, vel)

    def slice(self, t0: float, t1: float) -> 'EncoderTrack':
        m = (self.times >= t0) & (self.times <= t1)
        return EncoderTrack(self.times[m], self.angles[m])
