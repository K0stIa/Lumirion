"""Map Teensy device time to host time.

Each sample gives ``host_rx - device_t = offset + latency`` with latency >= 0, so
the lower envelope of that difference tracks the true offset. The Teensy
crystal drifts by tens of ppm, so the envelope is a line, not a constant: the
minimum of each ``bucket_s`` bucket is kept for ``window_s`` and a line is fitted
through those minima. Until there are enough buckets the plain minimum is used.
"""

from __future__ import annotations

from collections import deque
from typing import Deque, Optional, Tuple


class ClockSync:
    def __init__(self, window_s: float = 30.0, bucket_s: float = 1.0, min_buckets: int = 4,
                 max_ppm: float = 500.0):
        self.window_s = window_s
        self.bucket_s = bucket_s
        self.min_buckets = min_buckets
        self.max_slope = max_ppm * 1e-6
        self.reset()

    def reset(self) -> None:
        self._buckets: Deque[Tuple[float, float]] = deque()  # (device_t, min diff)
        self._cur: Optional[Tuple[int, float, float]] = None  # (bucket idx, device_t, diff)
        self._fit: Optional[Tuple[float, float, float]] = None  # (t0, offset at t0, slope)

    @property
    def ready(self) -> bool:
        return self._fit is not None

    def add(self, device_t: float, host_t: float) -> None:
        diff = host_t - device_t
        idx = int(device_t // self.bucket_s)
        if self._cur is None or idx != self._cur[0]:
            if self._cur is not None:
                self._buckets.append((self._cur[1], self._cur[2]))
            self._cur = (idx, device_t, diff)
            while self._buckets and device_t - self._buckets[0][0] > self.window_s:
                self._buckets.popleft()
        elif diff < self._cur[2]:
            self._cur = (idx, device_t, diff)
        self._refit()

    def _refit(self) -> None:
        pts = list(self._buckets)
        if self._cur is not None:
            pts.append((self._cur[1], self._cur[2]))
        if len(pts) < self.min_buckets:
            t, d = min(pts, key=lambda p: p[1])
            self._fit = (t, d, 0.0)
            return
        t0 = pts[-1][0]
        n = len(pts)
        mt = sum(p[0] - t0 for p in pts) / n
        md = sum(p[1] for p in pts) / n
        sxx = sum((p[0] - t0 - mt) ** 2 for p in pts)
        slope = 0.0
        if sxx > 0:
            slope = sum((p[0] - t0 - mt) * (p[1] - md) for p in pts) / sxx
            slope = max(-self.max_slope, min(self.max_slope, slope))
        # Shift the line down so it sits on the lower envelope of the minima.
        shift = min(p[1] - (md + slope * (p[0] - t0 - mt)) for p in pts)
        self._fit = (t0, md + slope * (0.0 - mt) + shift, slope)

    def offset(self, device_t: float) -> float:
        if self._fit is None:
            raise RuntimeError('ClockSync has no samples')
        t0, d0, slope = self._fit
        return d0 + slope * (device_t - t0)

    def to_host(self, device_t: float) -> float:
        return device_t + self.offset(device_t)
