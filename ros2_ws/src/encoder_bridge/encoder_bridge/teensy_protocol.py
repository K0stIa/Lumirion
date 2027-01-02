"""Teensy serial frames (ROS-free so it can be unit-tested).

Frames are ``$<payload>*HH`` with ``HH`` the XOR of the payload bytes.

* legacy (firmware/teensy-foc):  ``$<t_ms>,<angle_deg>,<rpm>*HH``
* encoder (firmware/vlp16-head): ``$E,<t_us>,<angle_deg>,<rpm>*HH``
* trigger (firmware/vlp16-head):
  ``$T,<seq>,<t_start_us>,<exposure_us>,<angle_start_deg>,<angle_mid_deg>,<flags>*HH``

Angles are the continuous (unwrapped) head angle in degrees.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass
from typing import Optional, Tuple, Union

TRIGGER_FLAGS = {0: 'crossing', 1: 'index', 2: 'keepalive', 3: 'manual'}


@dataclass(frozen=True)
class EncoderSample:
    t_device_s: float
    angle_deg: float
    rpm: float
    legacy: bool = False


@dataclass(frozen=True)
class TriggerSample:
    seq: int
    t_start_device_s: float
    exposure_s: float
    angle_start_deg: float
    angle_mid_deg: float
    flags: int

    @property
    def t_mid_device_s(self) -> float:
        return self.t_start_device_s + 0.5 * self.exposure_s

    @property
    def kind(self) -> str:
        return TRIGGER_FLAGS.get(self.flags, 'unknown')


Frame = Union[EncoderSample, TriggerSample]


def checksum(payload: str) -> int:
    cs = 0
    for b in payload.encode('ascii', errors='ignore'):
        cs ^= b
    return cs


def make_frame(payload: str) -> str:
    return f'${payload}*{checksum(payload):02X}\n'


def split_frame(line: str) -> Tuple[Optional[list], Optional[str]]:
    """Validates framing and checksum. Returns (fields, error)."""
    line = line.strip()
    if not line.startswith('$') or '*' not in line:
        return None, 'invalid_format'
    payload, _, cs = line[1:].partition('*')
    cs = cs.strip()
    if len(cs) < 2:
        return None, 'checksum_too_short'
    try:
        rx = int(cs[:2], 16)
    except ValueError:
        return None, 'checksum_invalid_hex'
    calc = checksum(payload)
    if calc != rx:
        return None, f'checksum_mismatch(calc={calc:02x},rx={rx:02x})'
    return payload.split(','), None


def parse_line(line: str) -> Tuple[Optional[Frame], Optional[str]]:
    """Parses one serial line into an EncoderSample or TriggerSample."""
    fields, err = split_frame(line)
    if fields is None:
        return None, err
    try:
        if fields[0] == 'E':
            if len(fields) != 4:
                return None, f'wrong_field_count({len(fields)})'
            return EncoderSample(int(fields[1]) * 1e-6, float(fields[2]), float(fields[3])), None
        if fields[0] == 'T':
            if len(fields) != 7:
                return None, f'wrong_field_count({len(fields)})'
            return TriggerSample(
                seq=int(fields[1]),
                t_start_device_s=int(fields[2]) * 1e-6,
                exposure_s=int(fields[3]) * 1e-6,
                angle_start_deg=float(fields[4]),
                angle_mid_deg=float(fields[5]),
                flags=int(fields[6]),
            ), None
        if len(fields) == 3:
            return EncoderSample(int(fields[0]) * 1e-3, float(fields[1]), float(fields[2]),
                                 legacy=True), None
        return None, f'wrong_field_count({len(fields)})'
    except ValueError:
        return None, 'parse_error'


def trigger_rate_rad_s(trig: TriggerSample) -> float:
    """Head rate during the exposure (the firmware extrapolates angle_mid with it)."""
    if trig.exposure_s <= 0:
        return 0.0
    return math.radians(trig.angle_mid_deg - trig.angle_start_deg) / (0.5 * trig.exposure_s)


_COMMAND_RE = re.compile(
    r'^(?:[xrms+\-fz?w]'
    r'|[vekphw]\s*-?\d+(?:\.\d+)?'
    r'|[it]\s*\d+(?:\.\d+)?(?:\s*,\s*-?\d+(?:\.\d+)?)?)$'
)


STOP_COMMAND = 'x'
HEARTBEAT_COMMAND = 'w'   # no-op that feeds the head firmware's link watchdog


def is_stop(cmd: str) -> bool:
    """True for commands that leave the head stopped ('x', 'v0')."""
    cmd = cmd.strip()
    return cmd == STOP_COMMAND or bool(re.match(r'^v\s*-?0+(?:\.0+)?$', cmd))


def valid_command(cmd: str) -> bool:
    """True for commands the head firmware (and, for x/r/m/s/+/-, the legacy one) accepts."""
    return bool(_COMMAND_RE.match(cmd.strip()))
