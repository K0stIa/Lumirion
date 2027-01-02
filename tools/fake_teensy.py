#!/usr/bin/env python3
"""Simulated vlp16-head Teensy on a pseudo-terminal, for testing the host side
(encoder_node, launch files, recording) without hardware.

    python3 tools/fake_teensy.py            # prints e.g. /dev/pts/5
    ros2 run encoder_bridge encoder_node --ros-args -p serial_port:=/dev/pts/5
    ros2 topic pub --once /motor_cmd std_msgs/String "{data: 't30'}"
    ros2 topic pub --once /motor_cmd std_msgs/String "{data: 'r'}"

Speaks the firmware protocol ($E encoder frames at 200 Hz, $T trigger records,
'#' status lines) and accepts the same commands (x r m s + - v i t e k z h w ?).
Index mode is simulated as instant moves. Like the firmware, it stops the head
after 3 s without a command line (heartbeat 'w', 'w0' turns that off).
"""

import argparse
import os
import pty
import select
import sys
import time
import tty
from pathlib import Path

PKG = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'encoder_bridge'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from encoder_bridge.teensy_protocol import make_frame  # noqa: E402


class FakeHead:
    def __init__(self, scan_rpm=2.0, fast_rpm=10.0, accel=2.0):
        self.scan_rpm, self.fast_rpm, self.accel = scan_rpm, fast_rpm, accel
        self.angle = 0.0          # deg
        self.rpm = 0.0
        self.target = 0.0
        self.spacing = 0.0
        self.phase = 0.0
        self.exposure_us = 2000
        self.keepalive_ms = 0
        self.period = 0.005
        self.seq = 0
        self.last_cell = None
        self.link_timeout_ms = 3000
        self.last_heard = time.monotonic()
        self.last_fire = -1e9
        self.index = None         # (step, dwell, next_time)

    def command(self, line, out):
        line = line.strip()
        if not line:
            return
        self.last_heard = time.monotonic()
        op, rest = line[0], line[1:]
        nums = [float(v) for v in rest.replace(' ', '').split(',') if v] if rest else []
        if op == 'x':
            self.target = self.rpm = 0.0
            self.index = None
            out('# STOPPED')
        elif op == 'r':
            self.target, self.index = self.scan_rpm, None
        elif op in 'ms':
            self.target, self.index = self.fast_rpm, None
        elif op in '+-':
            self.target += 0.5 if op == '+' else -0.5
        elif op == 'v' and nums:
            self.target, self.index = nums[0], None
        elif op == 'i' and nums:
            self.target = self.rpm = 0.0
            self.index = [nums[0], (nums[1] if len(nums) > 1 else 1000) / 1000.0, 0.0]
        elif op == 't' and nums:
            self.spacing = nums[0]
            self.phase = nums[1] if len(nums) > 1 else 0.0
            self.last_cell = None
            out(f'# TRIGGER spacing {self.spacing:.3f} deg phase {self.phase:.3f} deg')
        elif op == 'e' and nums:
            self.exposure_us = int(nums[0])
        elif op == 'k' and nums:
            self.keepalive_ms = int(nums[0])
        elif op == 'z':
            self.angle = 0.0
            self.last_cell = None
        elif op == 'h' and nums:
            self.period = 1.0 / nums[0]
        elif op == 'w':
            if nums:
                self.link_timeout_ms = int(nums[0])
                out(f'# LINK timeout {self.link_timeout_ms} ms')
            return
        elif op == '?':
            out(f'# CFG spacing={self.spacing} exposure_us={self.exposure_us} (simulator)')
        else:
            out(f"# ERR bad command '{line}'")
            return
        out(f'# OK {line}')

    def fire(self, t_us, flags, out):
        rate = self.rpm * 6.0
        mid = self.angle + rate * self.exposure_us * 0.5e-6
        out(make_frame(f'T,{self.seq},{t_us},{self.exposure_us},{self.angle:.4f},'
                       f'{mid:.4f},{flags}').strip())
        self.seq += 1
        self.last_fire = t_us * 1e-6

    def step(self, dt, t_us, out):
        t = t_us * 1e-6
        moving = self.index is not None or self.target != 0.0
        if moving and self.link_timeout_ms and \
                time.monotonic() - self.last_heard > self.link_timeout_ms * 1e-3:
            self.target = self.rpm = 0.0
            self.index = None
            out(f'# LINK no command for {self.link_timeout_ms} ms, motor disabled '
                '(w0 turns this off)')
        if self.index is not None:
            step, dwell, nxt = self.index
            if t >= nxt:
                self.angle += step
                self.fire(t_us + 150000, 1, out)
                self.index[2] = t + dwell + 0.3
        else:
            d = self.target - self.rpm
            self.rpm += max(-self.accel * dt, min(self.accel * dt, d))
            self.angle += self.rpm * 6.0 * dt
        if self.spacing > 0 and self.index is None:
            cell = int((self.angle - self.phase) // self.spacing)
            if self.last_cell is not None and cell != self.last_cell and \
                    t - self.last_fire >= self.exposure_us * 1e-6 + 0.02:
                self.fire(t_us, 0, out)
            self.last_cell = cell
        if self.keepalive_ms and t - self.last_fire > self.keepalive_ms * 1e-3:
            self.fire(t_us, 2, out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--link', help='also create this symlink to the pty (e.g. /tmp/ttyTeensy)')
    ap.add_argument('--autostart', help="commands to run at start, e.g. 't30;r'")
    args = ap.parse_args(argv)

    master, slave = pty.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)  # drop output while no one has the port open
    name = os.ttyname(slave)
    if args.link:
        try:
            os.unlink(args.link)
        except FileNotFoundError:
            pass
        os.symlink(name, args.link)
    print(name, flush=True)

    def out(s):
        try:
            os.write(master, (s + '\n').encode())
        except OSError:
            pass

    head = FakeHead()
    for c in (args.autostart or '').split(';'):
        if c:
            head.command(c, out)
    t0 = time.monotonic()
    last = t0
    next_status = t0
    buf = b''
    while True:
        r, _, _ = select.select([master], [], [], head.period)
        if r:
            try:
                buf += os.read(master, 1024)
            except OSError:
                buf = b''
            while b'\n' in buf:
                line, _, buf = buf.partition(b'\n')
                head.command(line.decode(errors='ignore'), out)
        now = time.monotonic()
        t_us = int((now - t0) * 1e6) + 1_000_000
        head.step(now - last, t_us, out)
        last = now
        out(make_frame(f'E,{t_us},{head.angle:.4f},{head.rpm:.3f}').strip())
        if now >= next_status:
            out(f'# SIM angle {head.angle:.2f} rpm {head.rpm:.2f} trig {head.seq}')
            next_status = now + 1.0


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
