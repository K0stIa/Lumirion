#!/usr/bin/env python3
"""A VLP-16 that sees the synthetic room of tests/synthetic.py from wherever the
head currently is. It reads the head angle the host software reports on
/rotating_platform/joint_state and sends real VLP-16 data packets over UDP, so
the Velodyne driver and everything after it run unchanged."""

import socket
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import synthetic as syn  # noqa: E402
from lumirion_vlp16 import velodyne as vlp  # noqa: E402
from lumirion_vlp16.config import load_rig  # noqa: E402
from lumirion_vlp16.deskew import HeadModel  # noqa: E402

CHUNK_PACKETS = 75  # about one lidar revolution, 0.1 s


class HeadTrack:
    """theta(t) extrapolated from the last reported angle and speed."""

    def __init__(self, head):
        self.head, self.t, self.angle, self.rate = head, 0.0, 0.0, 0.0

    def update(self, t, angle, rate):
        self.t, self.angle, self.rate = t, angle, rate

    def at(self, t0):
        track = self

        class Motion:
            def angle(self, t):
                enc = track.angle + track.rate * (t0 + np.asarray(t) - track.t)
                return track.head.head_angle(enc)
        return Motion()


def main():
    rig_file, port = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 2368
    head = HeadModel.from_config(load_rig(rig_file))
    rclpy.init()
    node = Node('synthetic_lidar')
    track = HeadTrack(head)

    def on_joint(msg):
        rate = msg.velocity[0] if msg.velocity else 0.0
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        track.update(stamp, msg.position[0], rate)
    node.create_subscription(JointState, '/rotating_platform/joint_state', on_joint, 200)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    pkt_dt = vlp.BLOCKS * vlp.BLOCK_US * 1e-6
    chunk_dt = CHUNK_PACKETS * pkt_dt
    start = time.time()
    k = 0
    while rclpy.ok():
        t_chunk = start + k * chunk_dt
        while time.time() < t_chunk + chunk_dt:   # send a chunk once it is in the past
            rclpy.spin_once(node, timeout_sec=0.005)
        packets, _ = syn.generate_vlp16(chunk_dt + 1e-9, track.at(t_chunk), head, t0=t_chunk,
                                        device_epoch_us=int((t_chunk - start) * 1e6))
        for p in packets:
            sock.sendto(p, ('127.0.0.1', port))
        k += 1


if __name__ == '__main__':
    main()
