#!/usr/bin/env python3
"""Prints one line per merged sweep: its size and how far its points lie from
the walls of the synthetic room (tests/synthetic.py) they were measured on."""

import sys
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
import synthetic as syn  # noqa: E402
from lumirion_vlp16.pointcloud import cloud_to_array  # noqa: E402


def main():
    rclpy.init()
    node = Node('sweep_monitor')

    def on_sweep(msg):
        arr = cloud_to_array(msg)
        xyz = np.stack([arr['x'], arr['y'], arr['z']], 1).astype(np.float64)
        off = np.abs(syn.surface_distance(xyz)) if len(xyz) else np.zeros(1)
        print(f'SWEEP points={len(xyz)} median_off_wall_cm={100 * np.median(off):.1f} '
              f'p95_cm={100 * np.percentile(off, 95):.1f}', flush=True)
    node.create_subscription(PointCloud2, '/scan/sweep', on_sweep, 2)
    rclpy.spin(node)


if __name__ == '__main__':
    main()
