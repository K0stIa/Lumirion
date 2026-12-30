#!/usr/bin/env python3
"""Offline VLP-16 scan: rosbag (MCAP) -> per-point deskewed, colorized PLY.

Reads VLP-16 packets (or /velodyne_points), the head encoder, Teensy camera
trigger records, the mono IMX296 and the thermal camera from one bag, deskews
every point with the head angle at its own firing time, projects the points
into the camera frames (z-buffer occlusion) and writes a binary PLY with
x y z intensity ring red green blue rgb_hits thermal temperature thermal_hits.

Examples:
    python3 tools/vlp16_bag_to_ply.py bags/scan_01 scan.ply
    python3 tools/vlp16_bag_to_ply.py bags/scan_01 scan.ply --estimate-thermal-offset
    python3 tools/vlp16_bag_to_ply.py bags/scan_01 sweeps.ply --sweep each --sweep-deg 180
    python3 tools/view_scan.py scan.ply          # T toggles grey/RGB <-> thermal

Needs: pip install numpy pyyaml mcap mcap-ros2-support  (no ROS installation needed)
"""

import argparse
import sys
from pathlib import Path

PKG = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'lumirion_vlp16'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from lumirion_vlp16.bag import BagTopics  # noqa: E402
from lumirion_vlp16.config import load_rig  # noqa: E402
from lumirion_vlp16.offline import OfflineOptions, bag_to_ply  # noqa: E402

DEFAULT_RIG = PKG / 'config' / 'rig_vlp16.yaml'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('bag', help='rosbag2 directory or .mcap file')
    ap.add_argument('out', help='output .ply (with --sweep each: name_sweepNNN.ply)')
    ap.add_argument('--rig', default=str(DEFAULT_RIG), help='rig YAML (default: %(default)s)')
    ap.add_argument('--no-mono', action='store_true', help='skip the mono/RGB camera')
    ap.add_argument('--no-thermal', action='store_true', help='skip the thermal camera')
    ap.add_argument('--sweep', default='all',
                    help="'all' (one merged cloud), 'each' (one PLY per sweep) or an index")
    ap.add_argument('--sweep-deg', type=float, help='head turn per sweep (rig default)')
    ap.add_argument('--voxel', type=float, help='voxel downsample size in m (rig default)')
    ap.add_argument('--estimate-thermal-offset', action='store_true',
                    help='grid-search the thermal capture latency (+-250 ms)')
    ap.add_argument('--thermal-offset', type=float, help='override thermal time offset (s)')
    ap.add_argument('--agc-compensate', dest='agc', action='store_true', default=None,
                    help='harmonise per-frame AGC gain/offset of the analog thermal core')
    ap.add_argument('--no-agc-compensate', dest='agc', action='store_false')
    ap.add_argument('--stamp-mode', default='auto',
                    choices=['auto', 'relative', 'last_packet', 'absolute'],
                    help='meaning of the PointCloud2 time field (only for /velodyne_points)')
    ap.add_argument('--start', type=float, help='skip data before this host time (s)')
    ap.add_argument('--end', type=float, help='skip data after this host time (s)')
    ap.add_argument('--joint-state-topic', default=BagTopics.joint_state)
    ap.add_argument('--packets-topic', default=BagTopics.packets)
    ap.add_argument('--points-topic', default=BagTopics.points)
    ap.add_argument('--trigger-topic', default=BagTopics.trigger)
    args = ap.parse_args(argv)

    rig = load_rig(args.rig)
    opts = OfflineOptions(
        use_mono=not args.no_mono,
        use_thermal=not args.no_thermal,
        sweep=args.sweep,
        sweep_deg=args.sweep_deg,
        voxel_m=args.voxel,
        estimate_thermal_offset=args.estimate_thermal_offset,
        thermal_offset_s=args.thermal_offset,
        agc_compensate=args.agc,
        stamp_mode=args.stamp_mode,
        t_start=args.start,
        t_end=args.end,
        topics=BagTopics(joint_state=args.joint_state_topic, trigger=args.trigger_topic,
                         packets=args.packets_topic, points=args.points_topic),
    )
    results = bag_to_ply(args.bag, rig, args.out, opts)
    return 0 if results else 1


if __name__ == '__main__':
    sys.exit(main())
