#!/usr/bin/env python3
"""Checkerboard calibration for the scanner cameras.

Intrinsics (writes a ROS camera_info YAML the rig file points to):

    # IMX296 mono, frames from a bag (hold the board still, 15-25 poses, cover the corners)
    python3 tools/calibrate_camera.py intrinsics --bag calib_mono --topic /camera_mono/image_raw \\
        --board 9x6 --square 0.025 -o ros2_ws/src/lumirion_vlp16/config/camera_mono_imx296.yaml

    # thermal core, heated / foil board, PNGs grabbed from the USB capture
    python3 tools/calibrate_camera.py intrinsics --images 'thermal_calib/*.png' --board 7x5 \\
        --square 0.04 --deinterlace field0 --resize 256x192 --upscale 3 --invert \\
        -o ros2_ws/src/lumirion_vlp16/config/camera_thermal_cvbs.yaml

Mono <-> thermal extrinsics (board visible in both, e.g. heated board with holes):

    python3 tools/calibrate_camera.py stereo --bag calib_pair \\
        --topic-a /camera_mono/image_raw --topic-b /thermal/image_raw \\
        --intrinsics-a .../camera_mono_imx296.yaml --intrinsics-b .../camera_thermal_cvbs.yaml \\
        --b-deinterlace field0 --b-resize 256x192 --b-upscale 3 --board 7x5 --square 0.04

The stereo result is printed as a rig snippet (cameras.thermal.T_ref_cam with
reference: mono).
"""

import argparse
import glob
import sys
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'lumirion_vlp16'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from lumirion_vlp16.bag import image_from_msg, iter_messages, stamp_s  # noqa: E402
from lumirion_vlp16.calib import (Board, calibrate_intrinsics, find_corners,  # noqa: E402
                                  stereo_extrinsics, to_gray_u8)
from lumirion_vlp16.camera_model import CameraModel  # noqa: E402
from lumirion_vlp16.geometry import matrix_to_quat, pose_to_config  # noqa: E402
from lumirion_vlp16.thermal import deinterlace_field  # noqa: E402

try:
    import cv2
except ImportError:
    sys.exit('needs OpenCV: pip install opencv-python (or sudo apt install python3-opencv)')


def parse_size(s):
    if not s:
        return None
    w, h = s.lower().split('x')
    return int(w), int(h)


def prepare(img, invert, deinterlace, resize):
    g = to_gray_u8(img)
    if deinterlace and deinterlace.startswith('field'):
        g = deinterlace_field(g, int(deinterlace[-1]))
        g = np.asarray(g, dtype=np.uint8)
    if resize:
        g = cv2.resize(g, resize, interpolation=cv2.INTER_AREA)
    return 255 - g if invert else g


def load_images(pattern):
    files = sorted(glob.glob(pattern))
    if not files:
        sys.exit(f'no images match {pattern}')
    for f in files:
        img = cv2.imread(f, cv2.IMREAD_UNCHANGED)
        if img is None:
            continue
        yield Path(f).stem, (img[..., ::-1] if img.ndim == 3 else img)


def bag_images(bag, topic, every):
    k = 0
    for _, msg, _ in iter_messages(bag, [topic]):
        if k % every == 0:
            yield stamp_s(msg.header), image_from_msg(msg)
        k += 1


def cmd_intrinsics(args):
    board = Board.parse(args.board, args.square)
    resize = parse_size(args.resize)
    src = (load_images(args.images) if args.images
           else bag_images(args.bag, args.topic, args.every))
    views, size, last = [], None, None
    for key, img in src:
        g = prepare(img, args.invert, args.deinterlace, resize)
        size = (g.shape[1], g.shape[0])
        c = find_corners(g, board, args.upscale)
        if c is None:
            continue
        if last is not None and np.median(np.abs(c - last)) < args.min_motion_px:
            continue  # same pose as the previous accepted view
        views.append(c)
        last = c
        print(f'board found in {key} ({len(views)} views)')
        if len(views) >= args.max_views:
            break
    if size is None:
        sys.exit('no images read')
    res = calibrate_intrinsics(views, size, board, args.model, reject_px=args.reject_px)
    print(f'RMS reprojection error: {res.rms:.3f} px over {len(res.used)} views')
    print('per-view RMS:', np.round(res.per_view, 3).tolist())
    print('K =\n', np.round(res.model.K, 3))
    print('dist =', np.round(res.model.dist, 5).tolist())
    d = res.model.to_dict(args.name)
    out = Path(args.output)
    out.write_text('# ' + ' '.join(sys.argv) + f'\n# rms_px: {res.rms:.4f}\n'
                   + yaml.safe_dump(d, sort_keys=False))
    print(f'wrote {out}')


def paired_bag_views(args, board, resize_b):
    a_frames = list(bag_images(args.bag, args.topic_a, 1))
    b_frames = list(bag_images(args.bag, args.topic_b, 1))
    if not a_frames or not b_frames:
        sys.exit('no frames on one of the topics')
    tb = np.array([t for t, _ in b_frames])
    va, vb, last = [], [], None
    for ta, ia in a_frames[::args.every]:
        j = int(np.argmin(np.abs(tb - ta)))
        if abs(tb[j] - ta) > args.max_dt:
            continue
        ca = find_corners(prepare(ia, False, None, None), board)
        if ca is None or (last is not None and np.median(np.abs(ca - last)) < args.min_motion_px):
            continue
        gb = prepare(b_frames[j][1], args.b_invert, args.b_deinterlace, resize_b)
        cb = find_corners(gb, board, args.b_upscale)
        if cb is None:
            continue
        va.append(ca)
        vb.append(cb)
        last = ca
        print(f'pair {len(va)}: dt {1000 * (tb[j] - ta):.0f} ms')
    return va, vb


def paired_image_views(args, board, resize_b):
    a = dict(load_images(args.images_a))
    b = dict(load_images(args.images_b))
    va, vb = [], []
    for key in sorted(set(a) & set(b)):
        ca = find_corners(prepare(a[key], False, None, None), board)
        cb = find_corners(prepare(b[key], args.b_invert, args.b_deinterlace, resize_b), board,
                          args.b_upscale)
        if ca is not None and cb is not None:
            va.append(ca)
            vb.append(cb)
            print(f'pair {key}')
    return va, vb


def cmd_stereo(args):
    board = Board.parse(args.board, args.square)
    resize_b = parse_size(args.b_resize)
    cam_a = CameraModel.from_yaml(args.intrinsics_a)
    cam_b = CameraModel.from_yaml(args.intrinsics_b)
    va, vb = (paired_bag_views(args, board, resize_b) if args.bag
              else paired_image_views(args, board, resize_b))
    res = stereo_extrinsics(va, vb, cam_a, cam_b, board)
    T = res.T_a_b
    q = matrix_to_quat(T[:3, :3])
    print(f'{res.pairs} pairs, RMS {res.rms * cam_a.K[0, 0]:.2f} px (in camera A pixels)')
    cfg = pose_to_config(T)
    print('\n# rig_vlp16.yaml, cameras.thermal:')
    print('    reference: mono')
    print(f'    T_ref_cam: {{xyz: [{", ".join(f"{v:.4f}" for v in cfg["xyz"])}], '
          f'rpy_deg: [{", ".join(f"{v:.3f}" for v in cfg["rpy_deg"])}]}}')
    print(f'# quaternion xyzw: [{", ".join(f"{v:.6f}" for v in q)}]')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split('\n\n', 1)[1])
    sub = ap.add_subparsers(dest='cmd', required=True)

    def common(p):
        p.add_argument('--board', default='9x6', help='inner corners COLSxROWS')
        p.add_argument('--square', type=float, default=0.025, help='square size in m')
        p.add_argument('--bag', help='rosbag2 dir or .mcap')
        p.add_argument('--every', type=int, default=5, help='use every Nth frame from a bag')
        p.add_argument('--min-motion-px', type=float, default=8.0,
                       help='skip views that barely moved since the last accepted one')

    pi = sub.add_parser('intrinsics', help='single camera intrinsics')
    common(pi)
    pi.add_argument('--images', help="glob, e.g. 'calib/*.png'")
    pi.add_argument('--topic', help='image topic in --bag')
    pi.add_argument('--invert', action='store_true', help='invert grey (thermal boards)')
    pi.add_argument('--deinterlace', help='field0 / field1 (analog CVBS capture)')
    pi.add_argument('--resize', help='WxH working resolution, e.g. 256x192')
    pi.add_argument('--upscale', type=int, default=1, help='upscale for corner search')
    pi.add_argument('--model', default='plumb_bob',
                    choices=['plumb_bob', 'rational_polynomial', 'equidistant'])
    pi.add_argument('--max-views', type=int, default=40)
    pi.add_argument('--reject-px', type=float, default=1.0)
    pi.add_argument('--name', default='camera')
    pi.add_argument('-o', '--output', required=True)

    ps = sub.add_parser('stereo', help='pose of camera B (thermal) in camera A (mono)')
    common(ps)
    ps.add_argument('--topic-a')
    ps.add_argument('--topic-b')
    ps.add_argument('--images-a', help='glob; pairs are matched by file name')
    ps.add_argument('--images-b')
    ps.add_argument('--intrinsics-a', required=True)
    ps.add_argument('--intrinsics-b', required=True)
    ps.add_argument('--b-invert', action='store_true')
    ps.add_argument('--b-deinterlace')
    ps.add_argument('--b-resize')
    ps.add_argument('--b-upscale', type=int, default=3)
    ps.add_argument('--max-dt', type=float, default=0.05, help='max frame time difference (s)')
    args = ap.parse_args(argv)
    if args.cmd == 'intrinsics':
        if not (args.images or (args.bag and args.topic)):
            ap.error('give --images or --bag with --topic')
        cmd_intrinsics(args)
    else:
        if not ((args.bag and args.topic_a and args.topic_b) or (args.images_a and args.images_b)):
            ap.error('give --bag with --topic-a/--topic-b, or --images-a/--images-b')
        cmd_stereo(args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
