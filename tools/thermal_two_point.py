#!/usr/bin/env python3
"""Two-point temperature calibration for the analog (non-radiometric) thermal core.

The CVBS core only outputs palette video, i.e. relative heat. Put two references
of known temperature in view (e.g. a mug of hot water with matte black tape and a
room-temperature black card, both measured with a contact thermometer), lock the
core's AGC if its menu allows (manual gain/level), grab a frame and mark both:

    python3 tools/thermal_two_point.py --image frame.png --palette white_hot \\
        --roi1 40,60,20,20 --t1 21.5 --roi2 150,80,16,16 --t2 63.0 -o thermal_two_point.yaml

    # or average N frames from a bag around a time
    python3 tools/thermal_two_point.py --bag scan_01 --topic /thermal/image_raw --frames 25 ...

ROIs are x,y,w,h in captured-video pixels. Without --roi*, an OpenCV window lets
you drag the two boxes. Point cameras.thermal.calibration in the rig at the
output; the PLY then carries a `temperature` field in deg C.

The result is only valid while gain and level stay where they were: with AGC
running, the mapping drifts with scene content (use --agc-compensate in
vlp16_bag_to_ply.py to harmonise frames, and treat temperatures as approximate).
"""

import argparse
import sys
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'lumirion_vlp16'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from lumirion_vlp16.bag import image_from_msg, iter_messages, stamp_s  # noqa: E402
from lumirion_vlp16.thermal import PALETTES, TwoPointCalibration, image_to_heat  # noqa: E402

try:
    import cv2
except ImportError:
    cv2 = None


def parse_roi(s):
    v = [int(x) for x in s.split(',')]
    if len(v) != 4:
        raise argparse.ArgumentTypeError('ROI is x,y,w,h')
    return v


def load_frames(args):
    if args.image:
        if cv2 is None:
            sys.exit('reading images needs opencv-python')
        img = cv2.imread(args.image, cv2.IMREAD_UNCHANGED)
        if img is None:
            sys.exit(f'cannot read {args.image}')
        return [img[..., ::-1] if img.ndim == 3 else img]
    frames = []
    for _, msg, _ in iter_messages(args.bag, [args.topic]):
        t = stamp_s(msg.header)
        if args.time is not None and t < args.time:
            continue
        frames.append(image_from_msg(msg))
        if len(frames) >= args.frames:
            break
    if not frames:
        sys.exit('no frames found')
    return frames


def select_rois(img):
    if cv2 is None:
        sys.exit('interactive ROI selection needs opencv-python; pass --roi1/--roi2')
    show = img[..., ::-1] if img.ndim == 3 else img
    rois = []
    for k in (1, 2):
        r = cv2.selectROI(f'drag reference {k}, Enter to accept', show, showCrosshair=True)
        cv2.destroyAllWindows()
        if r[2] == 0 or r[3] == 0:
            sys.exit('no ROI selected')
        rois.append(list(r))
    return rois


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__.split('\n\n', 1)[1])
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--image')
    src.add_argument('--bag')
    ap.add_argument('--topic', default='/thermal/image_raw')
    ap.add_argument('--time', type=float, help='start at this host time (s)')
    ap.add_argument('--frames', type=int, default=25, help='frames to average (bag)')
    ap.add_argument('--palette', default='white_hot',
                    help=f'{"/".join(PALETTES)} or a LUT .npy')
    ap.add_argument('--roi1', type=parse_roi)
    ap.add_argument('--t1', type=float, required=True, help='reference 1 temperature (C)')
    ap.add_argument('--roi2', type=parse_roi)
    ap.add_argument('--t2', type=float, required=True, help='reference 2 temperature (C)')
    ap.add_argument('-o', '--output', default='thermal_two_point.yaml')
    args = ap.parse_args(argv)

    palette = np.load(args.palette) if args.palette.endswith('.npy') else args.palette
    frames = load_frames(args)
    heat = np.nanmean(np.stack([image_to_heat(f, palette) for f in frames]), axis=0)
    roi1, roi2 = args.roi1, args.roi2
    if roi1 is None or roi2 is None:
        roi1, roi2 = select_rois(frames[0])
    cal = TwoPointCalibration.from_rois(heat, roi1, args.t1, roi2, args.t2)
    if abs(cal.heat_2 - cal.heat_1) < 0.05:
        print('warning: the two references are nearly the same heat level; use a larger '
              'temperature difference or check the palette', file=sys.stderr)
    cal.to_yaml(args.output, extra={'palette': str(args.palette), 'roi_1': roi1,
                                    'roi_2': roi2, 'frames': len(frames)})
    print(f'heat {cal.heat_1:.3f} -> {args.t1} C, heat {cal.heat_2:.3f} -> {args.t2} C, '
          f'{cal.gain:.1f} C per unit heat')
    print(f'wrote {args.output}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
