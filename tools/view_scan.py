#!/usr/bin/env python3
"""View a Lumirion scan PLY in Open3D and toggle the colouring.

Keys:  T  camera grey/RGB <-> thermal      I  lidar intensity
       C  thermal palette inferno/ironbow  + / -  point size
       S  save screenshot                  Q / Esc  quit

    python3 tools/view_scan.py scan.ply [--mode thermal] [--vmin 15 --vmax 45]

Headless: --export out_prefix writes out_prefix_rgb.ply and out_prefix_thermal.ply
with the colours baked in (for CloudCompare / MeshLab) instead of opening a window.

Needs: pip install open3d numpy
"""

import argparse
import sys
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'lumirion_vlp16'
if PKG.is_dir() and str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from lumirion_vlp16.display import display_colors, has_thermal, thermal_label  # noqa: E402
from lumirion_vlp16.ply import read_ply, write_ply  # noqa: E402

try:
    import open3d as o3d
except ImportError:
    o3d = None


def export(fields, prefix, args):
    xyz = {k: fields[k] for k in ('x', 'y', 'z')}
    for mode in ('rgb', 'thermal'):
        c = (display_colors(fields, mode, args.vmin, args.vmax, args.palette) * 255).round()
        out = dict(xyz, red=c[:, 0].astype(np.uint8), green=c[:, 1].astype(np.uint8),
                   blue=c[:, 2].astype(np.uint8))
        path = Path(f'{prefix}_{mode}.ply')
        write_ply(path, out)
        print(f'wrote {path}')


def view(fields, args):
    if o3d is None:
        sys.exit('open3d is not installed: pip install open3d  (or use --export)')
    xyz = np.stack([fields['x'], fields['y'], fields['z']], 1).astype(np.float64)
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
    state = {'mode': args.mode, 'palette': args.palette}

    def apply(vis=None):
        c = display_colors(fields, state['mode'], args.vmin, args.vmax, state['palette'])
        pcd.colors = o3d.utility.Vector3dVector(c)
        label = thermal_label(fields) if state['mode'] == 'thermal' else state['mode']
        print(f'colour: {label}')
        if vis is not None:
            vis.update_geometry(pcd)
        return False

    def set_mode(mode):
        def cb(vis):
            if mode == 'toggle':
                if not has_thermal(fields):
                    print('this scan has no thermal data')
                    return False
                state['mode'] = 'thermal' if state['mode'] != 'thermal' else 'rgb'
            else:
                state['mode'] = mode
            return apply(vis)
        return cb

    def palette(vis):
        state['palette'] = 'ironbow' if state['palette'] == 'inferno' else 'inferno'
        return apply(vis) if state['mode'] == 'thermal' else False

    def screenshot(vis):
        path = f'{Path(args.ply).stem}_{state["mode"]}.png'
        vis.capture_screen_image(path, do_render=True)
        print(f'saved {path}')
        return False

    apply()
    vis = o3d.visualization.VisualizerWithKeyCallback()
    vis.create_window(f'Lumirion scan - {Path(args.ply).name}', 1440, 900)
    vis.add_geometry(pcd)
    vis.get_render_option().point_size = args.point_size
    vis.get_render_option().background_color = np.array([0.05, 0.05, 0.07])
    vis.register_key_callback(ord('T'), set_mode('toggle'))
    vis.register_key_callback(ord('I'), set_mode('intensity'))
    vis.register_key_callback(ord('C'), palette)
    vis.register_key_callback(ord('S'), screenshot)
    print(__doc__.split('\n\n')[1])
    vis.run()
    vis.destroy_window()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('ply')
    ap.add_argument('--mode', choices=['rgb', 'thermal', 'intensity'], default='rgb')
    ap.add_argument('--palette', choices=['inferno', 'ironbow'], default='inferno')
    ap.add_argument('--vmin', type=float, help='thermal colour range low end')
    ap.add_argument('--vmax', type=float, help='thermal colour range high end')
    ap.add_argument('--point-size', type=float, default=2.0)
    ap.add_argument('--export', metavar='PREFIX', help='write baked-colour PLYs, no window')
    args = ap.parse_args(argv)
    fields = read_ply(args.ply)
    if args.export:
        export(fields, args.export, args)
    else:
        view(fields, args)
    return 0


if __name__ == '__main__':
    sys.exit(main())
