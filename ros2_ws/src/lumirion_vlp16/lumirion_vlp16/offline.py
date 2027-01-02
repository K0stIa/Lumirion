"""Offline bag -> deskewed, colorized PLY (used by tools/vlp16_bag_to_ply.py)."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .bag import BagTopics, read_scan
from .config import camera_setup, resolve_path
from .deskew import HeadModel
from .pipeline import (ScanData, ThermalPreprocessor, build_thermal_frames,
                       build_triggered_frames, colorize_scan, deskew_scan,
                       estimate_thermal_offset, select_points, sweep_masks)
from .ply import write_ply
from .thermal import TwoPointCalibration


@dataclass
class OfflineOptions:
    use_mono: bool = True
    use_thermal: bool = True
    sweep: str = 'all'                 # all | each | <index>
    sweep_deg: float | None = None     # default: rig sweep.sweep_deg
    voxel_m: float | None = None       # default: rig sweep.voxel_m
    estimate_thermal_offset: bool = False
    thermal_offset_s: float | None = None
    agc_compensate: bool | None = None
    stamp_mode: str = 'auto'
    t_start: float | None = None
    t_end: float | None = None
    topics: BagTopics = field(default_factory=BagTopics)


@dataclass
class OfflineResult:
    path: Path
    points: int
    stats: dict


def load_bag(bag, rig: dict, opts: OfflineOptions):
    head = HeadModel.from_config(rig)
    mono = camera_setup(rig, 'mono', head) if opts.use_mono else None
    thermal = camera_setup(rig, 'thermal', head) if opts.use_thermal else None
    cams, pre = {}, None
    if mono:
        cams['mono'] = (mono.topic, None)
    if thermal:
        pre = ThermalPreprocessor(thermal)
        cams['thermal'] = (thermal.topic, pre)
    topics = opts.topics
    trig_topic = (mono.extra.get('trigger_topic') if mono else None) or topics.trigger
    topics = BagTopics(topics.joint_state, topics.angle, trig_topic, topics.packets,
                       topics.points)
    lidar_cfg = rig.get('lidar', {}) or {}
    scan = read_scan(bag, cams, topics, stamp_mode=opts.stamp_mode,
                     min_range=float(lidar_cfg.get('min_range', 0.4)),
                     max_range=float(lidar_cfg.get('max_range', 130.0)),
                     t_start=opts.t_start, t_end=opts.t_end)
    return head, mono, thermal, pre, scan


def process_scan(scan: ScanData, rig: dict, head: HeadModel, mono, thermal, thermal_model,
                 out: Path, opts: OfflineOptions, log=print) -> list[OfflineResult]:
    lidar_cfg = rig.get('lidar', {}) or {}
    sweep_cfg = rig.get('sweep', {}) or {}
    sweep_deg = float(opts.sweep_deg if opts.sweep_deg is not None
                      else sweep_cfg.get('sweep_deg', 360.0))
    voxel = float(opts.voxel_m if opts.voxel_m is not None else sweep_cfg.get('voxel_m', 0.0))

    deskewed = deskew_scan(scan.lidar, scan.encoder, head,
                           float(lidar_cfg.get('time_offset_s', 0.0)),
                           float(lidar_cfg.get('min_range', 0.0)),
                           float(lidar_cfg.get('max_range', np.inf)))
    n_in = len(scan.lidar['xyz'])
    log(f'lidar points: {n_in}, deskewed (encoder coverage): {len(deskewed["xyz"])}')
    if len(deskewed['xyz']) == 0:
        raise ValueError('no lidar points overlap the encoder track; check clocks/topics')

    if opts.sweep == 'all':
        groups = [(None, None)]
    else:
        masks = sweep_masks(deskewed['theta'], deskewed['time'], sweep_deg)
        if opts.sweep == 'each':
            groups = list(enumerate(masks))
        else:
            k = int(opts.sweep)
            if not 0 <= k < len(masks):
                raise ValueError(f'sweep {k} out of range (0..{len(masks) - 1})')
            groups = [(k, masks[k])]

    calib = None
    if thermal is not None and thermal.extra.get('calibration'):
        calib = TwoPointCalibration.from_yaml(resolve_path(rig, thermal.extra['calibration']))
    agc = bool(thermal.extra.get('agc_compensate', False)) if thermal else False
    if opts.agc_compensate is not None:
        agc = opts.agc_compensate

    results = []
    for k, mask in groups:
        pts = select_points(deskewed, mask, voxel)
        stats = {'sweep': k, 'points': len(pts['xyz'])}
        t0, t1 = float(pts['time'].min()), float(pts['time'].max())
        margin = 1.0

        mono_arg = None
        if mono is not None and scan.images.get('mono'):
            imgs = [(t, im) for t, im in scan.images['mono'] if t0 - margin <= t <= t1 + margin]
            frames, mstats = build_triggered_frames(mono, imgs, scan.triggers, scan.encoder, head)
            stats['mono'] = {**mstats, 'used': len(frames)}
            if mono.triggered and len(scan.triggers.times) == 0:
                log('warning: mono camera is triggered but the bag has no trigger records')
            mono_arg = (mono, frames)

        thermal_arg = None
        if thermal is not None and scan.images.get('thermal'):
            heat = [(t, im) for t, im in scan.images['thermal']
                    if t0 - margin <= t <= t1 + margin]
            off = thermal.time_offset_s if opts.thermal_offset_s is None else opts.thermal_offset_s
            if opts.estimate_thermal_offset:
                off, offs, scores = estimate_thermal_offset(
                    pts['xyz'], thermal, heat, thermal_model, scan.encoder, head,
                    offsets=np.arange(-0.25, 0.2501, 0.01))
                stats['thermal_offset_scores'] = dict(zip(np.round(offs, 3).tolist(),
                                                          np.round(scores, 5).tolist()))
                log(f'estimated thermal time offset: {off * 1000:.0f} ms '
                    f'(put it in cameras.thermal.time_offset_s)')
            frames = build_thermal_frames(thermal, heat, thermal_model, scan.encoder, head, off)
            stats['thermal'] = {'frames': len(heat), 'used': len(frames), 'offset_s': off}
            thermal_arg = (thermal, frames)

        fields = colorize_scan(pts, head, mono=mono_arg, thermal=thermal_arg,
                               thermal_calib=calib, agc=agc)
        if 'rgb_hits' in fields:
            stats['rgb_coverage'] = float(np.mean(fields['rgb_hits'] > 0))
        if 'thermal_hits' in fields:
            stats['thermal_coverage'] = float(np.mean(fields['thermal_hits'] > 0))
        path = out if (k is None or (len(groups) == 1 and opts.sweep != 'each')) else \
            out.with_name(f'{out.stem}_sweep{k:03d}{out.suffix}')
        comments = [
            'Lumirion VLP-16 deskewed scan',
            'rgb: mono IMX296 intensity as grey (or colour camera); thermal: relative heat 0..1',
            'temperature: deg C from 2-point calibration, NaN if uncalibrated',
        ]
        write_ply(path, fields, comments=comments)
        log(f'wrote {path} ({stats["points"]} points) {_short(stats)}')
        results.append(OfflineResult(path, stats['points'], stats))
    return results


def _short(stats: dict) -> str:
    keep = {k: v for k, v in stats.items() if k != 'thermal_offset_scores'}
    return str(keep)


def bag_to_ply(bag, rig: dict, out, opts: OfflineOptions | None = None, log=print):
    opts = opts or OfflineOptions()
    head, mono, thermal, pre, scan = load_bag(bag, rig, opts)
    model = pre.model if pre is not None else None
    return process_scan(scan, rig, head, mono, thermal, model, Path(out), opts, log)
