"""Rig description (config/rig_vlp16.yaml): head, lidar mount, cameras."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

from .camera_model import CameraModel
from .colorize import ZBufferParams
from .deskew import HeadModel
from .geometry import pose_from_config


def load_rig(path) -> dict:
    path = Path(path)
    rig = yaml.safe_load(path.read_text()) or {}
    rig['_dir'] = str(path.parent.resolve())
    return rig


def _resolve(rig: dict, p):
    if p is None:
        return None
    p = Path(p).expanduser()
    return p if p.is_absolute() else Path(rig.get('_dir', '.')) / p


@dataclass
class CameraSetup:
    name: str
    model: CameraModel
    T_head_cam: np.ndarray
    topic: str
    kind: str = 'mono'                  # mono | rgb | thermal
    triggered: bool = False
    time_offset_s: float = 0.0
    match_tol_s: float = 0.004
    max_head_speed_deg_s: float = 1e9
    stride: int = 1
    zbuffer: ZBufferParams = field(default_factory=ZBufferParams)
    extra: dict = field(default_factory=dict)


def camera_setup(rig: dict, name: str, head: HeadModel | None = None) -> CameraSetup | None:
    cams = rig.get('cameras', {}) or {}
    c = cams.get(name)
    if not c or not c.get('enabled', True):
        return None
    head = head or HeadModel.from_config(rig)
    if 'intrinsics' in c and c['intrinsics']:
        model = CameraModel.from_yaml(_resolve(rig, c['intrinsics']))
    else:
        f = c['fov_guess']
        model = CameraModel.from_fov(int(f['width']), int(f['height']), float(f['hfov_deg']))
    if 'T_head_cam' in c:
        T_head_cam = pose_from_config(c['T_head_cam'])
    elif 'T_lidar_cam' in c:
        T_head_cam = head.T_head_lidar @ pose_from_config(c['T_lidar_cam'])
    elif 'T_ref_cam' in c:
        ref = camera_setup(rig, c['reference'], head)
        if ref is None:
            raise ValueError(f'camera {name}: reference camera {c["reference"]!r} is disabled')
        T_head_cam = ref.T_head_cam @ pose_from_config(c['T_ref_cam'])
    else:
        raise ValueError(f'camera {name}: need T_head_cam, T_lidar_cam or T_ref_cam')
    zb = ZBufferParams(**(c.get('zbuffer') or {}))
    known = {'enabled', 'intrinsics', 'fov_guess', 'T_head_cam', 'T_lidar_cam', 'T_ref_cam',
             'reference', 'zbuffer', 'topic', 'kind', 'triggered', 'time_offset_s',
             'match_tol_s', 'max_head_speed_deg_s', 'stride'}
    return CameraSetup(
        name=name,
        model=model,
        T_head_cam=T_head_cam,
        topic=c.get('topic', f'/{name}/image_raw'),
        kind=c.get('kind', 'thermal' if name == 'thermal' else 'mono'),
        triggered=bool(c.get('triggered', False)),
        time_offset_s=float(c.get('time_offset_s', 0.0)),
        match_tol_s=float(c.get('match_tol_s', 0.004)),
        max_head_speed_deg_s=float(c.get('max_head_speed_deg_s', 1e9)),
        stride=max(1, int(c.get('stride', 1))),
        zbuffer=zb,
        extra={k: v for k, v in c.items() if k not in known},
    )


def resolve_path(rig: dict, p):
    return _resolve(rig, p)
