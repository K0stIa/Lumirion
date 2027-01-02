"""PointCloud2 <-> numpy without a ROS dependency (duck-typed messages)."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# sensor_msgs/PointField datatypes
INT8, UINT8, INT16, UINT16, INT32, UINT32, FLOAT32, FLOAT64 = range(1, 9)
_ROS_TO_NP = {INT8: 'i1', UINT8: 'u1', INT16: 'i2', UINT16: 'u2',
              INT32: 'i4', UINT32: 'u4', FLOAT32: 'f4', FLOAT64: 'f8'}
_NP_TO_ROS = {np.dtype(v).str[1:]: k for k, v in _ROS_TO_NP.items()}


@dataclass
class FieldSpec:
    name: str
    offset: int
    datatype: int
    count: int = 1


def cloud_to_array(msg) -> np.ndarray:
    """Structured array from a sensor_msgs/PointCloud2 (or anything shaped like one).

    Honours field offsets and ``point_step`` (drivers pad points), and
    endianness.
    """
    endian = '>' if getattr(msg, 'is_bigendian', False) else '<'
    names, formats, offsets = [], [], []
    for f in msg.fields:
        base = endian + _ROS_TO_NP[f.datatype]
        count = getattr(f, 'count', 1) or 1
        names.append(f.name)
        formats.append(base if count == 1 else (base, (count,)))
        offsets.append(f.offset)
    dt = np.dtype({'names': names, 'formats': formats, 'offsets': offsets,
                   'itemsize': msg.point_step})
    n = msg.width * msg.height
    data = bytes(msg.data)
    if len(data) < n * msg.point_step:
        raise ValueError('PointCloud2 data shorter than width*height*point_step')
    if msg.row_step and msg.height > 1 and msg.row_step != msg.width * msg.point_step:
        rows = [np.frombuffer(data, dtype=dt, count=msg.width, offset=r * msg.row_step)
                for r in range(msg.height)]
        return np.concatenate(rows).copy()
    return np.frombuffer(data, dtype=dt, count=n).copy()


def array_to_cloud_parts(arr: np.ndarray):
    """(fields, point_step, data_bytes) for building a PointCloud2 message.

    ``arr`` is packed little-endian; fields are returned as :class:`FieldSpec`
    so the caller can turn them into ``sensor_msgs.msg.PointField``.
    """
    packed = np.ascontiguousarray(arr)
    fields = []
    for name in packed.dtype.names:
        dt, offset = packed.dtype.fields[name][:2]
        key = dt.base.str[1:]
        if key not in _NP_TO_ROS:
            raise TypeError(f'field {name} dtype {dt} has no PointField equivalent')
        count = int(np.prod(dt.shape)) if dt.shape else 1
        fields.append(FieldSpec(name, int(offset), _NP_TO_ROS[key], count))
    return fields, packed.dtype.itemsize, packed.tobytes()


def make_struct(**columns) -> np.ndarray:
    """Pack equal-length 1-D columns into a structured array (order kept)."""
    n = len(next(iter(columns.values())))
    dt = np.dtype([(k, np.asarray(v).dtype) for k, v in columns.items()])
    out = np.empty(n, dtype=dt)
    for k, v in columns.items():
        out[k] = v
    return out


def xyz_of(arr: np.ndarray) -> np.ndarray:
    return np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)


def voxel_downsample_indices(xyz: np.ndarray, voxel: float) -> np.ndarray:
    """Index of one point per occupied voxel (the first one encountered)."""
    if voxel <= 0 or len(xyz) == 0:
        return np.arange(len(xyz))
    keys = np.floor(xyz / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return np.sort(idx)


def range_mask(xyz: np.ndarray, min_range: float = 0.0, max_range: float = np.inf) -> np.ndarray:
    r = np.linalg.norm(xyz, axis=1)
    return np.isfinite(r) & (r >= min_range) & (r <= max_range)
