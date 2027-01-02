"""Minimal PLY reader/writer for point clouds with arbitrary per-vertex fields.

Open3D and most viewers ignore unknown properties, so the scanner can store
``thermal`` / ``temperature`` next to ``red green blue`` in one file; CloudCompare
shows them as scalar fields.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

_NP_TO_PLY = {
    'i1': 'char', 'u1': 'uchar', 'i2': 'short', 'u2': 'ushort',
    'i4': 'int', 'u4': 'uint', 'f4': 'float', 'f8': 'double',
}
_PLY_TO_NP = {v: k for k, v in _NP_TO_PLY.items()}
_PLY_TO_NP.update({'int8': 'i1', 'uint8': 'u1', 'int16': 'i2', 'uint16': 'u2',
                   'int32': 'i4', 'uint32': 'u4', 'float32': 'f4', 'float64': 'f8'})


def write_ply(path, fields: dict, binary: bool = True, comments=()) -> Path:
    """Write ``fields`` (name -> 1-D array, all equal length) as PLY vertices."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    names = list(fields)
    if not names:
        raise ValueError('no fields to write')
    cols = [np.asarray(fields[k]) for k in names]
    n = len(cols[0])
    for k, c in zip(names, cols):
        if c.ndim != 1 or len(c) != n:
            raise ValueError(f'field {k} must be 1-D with {n} entries')
    dtype = np.dtype([(k, '<' + c.dtype.str[1:]) for k, c in zip(names, cols)])
    for k, c in zip(names, cols):
        if c.dtype.str[1:] not in _NP_TO_PLY:
            raise TypeError(f'field {k}: unsupported dtype {c.dtype}')
    header = ['ply', 'format binary_little_endian 1.0' if binary else 'format ascii 1.0']
    header += [f'comment {c}' for c in comments]
    header.append(f'element vertex {n}')
    header += [f'property {_NP_TO_PLY[c.dtype.str[1:]]} {k}' for k, c in zip(names, cols)]
    header.append('end_header')
    with path.open('wb') as f:
        f.write(('\n'.join(header) + '\n').encode('ascii'))
        if binary:
            rec = np.empty(n, dtype=dtype)
            for k, c in zip(names, cols):
                rec[k] = c
            f.write(rec.tobytes())
        else:
            for i in range(n):
                vals = []
                for c in cols:
                    v = c[i]
                    vals.append(repr(float(v)) if c.dtype.kind == 'f' else str(int(v)))
                f.write((' '.join(vals) + '\n').encode('ascii'))
    return path


def read_ply(path) -> dict:
    """Read the vertex element of a PLY file into name -> array."""
    data = Path(path).read_bytes()
    end = data.find(b'end_header')
    if not data.startswith(b'ply') or end < 0:
        raise ValueError(f'{path}: not a PLY file')
    body_start = data.index(b'\n', end) + 1
    lines = data[:end].decode('ascii').splitlines()
    fmt = None
    n_vertex = None
    props = []
    in_vertex = False
    skip_before = []  # elements declared before vertex: (count, props)
    current = None
    for line in lines:
        tok = line.split()
        if not tok:
            continue
        if tok[0] == 'format':
            fmt = tok[1]
        elif tok[0] == 'element':
            in_vertex = tok[1] == 'vertex'
            if in_vertex:
                n_vertex = int(tok[2])
            elif n_vertex is None:
                current = (int(tok[2]), [])
                skip_before.append(current)
        elif tok[0] == 'property':
            if tok[1] == 'list':
                if in_vertex:
                    raise ValueError('list properties on vertices are not supported')
                continue
            if in_vertex:
                props.append((tok[2], _PLY_TO_NP[tok[1]]))
            elif current is not None:
                current[1].append(_PLY_TO_NP[tok[1]])
    if n_vertex is None:
        raise ValueError(f'{path}: no vertex element')
    if skip_before:
        raise ValueError('elements before "vertex" are not supported')
    if fmt == 'ascii':
        rows = data[body_start:].decode('ascii').split('\n')[:n_vertex]
        table = np.array([[float(v) for v in r.split()] for r in rows]) if n_vertex else \
            np.zeros((0, len(props)))
        return {name: table[:, i].astype(t) for i, (name, t) in enumerate(props)}
    endian = '<' if fmt == 'binary_little_endian' else '>'
    dt = np.dtype([(name, endian + t) for name, t in props])
    rec = np.frombuffer(data, dtype=dt, count=n_vertex, offset=body_start)
    return {name: rec[name].astype(rec[name].dtype.newbyteorder('=')) for name, _ in props}
