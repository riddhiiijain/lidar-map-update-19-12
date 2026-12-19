"""Small, dependency-free PLY reader/writer for the files in this project (binary little-endian only).

Why it exists: OpenMVS writes `chair_room_dense.ply` with two variable-length list properties per point
(`view_indices`, `view_weights`). CloudCompare cannot open that file ("nothing to load"), so we read it here and
write a 'slim' copy with the same points, colours and normals but without the lists.
"""
from pathlib import Path

import numpy as np

_TYPES = {"char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1", "short": "<i2", "int16": "<i2",
          "ushort": "<u2", "uint16": "<u2", "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4",
          "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8"}


def read_header(path):
    """Return (n_vertices, scalar_props [(name, dtype)], list_props [(name, count_dtype, item_dtype)], data_offset)."""
    n, scalars, lists, off = None, [], [], 0
    with open(path, "rb") as fh:
        for raw in fh:
            off += len(raw)
            line = raw.decode("ascii", "replace").strip()
            parts = line.split()
            if line.startswith("format") and "binary_little_endian" not in line:
                raise ValueError(f"{path}: only binary_little_endian PLY is supported ({line})")
            if parts[:2] == ["element", "vertex"]:
                n = int(parts[2])
            elif parts[:1] == ["property"] and n is not None:
                if parts[1] == "list":
                    lists.append((parts[4], _TYPES[parts[2]], _TYPES[parts[3]]))
                else:
                    if lists:
                        raise ValueError("scalar property after a list property is not supported")
                    scalars.append((parts[2], _TYPES[parts[1]]))
            elif line == "end_header":
                break
    if n is None:
        raise ValueError(f"{path}: no vertex element")
    return n, scalars, lists, off


def read_vertices(path):
    """Structured array of the scalar vertex properties. List properties are skipped (not returned)."""
    n, scalars, lists, off = read_header(path)
    fixed = np.dtype(scalars)
    if not lists:
        return np.fromfile(path, dtype=fixed, count=n, offset=off)
    buf = np.fromfile(path, dtype=np.uint8, offset=off)
    mv = memoryview(buf)
    offs = np.empty(n, dtype=np.int64)
    pos, fsz = 0, fixed.itemsize
    sizes = [(np.dtype(c).itemsize, np.dtype(i).itemsize) for _, c, i in lists]
    for k in range(n):
        offs[k] = pos
        pos += fsz
        for (csz, isz), (_, cdt, _) in zip(sizes, lists):
            cnt = int.from_bytes(mv[pos:pos + csz], "little")
            pos += csz + cnt * isz
    if pos != len(buf):
        raise ValueError(f"{path}: parsed {pos} bytes but the file holds {len(buf)}; header/lists not as expected")
    idx = offs[:, None] + np.arange(fsz)[None, :]
    return np.ascontiguousarray(buf[idx]).view(fixed).reshape(n)


def xyz_of(vertices):
    return np.column_stack([vertices["x"], vertices["y"], vertices["z"]]).astype(np.float32)


def write_slim_ply(path, vertices):
    """Binary PLY with x, y, z (+ red, green, blue, nx, ny, nz when present). No lists."""
    keep = [n for n in ("x", "y", "z", "red", "green", "blue", "nx", "ny", "nz") if n in vertices.dtype.names]
    out = np.empty(len(vertices), dtype=[(n, vertices.dtype[n]) for n in keep])
    for n in keep:
        out[n] = vertices[n]
    def ply_name(dt):
        dt = np.dtype(dt)
        return {("f", 4): "float", ("f", 8): "double", ("u", 1): "uchar", ("u", 2): "ushort", ("u", 4): "uint",
                ("i", 1): "char", ("i", 2): "short", ("i", 4): "int"}[(dt.kind, dt.itemsize)]

    hdr = ["ply", "format binary_little_endian 1.0", f"element vertex {len(out)}"]
    hdr += [f"property {ply_name(out.dtype[n])} {n}" for n in keep] + ["end_header"]
    with open(path, "wb") as fh:
        fh.write(("\n".join(hdr) + "\n").encode("ascii"))
        fh.write(out.tobytes())
    return Path(path)
