"""Read XYZ from PCD files without a ROS dependency."""

import numpy as np


def read_xyz(path):
    with path.open("rb") as stream:
        header = {}
        for line in stream:
            parts = line.decode("ascii").split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                break
        if "DATA" not in header:
            raise ValueError(f"{path}: missing PCD DATA header")

        fields = header["FIELDS"]
        sizes = list(map(int, header["SIZE"]))
        types = header["TYPE"]
        counts = list(map(int, header.get("COUNT", ["1"] * len(fields))))
        if not (len(fields) == len(sizes) == len(types) == len(counts)):
            raise ValueError(f"{path}: inconsistent PCD field definitions")
        axes = [fields.index(axis) for axis in ("x", "y", "z")]
        if any(counts[i] != 1 for i in axes):
            raise ValueError(f"{path}: XYZ fields must be scalar")

        points = int(header["POINTS"][0])
        encoding = header["DATA"][0]
        if encoding == "binary":
            type_chars = {"F": "f", "I": "i", "U": "u"}
            dtype = np.dtype([
                (field, f"<{type_chars[kind]}{size}", (count,))
                for field, kind, size, count in zip(fields, types, sizes, counts)
            ])
            rows = np.fromfile(stream, dtype=dtype, count=points)
            xyz = np.column_stack([rows[axis][:, 0] for axis in ("x", "y", "z")])
        elif encoding == "ascii":
            offsets = np.cumsum([0, *counts[:-1]])
            xyz = np.loadtxt(stream, dtype="<f4", usecols=offsets[axes], ndmin=2)
        else:
            raise ValueError(f"{path}: unsupported PCD DATA {encoding}; use binary or ascii")
        if len(xyz) != points:
            raise ValueError(f"{path}: expected {points} points, read {len(xyz)}")
        return np.ascontiguousarray(xyz, dtype="<f4")
