from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

# A point is kept when red exceeds both green and blue by this many levels.
# Thresholds from 20 to 60 selected the same dark-red points, about RGB (130, 40, 38).
DEFAULT_MARGIN = 40

PLY_TYPES = {
    "char": "i1",
    "int8": "i1",
    "uchar": "u1",
    "uint8": "u1",
    "short": "<i2",
    "int16": "<i2",
    "ushort": "<u2",
    "uint16": "<u2",
    "int": "<i4",
    "int32": "<i4",
    "uint": "<u4",
    "uint32": "<u4",
    "float": "<f4",
    "float32": "<f4",
    "double": "<f8",
    "float64": "<f8",
}

RED_NAMES = ("red", "r")
GREEN_NAMES = ("green", "g")
BLUE_NAMES = ("blue", "b")
INDEX_NAMES = ("idx", "original_cloud_index", "cloud_index", "scalar_cloud_index")


def _header_end(raw: bytes) -> int:
    marker = b"end_header"
    start = raw.find(marker)
    if start < 0:
        raise ValueError("PLY header has no end_header line.")
    line_end = raw.find(b"\n", start)
    if line_end < 0:
        raise ValueError("PLY header is truncated.")
    return line_end + 1


def _vertex_dtype(header: str) -> tuple[np.dtype, int]:
    if "format binary_little_endian" not in header:
        raise ValueError("Only binary little-endian PLY files are supported.")

    in_vertex = False
    count = None
    fields: list[tuple[str, str]] = []
    for line in header.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "element":
            if in_vertex:
                break
            in_vertex = parts[1] == "vertex"
            if in_vertex:
                count = int(parts[2])
            continue
        if in_vertex and parts[0] == "property":
            if parts[1] == "list":
                raise ValueError("List properties on vertices are not supported.")
            ply_type = parts[1]
            name = parts[2]
            if ply_type not in PLY_TYPES:
                raise ValueError(f"Unsupported PLY property type: {ply_type}")
            fields.append((name, PLY_TYPES[ply_type]))

    if count is None or not fields:
        raise ValueError("PLY header has no vertex properties.")
    return np.dtype(fields), count


def _colour_name(names: tuple[str, ...], fields: list[str]) -> str:
    for name in names:
        if name in fields:
            return name
    raise ValueError(f"PLY vertices have no colour field named {names}.")


def extract_red_points(path: Path, margin: int = DEFAULT_MARGIN) -> tuple[np.ndarray, str]:
    raw = path.read_bytes()
    header_end = _header_end(raw)
    header = raw[:header_end].decode("ascii")
    dtype, count = _vertex_dtype(header)
    vertices = np.frombuffer(raw, dtype=dtype, offset=header_end, count=count)
    if len(vertices) != count:
        raise ValueError(f"Expected {count} vertices, read {len(vertices)}.")

    fields = list(dtype.names or ())
    red_name = _colour_name(RED_NAMES, fields)
    green_name = _colour_name(GREEN_NAMES, fields)
    blue_name = _colour_name(BLUE_NAMES, fields)
    red = vertices[red_name].astype(np.int16)
    green = vertices[green_name].astype(np.int16)
    blue = vertices[blue_name].astype(np.int16)
    selected = vertices[(red - green > margin) & (red - blue > margin)]

    new_header = header.replace(
        f"element vertex {count}",
        f"element vertex {len(selected)}",
        1,
    )
    return selected, new_header


def write_outputs(source: Path, selected: np.ndarray, header: str) -> tuple[Path, Path]:
    ply_path = source.with_name(f"{source.stem}_red_corrosion.ply")
    csv_path = source.with_name(f"{source.stem}_red_corrosion.csv")
    ply_path.write_bytes(header.encode("ascii") + selected.tobytes())

    fields = list(selected.dtype.names or ())
    index_name = next((name for name in INDEX_NAMES if name in fields), None)
    red_name = _colour_name(RED_NAMES, fields)
    green_name = _colour_name(GREEN_NAMES, fields)
    blue_name = _colour_name(BLUE_NAMES, fields)

    columns = ["id"]
    if index_name is not None:
        columns.append("original_cloud_index")
    columns.extend(["x", "y", "z", "red", "green", "blue", "defect_type"])

    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(columns)
        for number, point in enumerate(selected, start=1):
            row = [number]
            if index_name is not None:
                row.append(int(point[index_name]))
            row.extend(
                [
                    float(point["x"]),
                    float(point["y"]),
                    float(point["z"]),
                    int(point[red_name]),
                    int(point[green_name]),
                    int(point[blue_name]),
                    "corrosion",
                ]
            )
            writer.writerow(row)

    return ply_path, csv_path


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Extract dark-red points from a semantic bridge PLY as potential corrosion."
    )
    parser.add_argument(
        "--input",
        required=True,
        help="Binary little-endian PLY with RGB colours.",
    )
    parser.add_argument(
        "--margin",
        type=int,
        default=DEFAULT_MARGIN,
        help="Minimum amount by which red must exceed green and blue.",
    )
    args = parser.parse_args()

    source = Path(args.input)
    if not source.exists():
        raise FileNotFoundError(source)

    selected, header = extract_red_points(source, margin=args.margin)
    ply_path, csv_path = write_outputs(source, selected, header)

    print(f"Source: {source}")
    print(f"Red margin: {args.margin}")
    print(f"Red points: {len(selected)}")
    print(f"Saved PLY: {ply_path}")
    print(f"Saved CSV: {csv_path}")


if __name__ == "__main__":
    main()
