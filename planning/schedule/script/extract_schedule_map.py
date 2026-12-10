#!/usr/bin/env python3
"""Build per-floor occupancy maps and surveyed stair connections from a PCD."""

import argparse
from dataclasses import dataclass
import hashlib
import math
from pathlib import Path

import numpy as np
from scipy import ndimage
import yaml

from pcd_xyz import read_xyz


SCHEDULE = Path(__file__).resolve().parents[1]
DEFAULT_PCD = SCHEDULE.parents[1] / "tmp/local_rviz/map.pcd"
NEIGHBORS = np.ones((3, 3), dtype=bool)


@dataclass
class FloorMap:
    origin: np.ndarray
    resolution: float
    ground_z: float
    cells: np.ndarray

    def centers(self):
        rows, cols = np.indices(self.cells.shape)
        x = self.origin[0] + (cols + 0.5) * self.resolution
        y = self.origin[1] + (rows + 0.5) * self.resolution
        return x, y


def remove_small_regions(mask, minimum_cells):
    labels, _ = ndimage.label(mask, structure=NEIGHBORS)
    sizes = np.bincount(labels.ravel())
    sizes[0] = 0
    return sizes[labels] >= minimum_cells


def corridor_mask(x, y, waypoints, radius):
    mask = np.zeros(x.shape, dtype=bool)
    for (ax, ay), (bx, by) in zip(waypoints, waypoints[1:]):
        dx, dy = bx - ax, by - ay
        fraction = np.clip(((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy), 0, 1)
        mask |= (x - ax - fraction * dx)**2 + (y - ay - fraction * dy)**2 <= radius**2
    return mask


def in_box(x, y, bounds):
    xmin, ymin, xmax, ymax = bounds
    return (x >= xmin) & (x < xmax) & (y >= ymin) & (y < ymax)


def extract_floor(xyz, floor, settings, stairs):
    resolution = float(settings["resolution"])
    if resolution <= 0:
        raise ValueError("Grid resolution must be positive")
    bounds = np.asarray(floor["bounds"], dtype=float)
    origin = np.floor(bounds[:2] / resolution + 1e-9) * resolution
    width, height = np.ceil((bounds[2:] - origin) / resolution - 1e-9).astype(int)
    if width <= 0 or height <= 0 or np.any(bounds[2:] <= bounds[:2]):
        raise ValueError(f"Invalid grid geometry for {floor['id']}")
    ground_z = float(floor["ground_z"])
    grid = FloorMap(origin, resolution, ground_z, np.full((height, width), -1, np.int8))

    inside = in_box(xyz[:, 0], xyz[:, 1], bounds)
    points = xyz[inside].astype(np.float64)
    cols, rows = np.floor((points[:, :2] - origin) / resolution).astype(int).T
    indices = rows * width + cols
    relative_z = points[:, 2] - ground_z

    def hits(mask):
        return np.bincount(indices[mask], minlength=height * width).reshape(height, width)

    floor_hits = hits(np.abs(relative_z) <= floor["ground_tolerance"])
    support = remove_small_regions(floor_hits >= settings["ground_min_hits"],
                                   settings["ground_min_cells"])
    closed = ndimage.binary_closing(support, structure=NEIGHBORS)
    x, y = grid.centers()
    for region in floor.get("support_corridors", []) + floor.get("surveyed_corridors", []):
        waypoints = np.asarray(region["xy"], dtype=float)
        if len(waypoints) < 2 or np.any(np.all(np.diff(waypoints, axis=0) == 0, axis=1)):
            raise ValueError(f"Invalid surveyed corridor for {floor['id']}")
        support |= corridor_mask(x, y, waypoints, region["radius"])
    for box in floor.get("support_boxes", []) + floor.get("surveyed_boxes", []):
        support |= in_box(x, y, box)

    low, high = floor["obstacle_band"]
    obstacle_hits = hits((relative_z >= low) & (relative_z <= high))
    obstacles = remove_small_regions(obstacle_hits >= settings["obstacle_min_hits"],
                                     settings["obstacle_min_cells"])
    blocked = ndimage.binary_closing(obstacles, structure=NEIGHBORS) | obstacles
    for box in floor.get("blocked_boxes", []):
        blocked |= in_box(x, y, box)
    for stair in stairs:
        if floor["id"] in (stair["lower"]["floor_id"], stair["upper"]["floor_id"]):
            blocked |= in_box(x, y, stair["walk_exclusion"])

    within_bounds = in_box(x, y, bounds)
    free = within_bounds & (support | closed) & ~blocked
    grid.cells[remove_small_regions(free, settings["ground_min_cells"])] = 0
    grid.cells[within_bounds & blocked] = 100
    return grid


def snap_endpoint(grid, hint, settings):
    # The padding treats the map boundary like any other unobserved space.
    free = grid.cells == 0
    clearance = ndimage.distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1] * grid.resolution
    clearance = np.maximum(0, clearance - grid.resolution / math.sqrt(2))
    x, y = grid.centers()
    distance = np.hypot(x - hint["xy"][0], y - hint["xy"][1])
    valid = free & (clearance >= settings["endpoint_clearance"])
    valid &= distance <= settings["endpoint_snap_radius"]
    if not np.any(valid):
        raise ValueError(f"{hint['floor_id']} {hint['xy']}: no nearby free cell with endpoint clearance")
    row, col = np.unravel_index(np.argmin(np.where(valid, distance, np.inf)), distance.shape)
    return {
        "floor_id": hint["floor_id"],
        "x": round(float(x[row, col]), 4),
        "y": round(float(y[row, col]), 4),
        "z": float(hint.get("z", grid.ground_z)),
        "clearance_m": round(float(clearance[row, col]), 3),
    }


def write_yaml(path, value):
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pcd", type=Path, default=DEFAULT_PCD)
    parser.add_argument("--config", type=Path, default=SCHEDULE / "script" / "sample_site.yaml")
    parser.add_argument("--output", type=Path, default=SCHEDULE / "map")
    args = parser.parse_args()
    try:
        config = yaml.safe_load(args.config.read_text(encoding="utf-8"))
        settings = config["grid"]
        xyz = read_xyz(args.pcd)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if not len(xyz):
            raise ValueError("PCD has no finite XYZ points")

        floors = config["floors"]
        if len({floor["id"] for floor in floors}) != len(floors):
            raise ValueError("Floor IDs must be unique")
        stairs = config["stairs"]
        grids = {floor["id"]: extract_floor(xyz, floor, settings, stairs) for floor in floors}
        graph = {
            "frame_id": config["frame_id"],
            "pcd": {"filename": args.pcd.name, "sha256": pcd_sha256(args.pcd)},
            "floors": [],
            "stairs": [],
        }
        for stair in stairs:
            lower, upper = [snap_endpoint(grids[hint["floor_id"]], hint, settings)
                            for hint in (stair["lower"], stair["upper"])]
            if lower["floor_id"] == upper["floor_id"] or lower["z"] >= upper["z"]:
                raise ValueError(f"{stair['id']}: expected two floors with increasing height")
            yaw = math.atan2(upper["y"] - lower["y"], upper["x"] - lower["x"])
            lower["yaw"] = round(float(stair["lower"].get("yaw", yaw)), 6)
            reverse_yaw = math.atan2(-math.sin(yaw), -math.cos(yaw))
            upper["yaw"] = round(float(stair["upper"].get("yaw", reverse_yaw)), 6)
            graph["stairs"].append({
                "id": stair["id"],
                "status": "candidate",
                "survey": stair.get("survey", "pcd"),
                "lower": lower,
                "upper": upper,
                "preview_line": [[pose[axis] for axis in ("x", "y", "z")]
                                 for pose in (lower, upper)],
                "walk_exclusion": stair["walk_exclusion"],
            })

        args.output.mkdir(parents=True, exist_ok=True)
        for floor in floors:
            floor_id = floor["id"]
            grid = grids[floor_id]
            image = f"{floor_id}.pgm"
            metadata = f"{floor_id}.yaml"
            height, width = grid.cells.shape
            # 128 decodes between the free and occupied thresholds in trinary mode.
            pixels = np.full(grid.cells.shape, 128, dtype=np.uint8)
            pixels[grid.cells == 0] = 254
            pixels[grid.cells == 100] = 0
            (args.output / image).write_bytes(f"P5\n{width} {height}\n255\n".encode() +
                                                pixels[::-1].tobytes())
            write_yaml(args.output / metadata, {
                "image": image,
                "mode": "trinary",
                "resolution": grid.resolution,
                "origin": [*grid.origin.tolist(), 0.0],
                "negate": 0,
                "occupied_thresh": 0.65,
                "free_thresh": 0.25,
            })
            graph["floors"].append({
                "id": floor_id,
                "kind": floor.get("kind", "floor"),
                "ground_z": grid.ground_z,
                "map": metadata,
            })
            print(f"{floor_id}: {width}x{height}, free={np.count_nonzero(grid.cells == 0)}, "
                  f"occupied={np.count_nonzero(grid.cells == 100)}")
        write_yaml(args.output / "stairs.yaml", graph)
        print(f"{len(graph['stairs'])} stair connection(s) written to {args.output / 'stairs.yaml'}")
    except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.exit(1, f"{parser.prog}: {error}\n")


def pcd_sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


if __name__ == "__main__":
    main()
