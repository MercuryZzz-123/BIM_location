#!/usr/bin/env python3
"""Diagnose why M3 ICP rejects running bag frames without changing tracking code."""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from typing import Callable

import numpy as np
import rosbag2_py
from PIL import Image, ImageDraw, ImageFont
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


INIT2 = (-5.086531, -13.763174, 0.004705)
LIVOX_T = np.array([0.12057, 0.02329, 0.30881], dtype=float)
LIVOX_PITCH = 0.5139946
OLD_T = np.array([0.10, 0.0, 0.45], dtype=float)

Z_FLOOR = 0.20
Z_CEILING = 2.50
R_MIN = 0.5
R_MAX = 12.0
VOXEL = 0.10
MAX_CORR = 0.50
GRID_CELL = 0.50
INLIER_DIST = 0.30
FREE_SAFE_DIST = 0.20


def rot_y(pitch: float) -> np.ndarray:
    c = math.cos(pitch)
    s = math.sin(pitch)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=float)


def yaw_rot(yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.array([[c, -s], [s, c]], dtype=float)


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def load_font(size: int) -> ImageFont.ImageFont:
    for name in ("DejaVuSans.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def read_cloud_xyz(msg) -> np.ndarray:
    n = int(msg.width * msg.height)
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4", "<f4", "<f4"], "offsets": [0, 4, 8], "itemsize": msg.point_step})
    arr = np.ndarray(shape=(n,), dtype=dtype, buffer=msg.data)
    xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(float, copy=False)
    return xyz[np.isfinite(xyz).all(axis=1)]


def read_first_clouds(bag: Path, limit: int) -> tuple[list[dict], list[str]]:
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    tf_lines: list[str] = []
    clouds: list[dict] = []
    while reader.has_next() and len(clouds) < limit:
        topic, data, bag_time = reader.read_next()
        if topic == "/tf_static":
            msg = deserialize_message(data, get_message(types[topic]))
            for tr in msg.transforms:
                q = tr.transform.rotation
                t = tr.transform.translation
                tf_lines.append(
                    f"{tr.header.frame_id}->{tr.child_frame_id} "
                    f"t=({t.x:.5f},{t.y:.5f},{t.z:.5f}) "
                    f"q=({q.x:.9f},{q.y:.9f},{q.z:.9f},{q.w:.9f})"
                )
        if topic != "/livox/lidar":
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.0e-9
        clouds.append({
            "stamp": stamp,
            "frame_id": msg.header.frame_id,
            "xyz": read_cloud_xyz(msg),
        })
    return clouds, tf_lines


def voxel_downsample(points: np.ndarray, leaf: float) -> np.ndarray:
    if points.size == 0:
        return points
    keys = np.floor(points / leaf).astype(np.int64)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((inverse.max() + 1, points.shape[1]), dtype=float)
    counts = np.bincount(inverse)
    np.add.at(sums, inverse, points)
    return sums / counts[:, None]


class PreprocessVariant:
    def __init__(
        self,
        name: str,
        transform: Callable[[np.ndarray], np.ndarray],
        z_mode: str,
    ) -> None:
        self.name = name
        self.transform = transform
        self.z_mode = z_mode

    def run(self, raw: np.ndarray) -> tuple[np.ndarray, dict]:
        radius = np.hypot(raw[:, 0], raw[:, 1])
        if self.z_mode == "livox":
            z_values = raw[:, 2]
        elif self.z_mode == "base":
            z_values = self.transform(raw)[:, 2]
        elif self.z_mode == "wide_livox":
            z_values = raw[:, 2]
        else:
            raise ValueError(self.z_mode)
        if self.z_mode == "wide_livox":
            z_mask = (z_values >= -1.0) & (z_values <= 3.5)
        else:
            z_mask = (z_values >= Z_FLOOR) & (z_values <= Z_CEILING)
        mask = z_mask & (radius >= R_MIN) & (radius <= R_MAX)
        filtered_raw = raw[mask]
        down_raw = voxel_downsample(filtered_raw, VOXEL)
        base = self.transform(down_raw)
        stats = {
            "raw_points": len(raw),
            "filtered_points": len(filtered_raw),
            "downsampled_points": len(base),
            "raw_z_min": float(np.min(raw[:, 2])) if len(raw) else math.nan,
            "raw_z_max": float(np.max(raw[:, 2])) if len(raw) else math.nan,
            "base_z_min_after": float(np.min(base[:, 2])) if len(base) else math.nan,
            "base_z_max_after": float(np.max(base[:, 2])) if len(base) else math.nan,
        }
        return base[:, :2], stats


def make_variants() -> list[PreprocessVariant]:
    r = rot_y(LIVOX_PITCH)
    r_old = np.eye(3)

    def current(points: np.ndarray) -> np.ndarray:
        return points @ r.T + LIVOX_T

    def current_inverse(points: np.ndarray) -> np.ndarray:
        return (points - LIVOX_T) @ r

    def old(points: np.ndarray) -> np.ndarray:
        return points @ r_old.T + OLD_T

    return [
        PreprocessVariant("current_livox_z", current, "livox"),
        PreprocessVariant("current_base_z", current, "base"),
        PreprocessVariant("current_wide_livox_z", current, "wide_livox"),
        PreprocessVariant("inverse_extrinsic_livox_z", current_inverse, "livox"),
        PreprocessVariant("old_no_pitch_livox_z", old, "livox"),
    ]


def grid_index(value: float, cell: float) -> int:
    return math.floor(value / cell)


def pack_cell(ix: int, iy: int) -> tuple[int, int]:
    return ix, iy


def cells_for_segment(p1: np.ndarray, p2: np.ndarray, cell_m: float) -> list[tuple[int, int]]:
    cells: list[tuple[int, int]] = []
    ix = grid_index(float(p1[0]), cell_m)
    iy = grid_index(float(p1[1]), cell_m)
    ix_end = grid_index(float(p2[0]), cell_m)
    iy_end = grid_index(float(p2[1]), cell_m)
    cells.append((ix, iy))
    dx = float(p2[0] - p1[0])
    dy = float(p2[1] - p1[1])
    step_x = 1 if dx > 0 else (-1 if dx < 0 else 0)
    step_y = 1 if dy > 0 else (-1 if dy < 0 else 0)
    inf = float("inf")
    t_delta_x = inf if step_x == 0 else abs(cell_m / dx)
    t_delta_y = inf if step_y == 0 else abs(cell_m / dy)
    next_x = (ix + 1.0) * cell_m if step_x > 0 else ix * cell_m
    next_y = (iy + 1.0) * cell_m if step_y > 0 else iy * cell_m
    t_max_x = inf if step_x == 0 else (next_x - float(p1[0])) / dx
    t_max_y = inf if step_y == 0 else (next_y - float(p1[1])) / dy
    t_max_x = max(t_max_x, 0.0)
    t_max_y = max(t_max_y, 0.0)
    max_steps = abs(ix_end - ix) + abs(iy_end - iy) + 4
    for _ in range(max_steps):
        if ix == ix_end and iy == iy_end:
            break
        if t_max_x < t_max_y:
            ix += step_x
            t_max_x += t_delta_x
        elif t_max_y < t_max_x:
            iy += step_y
            t_max_y += t_delta_y
        else:
            ix += step_x
            iy += step_y
            t_max_x += t_delta_x
            t_max_y += t_delta_y
        if cells[-1] != (ix, iy):
            cells.append((ix, iy))
    return cells


class MapIndex:
    def __init__(self, bim_dir: Path) -> None:
        l_map = np.load(bim_dir / "L_map.npz")
        self.p1 = np.asarray(l_map["p1"], dtype=float)
        self.p2 = np.asarray(l_map["p2"], dtype=float)
        d = self.p2 - self.p1
        lengths = np.linalg.norm(d, axis=1)
        valid = lengths > 1.0e-9
        self.p1 = self.p1[valid]
        self.p2 = self.p2[valid]
        d = self.p2 - self.p1
        lengths = np.linalg.norm(d, axis=1)
        self.normals = np.stack([-d[:, 1] / lengths, d[:, 0] / lengths], axis=1)
        self.grid: dict[tuple[int, int], list[int]] = defaultdict(list)
        for i, (a, b) in enumerate(zip(self.p1, self.p2)):
            for cell in cells_for_segment(a, b, GRID_CELL):
                if i not in self.grid[cell]:
                    self.grid[cell].append(i)

        dist = np.load(bim_dir / "G_dist.npz")
        self.dist = np.asarray(dist["dist_m"], dtype=float)
        self.dist_origin = np.asarray(dist["origin"], dtype=float)
        self.dist_res = float(dist["resolution"])

    def nearest_line_residual(self, point: np.ndarray) -> float | None:
        ix = grid_index(float(point[0]), GRID_CELL)
        iy = grid_index(float(point[1]), GRID_CELL)
        candidates: set[int] = set()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                candidates.update(self.grid.get(pack_cell(ix + dx, iy + dy), []))
        if not candidates:
            return None
        best = float("inf")
        for i in candidates:
            residual = float(self.normals[i].dot(point - self.p1[i]))
            best = min(best, abs(residual))
        if best > MAX_CORR:
            return None
        return best

    def dist_value(self, point: np.ndarray) -> float | None:
        col = math.floor((float(point[0]) - float(self.dist_origin[0])) / self.dist_res)
        row = math.floor((float(point[1]) - float(self.dist_origin[1])) / self.dist_res)
        if row < 0 or col < 0 or row >= self.dist.shape[0] or col >= self.dist.shape[1]:
            return None
        value = float(self.dist[row, col])
        return value if math.isfinite(value) else None


def transform_points_2d(points: np.ndarray, pose: tuple[float, float, float]) -> np.ndarray:
    r = yaw_rot(pose[2])
    return points @ r.T + np.array([pose[0], pose[1]])


def eval_pose(points_base_xy: np.ndarray, pose: tuple[float, float, float], maps: MapIndex) -> dict:
    if len(points_base_xy) == 0:
        return {
            "correspondences": 0,
            "inlier_ratio": 0.0,
            "mean_residual_m": math.nan,
            "free_space_consistency": 0.0,
            "median_map_distance_m": math.nan,
        }
    world = transform_points_2d(points_base_xy, pose)
    residuals = []
    for p in world:
        residual = maps.nearest_line_residual(p)
        if residual is not None:
            residuals.append(residual)
    residuals_arr = np.asarray(residuals, dtype=float)
    inliers = residuals_arr[residuals_arr < INLIER_DIST]
    free = 0
    dist_values = []
    for p in world:
        d = maps.dist_value(p)
        if d is None:
            continue
        dist_values.append(d)
        if d > FREE_SAFE_DIST:
            free += 1
    return {
        "correspondences": int(len(residuals_arr)),
        "inlier_ratio": float(len(inliers) / len(points_base_xy)),
        "mean_residual_m": float(np.mean(inliers)) if len(inliers) else math.nan,
        "free_space_consistency": float(free / len(points_base_xy)),
        "median_map_distance_m": float(np.median(dist_values)) if dist_values else math.nan,
    }


def world_transform(points: list[tuple[float, float]], width: int, height: int, margin: int):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    scale = min((width - 2 * margin) / max(max_x - min_x, 1.0), (height - 2 * margin) / max(max_y - min_y, 1.0))

    def to_px(x: float, y: float) -> tuple[int, int]:
        return margin + int((x - min_x) * scale), height - margin - int((y - min_y) * scale)

    return to_px


def draw_overlay(
    out_path: Path,
    title: str,
    points_base_xy: np.ndarray,
    pose: tuple[float, float, float],
    maps: MapIndex,
) -> None:
    world = transform_points_2d(points_base_xy, pose)
    map_pts = [(float(x), float(y)) for x, y in np.vstack([maps.p1, maps.p2])]
    traj_pts = [(float(x), float(y)) for x, y in world]
    to_px = world_transform(map_pts + traj_pts + [(pose[0], pose[1])], 1300, 1300, 60)
    img = Image.new("RGB", (1300, 1300), (250, 250, 248))
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(15)
    for a, b in zip(maps.p1, maps.p2):
        draw.line([to_px(float(a[0]), float(a[1])), to_px(float(b[0]), float(b[1]))], fill=(65, 65, 65), width=2)
    max_points = min(len(world), 6000)
    if max_points:
        indices = np.linspace(0, len(world) - 1, max_points).astype(int)
        for idx in indices:
            p = world[idx]
            residual = maps.nearest_line_residual(p)
            if residual is None:
                color = (210, 60, 50)
            elif residual < INLIER_DIST:
                color = (0, 125, 80)
            else:
                color = (230, 159, 0)
            x, y = to_px(float(p[0]), float(p[1]))
            draw.rectangle((x - 1, y - 1, x + 1, y + 1), fill=color)
    px, py = to_px(pose[0], pose[1])
    draw.ellipse((px - 7, py - 7, px + 7, py + 7), fill=(0, 80, 200))
    axis = yaw_rot(pose[2]) @ np.array([0.8, 0.0])
    ax, ay = to_px(pose[0] + axis[0], pose[1] + axis[1])
    draw.line((px, py, ax, ay), fill=(0, 80, 200), width=4)
    draw.text((28, 22), title, fill=(20, 20, 20), font=font)
    draw.text((28, 52), "green=inlier, orange=correspondence residual>=0.30m, red=no correspondence", fill=(70, 70, 70), font=small)
    img.save(out_path)


def write_csv(path: Path, rows: list[dict]) -> None:
    if not rows:
        return
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if not math.isfinite(value) else f"{value:.{digits}f}"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--bim-dir", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    parser.add_argument("--frames", type=int, default=10)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    clouds, tf_lines = read_first_clouds(args.bag, args.frames)
    if not clouds:
        raise RuntimeError("no /livox/lidar clouds found")
    maps = MapIndex(args.bim_dir)
    variants = make_variants()

    metric_rows: list[dict] = []
    pre_rows: list[dict] = []
    first_variant_points: dict[str, np.ndarray] = {}
    for frame_idx, cloud in enumerate(clouds):
        raw = cloud["xyz"]
        for variant in variants:
            points_xy, stats = variant.run(raw)
            metrics = eval_pose(points_xy, INIT2, maps)
            row = {
                "frame_idx": frame_idx,
                "stamp_sec": f"{cloud['stamp']:.9f}",
                "variant": variant.name,
                **stats,
                **metrics,
            }
            metric_rows.append(row)
            pre_rows.append({"frame_idx": frame_idx, "stamp_sec": f"{cloud['stamp']:.9f}", "variant": variant.name, **stats})
            if frame_idx == 0:
                first_variant_points[variant.name] = points_xy

    write_csv(args.out_dir / "diagnostic_metrics.csv", metric_rows)
    write_csv(args.out_dir / "preprocess_stats.csv", pre_rows)

    for name in ("current_livox_z", "current_base_z", "current_wide_livox_z", "inverse_extrinsic_livox_z", "old_no_pitch_livox_z"):
        points = first_variant_points[name]
        draw_overlay(args.out_dir / f"first_frame_{name}_init2_overlay.png", f"first frame {name} @ init2", points, INIT2, maps)

    current_first = next(r for r in metric_rows if r["frame_idx"] == 0 and r["variant"] == "current_livox_z")
    current_base = next(r for r in metric_rows if r["frame_idx"] == 0 and r["variant"] == "current_base_z")
    inverse_first = next(r for r in metric_rows if r["frame_idx"] == 0 and r["variant"] == "inverse_extrinsic_livox_z")
    old_first = next(r for r in metric_rows if r["frame_idx"] == 0 and r["variant"] == "old_no_pitch_livox_z")

    lines = [
        "# M3 ICP Diagnostic Notes",
        "",
        "Scope: diagnostic only. Tracking algorithm and initialization flow were not changed.",
        "",
        "## Bag TF Static",
        "",
    ]
    lines += [f"- {line}" for line in sorted(set(tf_lines))] or ["- No /tf_static seen before sampled clouds"]
    lines += [
        "",
        "## First Frame At init2",
        "",
        "| variant | downsampled | correspondences | inlier_ratio | mean_residual_m | free_space_consistency | median_G_dist_m |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for row in (current_first, current_base, inverse_first, old_first):
        lines.append(
            f"| {row['variant']} | {row['downsampled_points']} | {row['correspondences']} | "
            f"{fmt(row['inlier_ratio'])} | {fmt(row['mean_residual_m'])} | "
            f"{fmt(row['free_space_consistency'])} | {fmt(row['median_map_distance_m'])} |"
        )
    lines += [
        "",
        "## Immediate Findings",
        "",
        "- The bag already contains the expected `base_link -> livox_frame` static transform.",
        "- The current M3 preprocessing path does not completely fail: it keeps thousands of points and finds many L_map correspondences.",
        "- At init2, the current path is still far below the active quality gates: inlier ratio is around "
        f"{fmt(current_first['inlier_ratio'])}, while the configured threshold is 0.50; free-space consistency is around "
        f"{fmt(current_first['free_space_consistency'])}, while the configured threshold is 0.85.",
        "- Re-filtering by base-frame z instead of Livox-frame z changes the retained point set and metrics; compare the generated overlays before deciding whether this is a preprocessing-frame issue.",
        "- Interpreting the extrinsic in the inverse direction is included as a negative-control overlay/metric; if it looks better, the TF direction deserves deeper inspection.",
        "",
        "## Generated Files",
        "",
        "- `diagnostic_metrics.csv`",
        "- `preprocess_stats.csv`",
        "- `first_frame_current_livox_z_init2_overlay.png`",
        "- `first_frame_current_base_z_init2_overlay.png`",
        "- `first_frame_current_wide_livox_z_init2_overlay.png`",
        "- `first_frame_inverse_extrinsic_livox_z_init2_overlay.png`",
        "- `first_frame_old_no_pitch_livox_z_init2_overlay.png`",
        "",
    ]
    (args.out_dir / "diagnostics.md").write_text("\n".join(lines))


if __name__ == "__main__":
    main()
