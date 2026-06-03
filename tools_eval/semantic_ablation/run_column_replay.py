#!/usr/bin/env python3
"""Offline column-specific replay for the running2 M3 trajectory.

This is a raw-frame diagnostic, not a replacement for the live localizer. It
uses the current M3 trajectory as an initial guess, reads LiDAR frames from the
bag, selects points that are already near independent BIM column cells, and
solves a weak SE(2) correction against the semantic column layer.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from bisect import bisect_left
from collections import defaultdict
from pathlib import Path
from typing import Any

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from run_semantic_ablation import (
    GridMaps,
    angle_delta,
    clearance_summary,
    fast_lio_alignment,
    finite,
    fmt,
    load_tracking_csv,
    motion_stats,
    point_to_segment_distances,
    summarize_tracking,
)


def rot2d(yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.asarray([[c, -s], [s, c]], dtype=np.float64)


def transform_points(pose: dict[str, float], points_xy: np.ndarray) -> np.ndarray:
    return points_xy @ rot2d(pose["yaw_rad"]).T + np.asarray([pose["x"], pose["y"]], dtype=np.float64)


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def pose_with_delta(pose: dict[str, float], delta: np.ndarray) -> dict[str, float]:
    out = dict(pose)
    out["x"] = float(out["x"] + delta[0])
    out["y"] = float(out["y"] + delta[1])
    out["yaw_rad"] = float(normalize_angle(out["yaw_rad"] + delta[2]))
    return out


class PointGridIndex:
    def __init__(self, points_xy: np.ndarray, cell_m: float) -> None:
        self.points = np.asarray(points_xy, dtype=np.float64)
        self.cell_m = float(cell_m)
        self.cells: dict[tuple[int, int], list[int]] = defaultdict(list)
        for idx, point in enumerate(self.points):
            key = self.key(point)
            self.cells[key].append(idx)

    def key(self, point: np.ndarray) -> tuple[int, int]:
        return (math.floor(float(point[0]) / self.cell_m), math.floor(float(point[1]) / self.cell_m))

    def nearest(self, query_xy: np.ndarray, max_dist_m: float) -> tuple[np.ndarray, np.ndarray]:
        max_dist_sq = max_dist_m * max_dist_m
        radius = max(1, int(math.ceil(max_dist_m / self.cell_m)))
        distances = np.full((query_xy.shape[0],), math.inf, dtype=np.float64)
        nearest = np.full((query_xy.shape[0], 2), math.nan, dtype=np.float64)
        for row, query in enumerate(query_xy):
            qx, qy = self.key(query)
            best_idx = -1
            best_sq = math.inf
            for ix in range(qx - radius, qx + radius + 1):
                for iy in range(qy - radius, qy + radius + 1):
                    for idx in self.cells.get((ix, iy), []):
                        diff = query - self.points[idx]
                        dist_sq = float(diff.dot(diff))
                        if dist_sq < best_sq:
                            best_sq = dist_sq
                            best_idx = idx
            if best_idx >= 0 and best_sq <= max_dist_sq:
                distances[row] = math.sqrt(best_sq)
                nearest[row] = self.points[best_idx]
        return distances, nearest


def load_lmap_segments(bim_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    data = np.load(bim_dir / "L_map.npz")
    p1 = np.asarray(data["p1"], dtype=np.float64)
    p2 = np.asarray(data["p2"], dtype=np.float64)
    length = np.linalg.norm(p2 - p1, axis=1)
    valid = length > 1.0e-9
    return p1[valid], p2[valid]


def downsample_xy(points_xy: np.ndarray, voxel_m: float) -> np.ndarray:
    if points_xy.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    keys = np.floor(points_xy / voxel_m).astype(np.int64)
    unique = np.unique(keys, axis=0)
    return (unique.astype(np.float64) + 0.5) * voxel_m


def load_column_reference(
    bim_dir: Path,
    z_min: float,
    z_max: float,
    voxel_m: float,
    min_wall_dist_m: float,
) -> dict[str, Any]:
    sem = np.load(bim_dir / "M_sem.npz")
    xyz = np.asarray(sem["xyz"], dtype=np.float64)
    labels = np.asarray(sem["label"]).astype(str)
    mask = (labels == "column") & (xyz[:, 2] >= z_min) & (xyz[:, 2] <= z_max)
    column_xy = downsample_xy(xyz[mask, :2], voxel_m)

    p1, p2 = load_lmap_segments(bim_dir)
    dist_to_wall = point_to_segment_distances(column_xy, p1, p2)
    independent_mask = dist_to_wall >= min_wall_dist_m
    independent_xy = column_xy[independent_mask]

    return {
        "all_xy": column_xy,
        "independent_xy": independent_xy,
        "dist_to_wall": dist_to_wall,
        "points_raw": int(mask.sum()),
        "cells_all": int(column_xy.shape[0]),
        "cells_independent": int(independent_xy.shape[0]),
        "independent_ratio": float(np.mean(independent_mask)) if independent_mask.size else math.nan,
        "min_wall_dist_m": min_wall_dist_m,
        "voxel_m": voxel_m,
    }


def pointcloud_xyz(msg: PointCloud2) -> np.ndarray:
    if msg.is_bigendian:
        raise RuntimeError("big-endian PointCloud2 is not supported")
    fields = {field.name: field for field in msg.fields}
    required = ("x", "y", "z")
    if any(name not in fields for name in required):
        raise RuntimeError("PointCloud2 is missing x/y/z fields")
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [fields["x"].offset, fields["y"].offset, fields["z"].offset],
            "itemsize": msg.point_step,
        }
    )
    count = int(msg.width) * int(msg.height)
    arr = np.frombuffer(msg.data, dtype=dtype, count=count)
    return np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64, copy=False)


def base_from_livox(points: np.ndarray, pitch_rad: float, translation: tuple[float, float, float]) -> np.ndarray:
    c = math.cos(pitch_rad)
    s = math.sin(pitch_rad)
    rot_y = np.asarray([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)
    return points @ rot_y.T + np.asarray(translation, dtype=np.float64)


def voxel_downsample_xyz(points: np.ndarray, voxel_m: float) -> np.ndarray:
    if points.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    keys = np.floor(points / voxel_m).astype(np.int64)
    unique, inverse = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((unique.shape[0], 3), dtype=np.float64)
    counts = np.zeros((unique.shape[0],), dtype=np.float64)
    np.add.at(sums, inverse, points)
    np.add.at(counts, inverse, 1.0)
    return sums / counts[:, None]


def preprocess_cloud(
    msg: PointCloud2,
    z_min: float,
    z_max: float,
    r_min: float,
    r_max: float,
    voxel_m: float,
    livox_pitch_rad: float,
    livox_translation: tuple[float, float, float],
) -> np.ndarray:
    xyz_livox = pointcloud_xyz(msg)
    finite_mask = np.isfinite(xyz_livox).all(axis=1)
    xyz_livox = xyz_livox[finite_mask]
    r = np.hypot(xyz_livox[:, 0], xyz_livox[:, 1])
    xyz_base = base_from_livox(xyz_livox, livox_pitch_rad, livox_translation)
    mask = (xyz_base[:, 2] >= z_min) & (xyz_base[:, 2] <= z_max) & (r >= r_min) & (r <= r_max)
    return voxel_downsample_xyz(xyz_base[mask], voxel_m)


def nearest_m3_row(rows: list[dict[str, Any]], stamps: np.ndarray, stamp: float, max_dt_s: float) -> tuple[int, dict[str, Any] | None, float]:
    idx = bisect_left(stamps, stamp)
    candidates: list[tuple[int, dict[str, Any], float]] = []
    if idx < len(rows):
        candidates.append((idx, rows[idx], abs(rows[idx]["stamp_sec"] - stamp)))
    if idx > 0:
        candidates.append((idx - 1, rows[idx - 1], abs(rows[idx - 1]["stamp_sec"] - stamp)))
    if not candidates:
        return -1, None, math.inf
    best = min(candidates, key=lambda item: item[2])
    if best[2] > max_dt_s:
        return -1, None, best[2]
    return best


def residual_stats(values: np.ndarray) -> dict[str, float]:
    finite_values = values[np.isfinite(values)]
    return {
        "mean_m": float(np.mean(finite_values)) if finite_values.size else math.nan,
        "median_m": float(np.median(finite_values)) if finite_values.size else math.nan,
        "p90_m": float(np.percentile(finite_values, 90)) if finite_values.size else math.nan,
        "count": int(finite_values.size),
    }


def solve_column_correction(
    pose0: dict[str, float],
    points_base_xy: np.ndarray,
    column_index: PointGridIndex,
    candidate_gate_m: float,
    solve_gate_m: float,
    min_corr: int,
    prior_xy_sigma_m: float,
    prior_yaw_sigma_rad: float,
    huber_m: float,
    max_final_median_m: float,
    max_iter: int,
) -> dict[str, Any]:
    if points_base_xy.size == 0:
        return {"accepted": False, "reason": "no_points", "pose": dict(pose0)}

    initial_map = transform_points(pose0, points_base_xy)
    initial_dist, _ = column_index.nearest(initial_map, candidate_gate_m)
    candidate_mask = np.isfinite(initial_dist)
    local_points = points_base_xy[candidate_mask]
    if local_points.shape[0] < min_corr:
        return {
            "accepted": False,
            "reason": "few_candidate_points",
            "pose": dict(pose0),
            "candidate_points": int(local_points.shape[0]),
        }

    pose = dict(pose0)
    initial_solve_dist, _ = column_index.nearest(transform_points(pose0, local_points), solve_gate_m)

    for _ in range(max_iter):
        map_points = transform_points(pose, local_points)
        distances, nearest = column_index.nearest(map_points, solve_gate_m)
        mask = np.isfinite(distances)
        if int(np.count_nonzero(mask)) < min_corr:
            break

        hessian = np.zeros((3, 3), dtype=np.float64)
        gradient = np.zeros((3,), dtype=np.float64)
        yaw = pose["yaw_rad"]
        c = math.cos(yaw)
        s = math.sin(yaw)
        for p_local, p_map, ref, dist in zip(local_points[mask], map_points[mask], nearest[mask], distances[mask]):
            residual = p_map - ref
            weight = 1.0 if dist <= huber_m else huber_m / max(dist, 1.0e-9)
            yaw_term = np.asarray([-s * p_local[0] - c * p_local[1], c * p_local[0] - s * p_local[1]])
            jac = np.asarray([[1.0, 0.0, yaw_term[0]], [0.0, 1.0, yaw_term[1]]], dtype=np.float64)
            hessian += weight * (jac.T @ jac)
            gradient += weight * (jac.T @ residual)

        pose_residual = np.asarray(
            [pose["x"] - pose0["x"], pose["y"] - pose0["y"], angle_delta(pose["yaw_rad"], pose0["yaw_rad"])],
            dtype=np.float64,
        )
        prior_weights = np.asarray(
            [1.0 / (prior_xy_sigma_m**2), 1.0 / (prior_xy_sigma_m**2), 1.0 / (prior_yaw_sigma_rad**2)],
            dtype=np.float64,
        )
        hessian += np.diag(prior_weights)
        gradient += prior_weights * pose_residual

        try:
            delta = -np.linalg.solve(hessian, gradient)
        except np.linalg.LinAlgError:
            break
        delta_xy = float(np.linalg.norm(delta[:2]))
        if delta_xy > 0.05:
            delta[:2] *= 0.05 / delta_xy
        if abs(delta[2]) > 0.03:
            delta[2] = math.copysign(0.03, delta[2])
        pose = pose_with_delta(pose, delta)
        if float(np.linalg.norm(delta[:2])) < 1.0e-4 and abs(float(delta[2])) < 1.0e-4:
            break

    final_dist, _ = column_index.nearest(transform_points(pose, local_points), solve_gate_m)
    final_count = int(np.count_nonzero(np.isfinite(final_dist)))
    delta_xy = math.hypot(pose["x"] - pose0["x"], pose["y"] - pose0["y"])
    delta_yaw = abs(angle_delta(pose["yaw_rad"], pose0["yaw_rad"]))
    init_stats = residual_stats(initial_solve_dist)
    final_stats = residual_stats(final_dist)
    accept_failures: list[str] = []
    if final_count < min_corr:
        accept_failures.append("few_final_correspondences")
    if not (final_stats["median_m"] <= max_final_median_m):
        accept_failures.append("high_final_column_residual")
    if delta_xy > 0.20:
        accept_failures.append("large_delta_xy")
    if math.degrees(delta_yaw) > 5.0:
        accept_failures.append("large_delta_yaw")
    accepted = not accept_failures
    return {
        "accepted": bool(accepted),
        "reason": "accepted" if accepted else "+".join(accept_failures),
        "pose": pose if accepted else dict(pose0),
        "candidate_points": int(local_points.shape[0]),
        "corr_initial": int(init_stats["count"]),
        "corr_final": int(final_count),
        "initial_residual": init_stats,
        "final_residual": final_stats,
        "delta_xy_m": float(delta_xy),
        "delta_yaw_deg": float(math.degrees(delta_yaw)),
    }


def replay_bag(args: argparse.Namespace, m3_rows: list[dict[str, Any]], column_index: PointGridIndex) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    corrected_rows = [dict(row) for row in m3_rows]
    stamps = np.asarray([row["stamp_sec"] for row in m3_rows], dtype=np.float64)
    replay_rows: list[dict[str, Any]] = []
    processed_indices: set[int] = set()

    storage_options = rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    frame_idx = -1
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != args.topic:
            continue
        frame_idx += 1
        if args.frame_stride > 1 and frame_idx % args.frame_stride != 0:
            continue
        if args.max_frames > 0 and len(replay_rows) >= args.max_frames:
            break

        msg = deserialize_message(data, PointCloud2)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.0e-9
        row_idx, m3, dt = nearest_m3_row(m3_rows, stamps, stamp, args.max_m3_dt_s)
        if m3 is None or m3.get("status") != "SUCCESS" or row_idx in processed_indices:
            continue

        points_base = preprocess_cloud(
            msg,
            args.z_min,
            args.z_max,
            args.r_min,
            args.r_max,
            args.voxel,
            args.livox_pitch,
            (args.livox_x, args.livox_y, args.livox_z),
        )
        result = solve_column_correction(
            m3,
            points_base[:, :2],
            column_index,
            args.candidate_gate,
            args.solve_gate,
            args.min_corr,
            args.prior_xy_sigma,
            args.prior_yaw_sigma,
            args.huber,
            args.max_final_median,
            args.max_iter,
        )
        result_row = {
            "frame_idx": frame_idx,
            "stamp_sec": stamp,
            "m3_stamp_sec": m3["stamp_sec"],
            "dt_m3_s": dt,
            "input_points": int(points_base.shape[0]),
            **{k: v for k, v in result.items() if k != "pose"},
        }
        if isinstance(result.get("initial_residual"), dict):
            result_row["initial_residual_median_m"] = result["initial_residual"].get("median_m", math.nan)
            result_row["initial_residual_mean_m"] = result["initial_residual"].get("mean_m", math.nan)
        if isinstance(result.get("final_residual"), dict):
            result_row["final_residual_median_m"] = result["final_residual"].get("median_m", math.nan)
            result_row["final_residual_mean_m"] = result["final_residual"].get("mean_m", math.nan)
        replay_rows.append(result_row)
        if result["accepted"]:
            corrected = corrected_rows[row_idx]
            corrected.update(result["pose"])
            corrected["column_corrected"] = True
            corrected["column_delta_xy_m"] = result.get("delta_xy_m", math.nan)
            corrected["column_delta_yaw_deg"] = result.get("delta_yaw_deg", math.nan)
            corrected_rows[row_idx] = corrected
        processed_indices.add(row_idx)

    for row in corrected_rows:
        row.setdefault("column_corrected", False)
        row.setdefault("column_delta_xy_m", 0.0)
        row.setdefault("column_delta_yaw_deg", 0.0)
    return corrected_rows, replay_rows


def write_corrected_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    fieldnames = [
        "stamp_sec",
        "x",
        "y",
        "yaw_rad",
        "status",
        "confidence",
        "inlier_ratio",
        "mean_residual_m",
        "free_space_consistency",
        "column_corrected",
        "column_delta_xy_m",
        "column_delta_yaw_deg",
    ]
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})


def jsonable(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, list):
        return [jsonable(v) for v in value]
    if isinstance(value, tuple):
        return [jsonable(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    return value


def replay_summary(replay_rows: list[dict[str, Any]]) -> dict[str, Any]:
    accepted = [row for row in replay_rows if row.get("accepted")]
    candidate_points = np.asarray([row.get("candidate_points", math.nan) for row in replay_rows], dtype=np.float64)
    corr_final = np.asarray([row.get("corr_final", math.nan) for row in replay_rows], dtype=np.float64)
    initial_median = np.asarray([row.get("initial_residual_median_m", math.nan) for row in replay_rows], dtype=np.float64)
    final_median = np.asarray([row.get("final_residual_median_m", math.nan) for row in replay_rows], dtype=np.float64)
    deltas = np.asarray([row.get("delta_xy_m", math.nan) for row in accepted], dtype=np.float64)
    yaw_deltas = np.asarray([row.get("delta_yaw_deg", math.nan) for row in accepted], dtype=np.float64)

    def finite_stat(values: np.ndarray, fn: str) -> float:
        values = values[np.isfinite(values)]
        if not values.size:
            return math.nan
        if fn == "mean":
            return float(np.mean(values))
        if fn == "median":
            return float(np.median(values))
        if fn == "p95":
            return float(np.percentile(values, 95))
        if fn == "max":
            return float(np.max(values))
        raise ValueError(fn)

    return {
        "processed_frames": len(replay_rows),
        "accepted_frames": len(accepted),
        "accepted_ratio": len(accepted) / len(replay_rows) if replay_rows else math.nan,
        "candidate_points_median": finite_stat(candidate_points, "median"),
        "corr_final_median": finite_stat(corr_final, "median"),
        "initial_column_residual_median_m": finite_stat(initial_median, "median"),
        "final_column_residual_median_m": finite_stat(final_median, "median"),
        "accepted_delta_xy_mean_m": finite_stat(deltas, "mean"),
        "accepted_delta_xy_median_m": finite_stat(deltas, "median"),
        "accepted_delta_xy_p95_m": finite_stat(deltas, "p95"),
        "accepted_delta_xy_max_m": finite_stat(deltas, "max"),
        "accepted_delta_yaw_mean_deg": finite_stat(yaw_deltas, "mean"),
        "accepted_delta_yaw_p95_deg": finite_stat(yaw_deltas, "p95"),
    }


def make_markdown(summary: dict[str, Any]) -> str:
    base = summary["baseline_tracking"]
    corr = summary["corrected_tracking"]
    replay = summary["replay"]
    col = summary["column_reference"]
    base_motion = base["success_motion"]
    corr_motion = corr["success_motion"]
    base_fast = summary.get("baseline_fast_lio")
    corr_fast = summary.get("corrected_fast_lio")
    self_check = summary["corrected_self_check"]

    lines = [
        "# Running2 Column Replay Ablation",
        "",
        "Scope: offline raw-frame replay. It does not modify `bim_localizer` and uses the existing M3 trajectory as the initial pose.",
        "",
        "## Inputs",
        "",
        f"- Bag: `{summary['bag']}`",
        f"- M3 CSV: `{summary['m3_csv']}`",
        f"- BIM dir: `{summary['bim_dir']}`",
        f"- FAST-LIO CSV: `{summary['fast_lio_csv']}`",
        "",
        "## Column Reference",
        "",
        "| metric | value |",
        "| --- | ---: |",
        f"| raw column points in z band | {col['points_raw']} |",
        f"| all column xy cells | {col['cells_all']} |",
        f"| independent column xy cells | {col['cells_independent']} |",
        f"| independent ratio | {fmt(col['independent_ratio'])} |",
        f"| min wall distance for independent cells | {fmt(col['min_wall_dist_m'])} m |",
        "",
        "## Replay Evidence",
        "",
        "| metric | value |",
        "| --- | ---: |",
        f"| processed LiDAR frames | {replay['processed_frames']} |",
        f"| accepted column corrections | {replay['accepted_frames']} |",
        f"| accepted ratio | {fmt(replay['accepted_ratio'])} |",
        f"| candidate points median | {fmt(replay['candidate_points_median'], 1)} |",
        f"| final column correspondences median | {fmt(replay['corr_final_median'], 1)} |",
        f"| column residual median before / after | {fmt(replay['initial_column_residual_median_m'])} / {fmt(replay['final_column_residual_median_m'])} m |",
        f"| accepted delta xy mean / p95 / max | {fmt(replay['accepted_delta_xy_mean_m'])} / {fmt(replay['accepted_delta_xy_p95_m'])} / {fmt(replay['accepted_delta_xy_max_m'])} m |",
        f"| accepted delta yaw mean / p95 | {fmt(replay['accepted_delta_yaw_mean_deg'])} / {fmt(replay['accepted_delta_yaw_p95_deg'])} deg |",
        "",
        "## Trajectory Comparison",
        "",
        "| metric | baseline M3 | column replay |",
        "| --- | ---: | ---: |",
        f"| SUCCESS frames | {base['status_counts'].get('SUCCESS', 0)} | {corr['status_counts'].get('SUCCESS', 0)} |",
        f"| SUCCESS path length | {fmt(base_motion.get('path_length_m', math.nan), 2)} m | {fmt(corr_motion.get('path_length_m', math.nan), 2)} m |",
        f"| max step | {fmt(base_motion.get('max_step_m', math.nan))} m | {fmt(corr_motion.get('max_step_m', math.nan))} m |",
        f"| max speed | {fmt(base_motion.get('max_speed_mps', math.nan), 2)} m/s | {fmt(corr_motion.get('max_speed_mps', math.nan), 2)} m/s |",
        f"| max yaw step | {fmt(base_motion.get('max_yaw_step_deg', math.nan), 2)} deg | {fmt(corr_motion.get('max_yaw_step_deg', math.nan), 2)} deg |",
        "",
        "## Corrected Self-Check",
        "",
        "| metric | value |",
        "| --- | ---: |",
        f"| pose clearance min / p05 / median | {fmt(self_check['pose_clearance_min_m'])} / {fmt(self_check['pose_clearance_p05_m'])} / {fmt(self_check['pose_clearance_median_m'])} m |",
        f"| segment collision samples | {self_check['segment_collision_sample_count']} / {self_check['segment_sample_count']} |",
        f"| bad segments | {self_check['bad_segment_count']} |",
        "",
    ]
    if base_fast and corr_fast:
        lines += [
            "## FAST-LIO Alignment",
            "",
            "| metric | baseline M3 | column replay |",
            "| --- | ---: | ---: |",
            f"| pairs | {base_fast['pairs']} | {corr_fast['pairs']} |",
            f"| xy error mean | {fmt(base_fast['xy_error_mean_m'])} m | {fmt(corr_fast['xy_error_mean_m'])} m |",
            f"| xy error median | {fmt(base_fast['xy_error_median_m'])} m | {fmt(corr_fast['xy_error_median_m'])} m |",
            f"| xy error p95 | {fmt(base_fast['xy_error_p95_m'])} m | {fmt(corr_fast['xy_error_p95_m'])} m |",
            f"| final xy error | {fmt(base_fast['xy_error_final_m'])} m | {fmt(corr_fast['xy_error_final_m'])} m |",
            "",
        ]
    lines += [
        "## Conclusion",
        "",
    ]
    if replay["accepted_frames"] == 0:
        lines.append("- No column corrections passed the acceptance gates; this does not support adding column constraints yet.")
    else:
        path_delta = corr_motion.get("path_length_m", math.nan) - base_motion.get("path_length_m", math.nan)
        fast_delta = math.nan
        if base_fast and corr_fast:
            fast_delta = corr_fast["xy_error_mean_m"] - base_fast["xy_error_mean_m"]
        lines.append(
            f"- Column constraints changed {replay['accepted_frames']} frames. Path length delta is {fmt(path_delta, 2)} m"
            + (f"; FAST-LIO mean-error delta is {fmt(fast_delta)} m." if finite(fast_delta) else ".")
        )
        if finite(path_delta) and path_delta < -0.25 and (not finite(fast_delta) or fast_delta <= 0.0):
            lines.append("- This is a positive signal; a guarded column factor is worth testing in the live localizer.")
        else:
            lines.append("- This is not a clean positive signal; keep column constraints offline until raw-frame evidence improves.")
    lines += [
        "",
        "## Limitations",
        "",
        "- The replay does not perform IMU yaw deskew, while the current best M3 run does.",
        "- Scan points are selected by proximity to BIM columns under the baseline pose; this is an ablation, not scan-side semantic classification.",
        "- The corrected trajectory reuses the existing M3 status and quality fields; only pose and path/FAST-LIO/self-check metrics are recomputed.",
        "",
    ]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", type=Path, default=Path("rosbag/running2"))
    parser.add_argument("--topic", default="/livox/lidar")
    parser.add_argument(
        "--m3-csv",
        type=Path,
        default=Path("outputs123/m3_icp_eval/running2_opt_init/imu_yaw_deskew_motion_prior/m3_tracking.csv"),
    )
    parser.add_argument("--bim-dir", type=Path, default=Path("bim_offline/output"))
    parser.add_argument("--fast-lio-csv", type=Path, default=Path("outputs123/fast_lio/running2_timestamp/fast_lio_odom.csv"))
    parser.add_argument("--out-dir", type=Path, default=Path("outputs123/m3_icp_eval/running2_opt_init/column_replay"))
    parser.add_argument("--max-m3-dt-s", type=float, default=0.055)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--z-min", type=float, default=0.20)
    parser.add_argument("--z-max", type=float, default=2.50)
    parser.add_argument("--r-min", type=float, default=0.5)
    parser.add_argument("--r-max", type=float, default=12.0)
    parser.add_argument("--voxel", type=float, default=0.10)
    parser.add_argument("--column-voxel", type=float, default=0.10)
    parser.add_argument("--independent-column-wall-dist", type=float, default=0.50)
    parser.add_argument("--grid-cell", type=float, default=0.30)
    parser.add_argument("--candidate-gate", type=float, default=0.45)
    parser.add_argument("--solve-gate", type=float, default=0.30)
    parser.add_argument("--min-corr", type=int, default=30)
    parser.add_argument("--prior-xy-sigma", type=float, default=0.15)
    parser.add_argument("--prior-yaw-sigma", type=float, default=0.08)
    parser.add_argument("--huber", type=float, default=0.12)
    parser.add_argument("--max-final-median", type=float, default=0.20)
    parser.add_argument("--max-iter", type=int, default=6)
    parser.add_argument("--livox-x", type=float, default=0.12057)
    parser.add_argument("--livox-y", type=float, default=0.02329)
    parser.add_argument("--livox-z", type=float, default=0.30881)
    parser.add_argument("--livox-pitch", type=float, default=0.5139946)
    parser.add_argument("--robot-radius", type=float, default=0.20)
    parser.add_argument("--segment-step", type=float, default=0.05)
    parser.add_argument("--fast-lio-max-dt", type=float, default=0.075)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    m3_rows = load_tracking_csv(args.m3_csv)
    column_ref = load_column_reference(
        args.bim_dir,
        args.z_min,
        args.z_max,
        args.column_voxel,
        args.independent_column_wall_dist,
    )
    if column_ref["independent_xy"].shape[0] == 0:
        raise RuntimeError("no independent column cells were found")
    column_index = PointGridIndex(column_ref["independent_xy"], args.grid_cell)
    corrected_rows, replay_rows = replay_bag(args, m3_rows, column_index)

    corrected_csv = args.out_dir / "column_replay_tracking.csv"
    replay_csv = args.out_dir / "column_replay_frames.csv"
    write_corrected_csv(corrected_csv, corrected_rows)
    with replay_csv.open("w", newline="") as stream:
        fieldnames = [
            "frame_idx",
            "stamp_sec",
            "m3_stamp_sec",
            "dt_m3_s",
            "input_points",
            "accepted",
            "reason",
            "candidate_points",
            "corr_initial",
            "corr_final",
            "delta_xy_m",
            "delta_yaw_deg",
            "initial_residual_median_m",
            "final_residual_median_m",
        ]
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        for row in replay_rows:
            writer.writerow({key: row.get(key, "") for key in fieldnames})

    maps = GridMaps(args.bim_dir)
    success_corrected = [row for row in corrected_rows if row.get("status") == "SUCCESS"]
    summary = {
        "bag": str(args.bag),
        "topic": args.topic,
        "m3_csv": str(args.m3_csv),
        "bim_dir": str(args.bim_dir),
        "fast_lio_csv": str(args.fast_lio_csv),
        "corrected_csv": str(corrected_csv),
        "replay_csv": str(replay_csv),
        "params": vars(args),
        "column_reference": {k: v for k, v in column_ref.items() if not isinstance(v, np.ndarray)},
        "baseline_tracking": summarize_tracking(m3_rows),
        "corrected_tracking": summarize_tracking(corrected_rows),
        "replay": replay_summary(replay_rows),
        "corrected_self_check": clearance_summary(success_corrected, maps, args.robot_radius, args.segment_step),
        "baseline_fast_lio": fast_lio_alignment(m3_rows, args.fast_lio_csv, args.fast_lio_max_dt),
        "corrected_fast_lio": fast_lio_alignment(corrected_rows, args.fast_lio_csv, args.fast_lio_max_dt),
    }
    (args.out_dir / "column_replay_summary.json").write_text(
        json.dumps(jsonable(summary), indent=2, ensure_ascii=False) + "\n"
    )
    (args.out_dir / "column_replay_summary.md").write_text(make_markdown(summary))
    print(f"wrote {args.out_dir / 'column_replay_summary.md'}")


if __name__ == "__main__":
    main()
