#!/usr/bin/env python3
"""Offline Yin-style semantic ICP baseline for running2.

The paper baseline we want to approximate is: BIM semantic point-cloud map,
scan-by-scan ICP, semantic element selection, and previous pose as the initial
guess. This script keeps the implementation offline and SE(2) so it can be
compared directly against the current M3 localizer outputs.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

from run_semantic_ablation import (
    GridMaps,
    clearance_summary,
    fast_lio_alignment,
    finite,
    fmt,
    load_tracking_csv,
    motion_stats,
    summarize_tracking,
)


def normalize_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def angle_delta(to_angle: float, from_angle: float) -> float:
    return normalize_angle(to_angle - from_angle)


def rot2d(yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.asarray([[c, -s], [s, c]], dtype=np.float64)


def transform_points(pose: dict[str, float], points_xy: np.ndarray) -> np.ndarray:
    return points_xy @ rot2d(pose["yaw_rad"]).T + np.asarray([pose["x"], pose["y"]], dtype=np.float64)


def pose_with_delta(pose: dict[str, float], delta: np.ndarray) -> dict[str, float]:
    return {
        "x": float(pose["x"] + delta[0]),
        "y": float(pose["y"] + delta[1]),
        "yaw_rad": float(normalize_angle(pose["yaw_rad"] + delta[2])),
    }


class SemanticMapIndex:
    def __init__(self, points_xy: np.ndarray, normals_xy: np.ndarray, labels: np.ndarray, cell_m: float) -> None:
        self.points = np.asarray(points_xy, dtype=np.float64)
        self.normals = np.asarray(normals_xy, dtype=np.float64)
        self.labels = np.asarray(labels).astype(str)
        self.cell_m = float(cell_m)
        self.cells: dict[tuple[int, int], list[int]] = defaultdict(list)
        for idx, point in enumerate(self.points):
            self.cells[self.key(point)].append(idx)

    def key(self, point: np.ndarray) -> tuple[int, int]:
        return (math.floor(float(point[0]) / self.cell_m), math.floor(float(point[1]) / self.cell_m))

    def nearest(self, query_xy: np.ndarray, max_dist_m: float) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        max_dist_sq = max_dist_m * max_dist_m
        radius = max(1, int(math.ceil(max_dist_m / self.cell_m)))
        distances = np.full((query_xy.shape[0],), math.inf, dtype=np.float64)
        nearest = np.full((query_xy.shape[0], 2), math.nan, dtype=np.float64)
        normals = np.full((query_xy.shape[0], 2), math.nan, dtype=np.float64)
        labels = np.full((query_xy.shape[0],), "", dtype="<U16")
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
                normals[row] = self.normals[best_idx]
                labels[row] = self.labels[best_idx]
        return distances, nearest, normals, labels


def downsample_semantic_map(
    xyz: np.ndarray,
    normals: np.ndarray,
    labels: np.ndarray,
    selected_labels: set[str],
    z_min: float,
    z_max: float,
    voxel_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    label_mask = np.isin(labels.astype(str), list(selected_labels))
    normal_xy = np.asarray(normals[:, :2], dtype=np.float64)
    normal_norm = np.linalg.norm(normal_xy, axis=1)
    mask = (
        label_mask
        & (xyz[:, 2] >= z_min)
        & (xyz[:, 2] <= z_max)
        & np.isfinite(xyz).all(axis=1)
        & np.isfinite(normal_xy).all(axis=1)
        & (normal_norm > 0.20)
    )
    pts = np.asarray(xyz[mask, :2], dtype=np.float64)
    nrm = normal_xy[mask] / normal_norm[mask, None]
    lbl = labels[mask].astype(str)
    if pts.size == 0:
        raise RuntimeError("selected semantic map is empty")

    keys = np.floor(pts / voxel_m).astype(np.int64)
    buckets: dict[tuple[int, int], list[int]] = defaultdict(list)
    for idx, key in enumerate(keys):
        buckets[(int(key[0]), int(key[1]))].append(idx)

    out_pts: list[np.ndarray] = []
    out_normals: list[np.ndarray] = []
    out_labels: list[str] = []
    for members in buckets.values():
        member_arr = np.asarray(members, dtype=np.int64)
        point = np.mean(pts[member_arr], axis=0)
        normal = np.mean(nrm[member_arr], axis=0)
        norm = float(np.linalg.norm(normal))
        if norm <= 1.0e-9:
            continue
        counts = Counter(lbl[member_arr].tolist())
        out_pts.append(point)
        out_normals.append(normal / norm)
        out_labels.append(counts.most_common(1)[0][0])
    return np.vstack(out_pts), np.vstack(out_normals), np.asarray(out_labels, dtype="<U16")


def load_semantic_map(
    bim_dir: Path,
    selected_labels: set[str],
    z_min: float,
    z_max: float,
    voxel_m: float,
    grid_cell_m: float,
) -> tuple[SemanticMapIndex, dict[str, Any]]:
    sem = np.load(bim_dir / "M_sem.npz")
    xyz = np.asarray(sem["xyz"], dtype=np.float64)
    normals = np.asarray(sem["normals"], dtype=np.float64)
    labels = np.asarray(sem["label"]).astype(str)
    points_xy, normals_xy, labels_ds = downsample_semantic_map(
        xyz, normals, labels, selected_labels, z_min, z_max, voxel_m
    )
    counts = Counter(labels_ds.tolist())
    index = SemanticMapIndex(points_xy, normals_xy, labels_ds, grid_cell_m)
    return index, {
        "selected_labels": sorted(selected_labels),
        "raw_label_counts": dict(Counter(labels.tolist())),
        "map_points_downsampled": int(points_xy.shape[0]),
        "downsampled_label_counts": dict(counts),
        "semantic_voxel_m": voxel_m,
        "grid_cell_m": grid_cell_m,
    }


def pointcloud_xyz(msg: PointCloud2) -> np.ndarray:
    if msg.is_bigendian:
        raise RuntimeError("big-endian PointCloud2 is not supported")
    fields = {field.name: field for field in msg.fields}
    if any(name not in fields for name in ("x", "y", "z")):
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
    max_points: int,
) -> np.ndarray:
    xyz_livox = pointcloud_xyz(msg)
    finite_mask = np.isfinite(xyz_livox).all(axis=1)
    xyz_livox = xyz_livox[finite_mask]
    r = np.hypot(xyz_livox[:, 0], xyz_livox[:, 1])
    xyz_base = base_from_livox(xyz_livox, livox_pitch_rad, livox_translation)
    mask = (xyz_base[:, 2] >= z_min) & (xyz_base[:, 2] <= z_max) & (r >= r_min) & (r <= r_max)
    downsampled = voxel_downsample_xyz(xyz_base[mask], voxel_m)
    if max_points > 0 and downsampled.shape[0] > max_points:
        idx = np.linspace(0, downsampled.shape[0] - 1, max_points).astype(np.int64)
        downsampled = downsampled[idx]
    return downsampled


def build_icp_system(
    pose: dict[str, float],
    points_xy: np.ndarray,
    sem_index: SemanticMapIndex,
    max_corr_m: float,
    huber_m: float,
    inlier_m: float,
) -> dict[str, Any]:
    map_points = transform_points(pose, points_xy)
    distances, nearest, normals, labels = sem_index.nearest(map_points, max_corr_m)
    mask = np.isfinite(distances) & np.isfinite(normals).all(axis=1)
    hessian = np.zeros((3, 3), dtype=np.float64)
    gradient = np.zeros((3,), dtype=np.float64)
    residuals: list[float] = []
    label_counts: Counter[str] = Counter()
    yaw = pose["yaw_rad"]
    c = math.cos(yaw)
    s = math.sin(yaw)
    for p_local, p_map, ref, normal, label in zip(points_xy[mask], map_points[mask], nearest[mask], normals[mask], labels[mask]):
        residual = float(normal.dot(p_map - ref))
        abs_residual = abs(residual)
        weight = 1.0 if abs_residual <= huber_m else huber_m / max(abs_residual, 1.0e-9)
        yaw_term = np.asarray([-s * p_local[0] - c * p_local[1], c * p_local[0] - s * p_local[1]])
        jac = np.asarray([normal[0], normal[1], float(normal.dot(yaw_term))], dtype=np.float64)
        hessian += weight * np.outer(jac, jac)
        gradient += weight * jac * residual
        residuals.append(abs_residual)
        label_counts[str(label)] += 1

    residual_arr = np.asarray(residuals, dtype=np.float64)
    correspondences = int(residual_arr.size)
    return {
        "hessian": hessian,
        "gradient": gradient,
        "residuals": residual_arr,
        "correspondences": correspondences,
        "inliers": int(np.count_nonzero(residual_arr <= inlier_m)) if correspondences else 0,
        "mean_residual_m": float(np.mean(residual_arr[residual_arr <= inlier_m]))
        if np.any(residual_arr <= inlier_m)
        else math.inf,
        "median_residual_m": float(np.median(residual_arr)) if correspondences else math.inf,
        "label_counts": dict(label_counts),
    }


def solve_semantic_icp(
    initial_pose: dict[str, float],
    points_xy: np.ndarray,
    sem_index: SemanticMapIndex,
    max_iter: int,
    max_corr_m: float,
    huber_m: float,
    inlier_m: float,
    conv_xy_m: float,
    conv_yaw_rad: float,
    max_delta_xy_m: float,
    max_delta_yaw_rad: float,
) -> tuple[dict[str, float], dict[str, Any]]:
    pose = dict(initial_pose)
    last_stats: dict[str, Any] = {}
    iterations = 0
    for iterations in range(1, max_iter + 1):
        stats = build_icp_system(pose, points_xy, sem_index, max_corr_m, huber_m, inlier_m)
        last_stats = stats
        if stats["correspondences"] < 30:
            break
        hessian = stats["hessian"] + np.eye(3) * 1.0e-8
        try:
            delta = -np.linalg.solve(hessian, stats["gradient"])
        except np.linalg.LinAlgError:
            break
        delta_xy = float(np.linalg.norm(delta[:2]))
        if delta_xy > max_delta_xy_m:
            delta[:2] *= max_delta_xy_m / delta_xy
        if abs(delta[2]) > max_delta_yaw_rad:
            delta[2] = math.copysign(max_delta_yaw_rad, delta[2])
        pose = pose_with_delta(pose, delta)
        if float(np.linalg.norm(delta[:2])) < conv_xy_m and abs(float(delta[2])) < conv_yaw_rad:
            break
    final_stats = build_icp_system(pose, points_xy, sem_index, max_corr_m, huber_m, inlier_m)
    final_stats["iterations"] = iterations
    return pose, final_stats


def status_from_stats(stats: dict[str, Any], points_count: int, min_corr: int, inlier_thresh: float, residual_thresh_m: float) -> str:
    corr = int(stats.get("correspondences", 0))
    if corr < min_corr:
        return "FAILURE"
    inlier_ratio = stats.get("inliers", 0) / max(corr, 1)
    if inlier_ratio < inlier_thresh or not (stats.get("mean_residual_m", math.inf) < residual_thresh_m):
        return "AMBIGUOUS"
    if points_count <= 0:
        return "FAILURE"
    return "SUCCESS"


def replay_variant(args: argparse.Namespace, variant: str, labels: set[str]) -> dict[str, Any]:
    sem_index, map_info = load_semantic_map(
        args.bim_dir,
        labels,
        args.z_min,
        args.z_max,
        args.semantic_voxel,
        args.grid_cell,
    )
    out_dir = args.out_dir / variant
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "semantic_tracking.csv"

    storage_options = rosbag2_py.StorageOptions(uri=str(args.bag), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions("cdr", "cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    rows: list[dict[str, Any]] = []
    last_success_pose = {
        "x": args.initial_x,
        "y": args.initial_y,
        "yaw_rad": args.initial_yaw,
    }
    frame_idx = -1
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != args.topic:
            continue
        frame_idx += 1
        if args.frame_stride > 1 and frame_idx % args.frame_stride != 0:
            continue
        if args.max_frames > 0 and len(rows) >= args.max_frames:
            break
        msg = deserialize_message(data, PointCloud2)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1.0e-9
        points = preprocess_cloud(
            msg,
            args.z_min,
            args.z_max,
            args.r_min,
            args.r_max,
            args.voxel,
            args.livox_pitch,
            (args.livox_x, args.livox_y, args.livox_z),
            args.max_points,
        )
        if points.shape[0] == 0:
            pose = dict(last_success_pose)
            stats = {
                "correspondences": 0,
                "inliers": 0,
                "mean_residual_m": math.inf,
                "median_residual_m": math.inf,
                "iterations": 0,
                "label_counts": {},
            }
            status = "FAILURE"
        else:
            pose, stats = solve_semantic_icp(
                last_success_pose,
                points[:, :2],
                sem_index,
                args.max_iter,
                args.max_corr,
                args.huber,
                args.inlier_dist,
                args.conv_xy,
                args.conv_yaw,
                args.max_delta_xy,
                args.max_delta_yaw,
            )
            status = status_from_stats(
                stats,
                points.shape[0],
                args.min_corr,
                args.inlier_ratio_thresh,
                args.mean_residual_thresh,
            )
            if status == "SUCCESS":
                last_success_pose = dict(pose)
        corr = int(stats.get("correspondences", 0))
        inliers = int(stats.get("inliers", 0))
        label_counts = stats.get("label_counts", {})
        rows.append(
            {
                "stamp_sec": stamp,
                "x": pose["x"],
                "y": pose["y"],
                "yaw_rad": pose["yaw_rad"],
                "status": status,
                "confidence": (inliers / max(corr, 1)) * math.exp(-stats.get("mean_residual_m", math.inf) / 0.15)
                if corr > 0 and finite(stats.get("mean_residual_m", math.inf))
                else 0.0,
                "num_correspondences": corr,
                "num_candidates_passed": corr,
                "failure_reason": "" if status == "SUCCESS" else "semantic_icp_quality",
                "inlier_ratio": inliers / max(corr, 1),
                "mean_residual_m": stats.get("mean_residual_m", math.inf),
                "median_residual_m": stats.get("median_residual_m", math.inf),
                "cov_trace": math.nan,
                "free_space_consistency": math.nan,
                "input_points": int(points.shape[0]),
                "icp_iterations": int(stats.get("iterations", 0)),
                "wall_corr": int(label_counts.get("wall", 0)),
                "column_corr": int(label_counts.get("column", 0)),
                "door_corr": int(label_counts.get("door", 0)),
            }
        )

    fieldnames = [
        "stamp_sec",
        "x",
        "y",
        "yaw_rad",
        "status",
        "confidence",
        "num_correspondences",
        "num_candidates_passed",
        "failure_reason",
        "inlier_ratio",
        "mean_residual_m",
        "median_residual_m",
        "cov_trace",
        "free_space_consistency",
        "input_points",
        "icp_iterations",
        "wall_corr",
        "column_corr",
        "door_corr",
    ]
    with csv_path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    tracking_rows = load_tracking_csv(csv_path)
    success_rows = [row for row in tracking_rows if row["status"] == "SUCCESS"]
    maps = GridMaps(args.bim_dir)
    summary = {
        "variant": variant,
        "labels": sorted(labels),
        "tracking_csv": str(csv_path),
        "map_info": map_info,
        "tracking": summarize_tracking(tracking_rows),
        "self_check_success": clearance_summary(success_rows, maps, args.robot_radius, args.segment_step),
        "fast_lio_alignment": fast_lio_alignment(tracking_rows, args.fast_lio_csv, args.fast_lio_max_dt),
    }
    (out_dir / "semantic_summary.json").write_text(json.dumps(jsonable(summary), indent=2, ensure_ascii=False) + "\n")
    return summary


def jsonable(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): jsonable(v) for k, v in value.items()}
    if isinstance(value, list):
        return [jsonable(v) for v in value]
    if isinstance(value, tuple):
        return [jsonable(v) for v in value]
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.integer):
        return int(value)
    if isinstance(value, np.floating):
        return float(value)
    return value


def row_metric(summary: dict[str, Any], key: str) -> float:
    if key == "path":
        return summary["tracking"]["success_motion"].get("path_length_m", math.nan)
    if key == "success":
        return summary["tracking"]["status_counts"].get("SUCCESS", 0)
    if key == "ambiguous":
        return summary["tracking"]["status_counts"].get("AMBIGUOUS", 0)
    if key == "failure":
        return summary["tracking"]["status_counts"].get("FAILURE", 0)
    if key == "residual":
        return summary["tracking"].get("residual_mean_m", math.nan)
    if key == "inlier":
        return summary["tracking"].get("inlier_ratio_mean", math.nan)
    if key == "fast_mean":
        fast = summary.get("fast_lio_alignment") or {}
        return fast.get("xy_error_mean_m", math.nan)
    if key == "fast_p95":
        fast = summary.get("fast_lio_alignment") or {}
        return fast.get("xy_error_p95_m", math.nan)
    if key == "clearance_min":
        return summary["self_check_success"].get("pose_clearance_min_m", math.nan)
    raise KeyError(key)


def make_report(args: argparse.Namespace, semantic_summaries: list[dict[str, Any]], m3_summary: dict[str, Any]) -> str:
    m3_path = m3_summary.get("success_travel_length_m", m3_summary.get("travel_length_m", math.nan))
    lines = [
        "# Running2 Yin-Style Semantic ICP Baseline",
        "",
        "Scope: offline SE(2) adaptation of the semantic localization idea from Yin et al.; this is not the authors' source-code reproduction.",
        "",
        "## Inputs",
        "",
        f"- Bag: `{args.bag}`",
        f"- BIM semantic map: `{args.bim_dir / 'M_sem.npz'}`",
        f"- Current M3 CSV: `{args.m3_csv}`",
        f"- FAST-LIO CSV: `{args.fast_lio_csv}`",
        "",
        "## Method Notes",
        "",
        "- Uses BIM `M_sem` point cloud and semantic label selection.",
        "- Solves scan-to-semantic-map point-to-plane ICP in SE(2).",
        "- Uses previous successful pose as the next initial guess, matching the paper's scan-by-scan front-end spirit.",
        "- Does not use IMU yaw prediction, yaw deskew, motion prior, relocalization, or M3 wall-line map.",
        "- Because our scan has no point-level semantic classifier, the semantic part is map-side label selection, not true scan-side semantic classification.",
        "",
        "## Comparison",
        "",
        "| method | success/amb/fail | path | residual | inlier | FAST mean | FAST p95 | min clearance |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    m3_counts = m3_summary["status_counts"]
    lines.append(
        f"| current M3 | {m3_counts.get('SUCCESS', 0)}/{m3_counts.get('AMBIGUOUS', 0)}/{m3_counts.get('FAILURE', 0)} | "
        f"{fmt(m3_path, 2)} m | "
        f"{fmt(m3_summary.get('residual_mean_m', math.nan))} | {fmt(m3_summary.get('inlier_ratio_mean', math.nan))} | "
        f"{fmt(args.m3_fast_mean)} m | {fmt(args.m3_fast_p95)} m | {fmt(args.m3_clearance_min)} m |"
    )
    for summary in semantic_summaries:
        counts = summary["tracking"]["status_counts"]
        lines.append(
            f"| {summary['variant']} | {counts.get('SUCCESS', 0)}/{counts.get('AMBIGUOUS', 0)}/{counts.get('FAILURE', 0)} | "
            f"{fmt(row_metric(summary, 'path'), 2)} m | {fmt(row_metric(summary, 'residual'))} | "
            f"{fmt(row_metric(summary, 'inlier'))} | {fmt(row_metric(summary, 'fast_mean'))} m | "
            f"{fmt(row_metric(summary, 'fast_p95'))} m | {fmt(row_metric(summary, 'clearance_min'))} m |"
        )

    lines += [
        "",
        "## Semantic Map Size",
        "",
        "| variant | selected labels | downsampled map points | label counts |",
        "| --- | --- | ---: | --- |",
    ]
    for summary in semantic_summaries:
        label_counts = ", ".join(f"{k}:{v}" for k, v in sorted(summary["map_info"]["downsampled_label_counts"].items()))
        lines.append(
            f"| {summary['variant']} | {', '.join(summary['labels'])} | "
            f"{summary['map_info']['map_points_downsampled']} | {label_counts} |"
        )

    lines += [
        "",
        "## Conclusion",
        "",
    ]
    best_sem = min(
        semantic_summaries,
        key=lambda item: (
            math.inf if not finite(row_metric(item, "fast_mean")) else row_metric(item, "fast_mean")
        ),
    )
    path_delta = row_metric(best_sem, "path") - m3_path
    fast_delta = row_metric(best_sem, "fast_mean") - args.m3_fast_mean
    if row_metric(best_sem, "success") < m3_counts.get("SUCCESS", 0):
        lines.append("- The semantic baseline is less robust than current M3 on running2.")
    if finite(path_delta) and finite(fast_delta):
        lines.append(
            f"- Best semantic variant by FAST-LIO mean is `{best_sem['variant']}`: path delta {fmt(path_delta, 2)} m, FAST mean delta {fmt(fast_delta)} m."
        )
    lines.append("- Do not replace the current M3 pipeline with this semantic ICP baseline unless a later implementation adds reliable scan-side semantic/geometric classification and improves the same metrics.")
    lines += [
        "",
        "## Limitations",
        "",
        "- This is a same-data, same-map baseline for engineering comparison, not a numerical reproduction of the paper's Table 4.",
        "- The paper evaluates against Cartographer proxy ground truth; this report uses FAST-LIO as a pseudo-reference and internal self-checks.",
        "- The paper's full coarse-to-fine/libpointmatcher settings are approximated here with a compact NumPy SE(2) ICP implementation.",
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
    parser.add_argument("--m3-summary", type=Path, default=Path("outputs123/m3_icp_eval/running2_opt_init/imu_yaw_deskew_motion_prior/summary.json"))
    parser.add_argument("--m3-fast-mean", type=float, default=0.39677283639798333)
    parser.add_argument("--m3-fast-p95", type=float, default=0.9355693790917489)
    parser.add_argument("--m3-clearance-min", type=float, default=0.8062257766723633)
    parser.add_argument("--bim-dir", type=Path, default=Path("bim_offline/output"))
    parser.add_argument("--fast-lio-csv", type=Path, default=Path("outputs123/fast_lio/running2_timestamp/fast_lio_odom.csv"))
    parser.add_argument("--out-dir", type=Path, default=Path("outputs123/m3_icp_eval/running2_opt_init/yin_semantic_baseline"))
    parser.add_argument("--max-frames", type=int, default=0)
    parser.add_argument("--frame-stride", type=int, default=1)
    parser.add_argument("--initial-x", type=float, default=-5.091514)
    parser.add_argument("--initial-y", type=float, default=-13.763440)
    parser.add_argument("--initial-yaw", type=float, default=0.004486)
    parser.add_argument("--z-min", type=float, default=0.20)
    parser.add_argument("--z-max", type=float, default=2.50)
    parser.add_argument("--r-min", type=float, default=0.5)
    parser.add_argument("--r-max", type=float, default=12.0)
    parser.add_argument("--voxel", type=float, default=0.10)
    parser.add_argument("--max-points", type=int, default=1600)
    parser.add_argument("--semantic-voxel", type=float, default=0.10)
    parser.add_argument("--grid-cell", type=float, default=0.40)
    parser.add_argument("--max-iter", type=int, default=20)
    parser.add_argument("--max-corr", type=float, default=0.50)
    parser.add_argument("--huber", type=float, default=0.08)
    parser.add_argument("--inlier-dist", type=float, default=0.30)
    parser.add_argument("--min-corr", type=int, default=50)
    parser.add_argument("--inlier-ratio-thresh", type=float, default=0.50)
    parser.add_argument("--mean-residual-thresh", type=float, default=0.18)
    parser.add_argument("--conv-xy", type=float, default=1.0e-4)
    parser.add_argument("--conv-yaw", type=float, default=1.0e-4)
    parser.add_argument("--max-delta-xy", type=float, default=0.08)
    parser.add_argument("--max-delta-yaw", type=float, default=0.04)
    parser.add_argument("--livox-x", type=float, default=0.12057)
    parser.add_argument("--livox-y", type=float, default=0.02329)
    parser.add_argument("--livox-z", type=float, default=0.30881)
    parser.add_argument("--livox-pitch", type=float, default=0.5139946)
    parser.add_argument("--robot-radius", type=float, default=0.20)
    parser.add_argument("--segment-step", type=float, default=0.05)
    parser.add_argument("--fast-lio-max-dt", type=float, default=0.075)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    variants = [
        ("semantic_wall", {"wall"}),
        ("semantic_wall_column", {"wall", "column"}),
    ]
    summaries = [replay_variant(args, name, labels) for name, labels in variants]
    m3_summary = json.loads(args.m3_summary.read_text())
    report = make_report(args, summaries, m3_summary)
    (args.out_dir / "yin_semantic_baseline_report.md").write_text(report)
    (args.out_dir / "yin_semantic_baseline_summary.json").write_text(
        json.dumps(jsonable({"variants": summaries, "m3_summary": m3_summary}), indent=2, ensure_ascii=False) + "\n"
    )
    print(f"wrote {args.out_dir / 'yin_semantic_baseline_report.md'}")


if __name__ == "__main__":
    main()
