#!/usr/bin/env python3
"""CSV-only semantic ablation diagnostics for running2 M3 localization.

This intentionally avoids changing or launching the live localizer. It checks
whether the BIM semantic map has useful wall/column content and compares that
content against the existing L_map-based M3 trajectory/debug metrics.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
from typing import Iterable

import numpy as np


STATUS_FROM_CODE = {1: "SUCCESS", 2: "AMBIGUOUS", 3: "FAILURE"}


def safe_float(value: str | None) -> float:
    if value is None or value == "":
        return math.nan
    try:
        return float(value)
    except ValueError:
        return math.nan


def finite(value: float) -> bool:
    return math.isfinite(float(value))


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if not finite(value) else f"{value:.{digits}f}"


def angle_delta(to_angle: float, from_angle: float) -> float:
    return (to_angle - from_angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_rot(yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.asarray([[c, -s], [s, c]], dtype=np.float64)


def load_tracking_csv(path: Path) -> list[dict]:
    rows: list[dict] = []
    with path.open(newline="") as stream:
        for raw in csv.DictReader(stream):
            stamp = safe_float(raw.get("stamp_sec"))
            x = safe_float(raw.get("x"))
            y = safe_float(raw.get("y"))
            yaw = safe_float(raw.get("yaw_rad"))
            if not all(finite(v) for v in (stamp, x, y, yaw)):
                continue
            status = (raw.get("status") or "").strip().upper()
            if not status:
                code = int(safe_float(raw.get("status_code"))) if finite(safe_float(raw.get("status_code"))) else 0
                status = STATUS_FROM_CODE.get(code, "UNKNOWN")
            rows.append(
                {
                    "stamp_sec": stamp,
                    "x": x,
                    "y": y,
                    "yaw_rad": yaw,
                    "status": status,
                    "confidence": safe_float(raw.get("confidence")),
                    "num_correspondences": safe_float(
                        raw.get("num_correspondences") or raw.get("num_candidates_passed")
                    ),
                    "failure_reason": raw.get("failure_reason", ""),
                    "inlier_ratio": safe_float(raw.get("inlier_ratio")),
                    "mean_residual_m": safe_float(raw.get("mean_residual_m")),
                    "cov_trace": safe_float(raw.get("cov_trace")),
                    "free_space_consistency": safe_float(raw.get("free_space_consistency")),
                    "input_points": safe_float(raw.get("input_points")),
                    "icp_iterations": safe_float(raw.get("icp_iterations")),
                }
            )
    rows.sort(key=lambda row: row["stamp_sec"])
    if not rows:
        raise RuntimeError(f"no usable trajectory rows in {path}")
    t0 = rows[0]["stamp_sec"]
    for row in rows:
        row["t_rel"] = row["stamp_sec"] - t0
    return rows


def finite_values(rows: Iterable[dict], key: str) -> list[float]:
    return [float(row[key]) for row in rows if finite(float(row.get(key, math.nan)))]


def mean_or_nan(values: list[float]) -> float:
    return float(np.mean(values)) if values else math.nan


def median_or_nan(values: list[float]) -> float:
    return float(np.median(values)) if values else math.nan


def percentile_or_nan(values: np.ndarray, q: float) -> float:
    return float(np.percentile(values, q)) if values.size else math.nan


def motion_stats(rows: list[dict]) -> dict:
    length = 0.0
    steps: list[float] = []
    speeds: list[float] = []
    yaw_steps: list[float] = []
    for prev, cur in zip(rows, rows[1:]):
        step = math.hypot(cur["x"] - prev["x"], cur["y"] - prev["y"])
        yaw_step = abs(angle_delta(cur["yaw_rad"], prev["yaw_rad"]))
        dt = cur["stamp_sec"] - prev["stamp_sec"]
        length += step
        steps.append(step)
        yaw_steps.append(yaw_step)
        if dt > 0.0:
            speeds.append(step / dt)
    return {
        "path_length_m": length,
        "net_displacement_m": math.hypot(rows[-1]["x"] - rows[0]["x"], rows[-1]["y"] - rows[0]["y"])
        if rows
        else math.nan,
        "max_step_m": max(steps) if steps else 0.0,
        "max_speed_mps": max(speeds) if speeds else 0.0,
        "max_yaw_step_deg": math.degrees(max(yaw_steps)) if yaw_steps else 0.0,
        "large_jump_count": sum(
            1 for step, yaw_step in zip(steps, yaw_steps) if step > 0.50 or math.degrees(yaw_step) > 20.0
        ),
    }


def summarize_tracking(rows: list[dict]) -> dict:
    counts = Counter(row["status"] for row in rows)
    success_rows = [row for row in rows if row["status"] == "SUCCESS"]
    return {
        "frames": len(rows),
        "duration_s": rows[-1]["t_rel"] if rows else math.nan,
        "status_counts": dict(counts),
        "success_ratio": counts.get("SUCCESS", 0) / len(rows) if rows else math.nan,
        "ambiguous_ratio": counts.get("AMBIGUOUS", 0) / len(rows) if rows else math.nan,
        "failure_ratio": counts.get("FAILURE", 0) / len(rows) if rows else math.nan,
        "confidence_mean": mean_or_nan(finite_values(rows, "confidence")),
        "confidence_median": median_or_nan(finite_values(rows, "confidence")),
        "residual_mean_m": mean_or_nan(finite_values(rows, "mean_residual_m")),
        "residual_median_m": median_or_nan(finite_values(rows, "mean_residual_m")),
        "inlier_ratio_mean": mean_or_nan(finite_values(rows, "inlier_ratio")),
        "free_space_consistency_mean": mean_or_nan(finite_values(rows, "free_space_consistency")),
        "correspondences_median": median_or_nan(finite_values(rows, "num_correspondences")),
        "input_points_median": median_or_nan(finite_values(rows, "input_points")),
        "all_motion": motion_stats(rows),
        "success_motion": motion_stats(success_rows) if success_rows else {},
        "failure_reasons": dict(Counter(row["failure_reason"] for row in rows if row["failure_reason"]).most_common()),
    }


class GridMaps:
    def __init__(self, bim_dir: Path) -> None:
        dist = np.load(bim_dir / "G_dist.npz")
        self.dist = np.asarray(dist["dist_m"], dtype=np.float64)
        self.dist_origin = np.asarray(dist["origin"], dtype=np.float64)
        self.dist_res = float(np.asarray(dist["resolution"]).reshape(-1)[0])
        self.occ = np.load(bim_dir / "G_occ.npy")
        self.occ_meta = json.loads((bim_dir / "G_occ_meta.json").read_text())
        self.occ_origin = np.asarray(self.occ_meta["origin"], dtype=np.float64)
        self.occ_res = float(self.occ_meta["resolution"])

    def dist_at(self, x: float, y: float) -> float:
        col = math.floor((x - float(self.dist_origin[0])) / self.dist_res)
        row = math.floor((y - float(self.dist_origin[1])) / self.dist_res)
        if row < 0 or col < 0 or row >= self.dist.shape[0] or col >= self.dist.shape[1]:
            return math.nan
        value = float(self.dist[row, col])
        return value if finite(value) else math.nan

    def occ_free(self, x: float, y: float) -> bool:
        col = math.floor((x - float(self.occ_origin[0])) / self.occ_res)
        row = math.floor((y - float(self.occ_origin[1])) / self.occ_res)
        if row < 0 or col < 0 or row >= self.occ.shape[0] or col >= self.occ.shape[1]:
            return False
        return int(self.occ[row, col]) == 0


def sample_segment_xy(a: dict, b: dict, step_m: float):
    dx = b["x"] - a["x"]
    dy = b["y"] - a["y"]
    length = math.hypot(dx, dy)
    n = max(1, math.ceil(length / step_m))
    for i in range(n + 1):
        t = i / n
        yield a["x"] + dx * t, a["y"] + dy * t


def clearance_summary(rows: list[dict], maps: GridMaps, robot_radius: float, segment_step: float) -> dict:
    pose_dist = np.asarray([maps.dist_at(row["x"], row["y"]) for row in rows], dtype=np.float64)
    finite_pose = pose_dist[np.isfinite(pose_dist)]
    pose_free = [maps.occ_free(row["x"], row["y"]) for row in rows]

    segment_min = math.inf
    segment_samples = 0
    segment_collisions = 0
    bad_segments = 0
    for prev, cur in zip(rows, rows[1:]):
        bad = False
        for x, y in sample_segment_xy(prev, cur, segment_step):
            d = maps.dist_at(x, y)
            if not finite(d):
                bad = True
                continue
            segment_samples += 1
            segment_min = min(segment_min, d)
            if d < robot_radius:
                segment_collisions += 1
                bad = True
        if bad:
            bad_segments += 1

    return {
        "pose_clearance_min_m": float(np.min(finite_pose)) if finite_pose.size else math.nan,
        "pose_clearance_p05_m": percentile_or_nan(finite_pose, 5),
        "pose_clearance_median_m": float(np.median(finite_pose)) if finite_pose.size else math.nan,
        "pose_clearance_under_radius_count": int(np.sum(finite_pose < robot_radius)) if finite_pose.size else 0,
        "pose_occ_free_ratio": sum(pose_free) / len(pose_free) if pose_free else math.nan,
        "segment_clearance_min_m": segment_min if finite(segment_min) else math.nan,
        "segment_collision_sample_count": segment_collisions,
        "segment_sample_count": segment_samples,
        "bad_segment_count": bad_segments,
    }


def load_l_map_segments(bim_dir: Path) -> tuple[np.ndarray, np.ndarray]:
    l_map = np.load(bim_dir / "L_map.npz")
    p1 = np.asarray(l_map["p1"], dtype=np.float64)
    p2 = np.asarray(l_map["p2"], dtype=np.float64)
    lengths = np.linalg.norm(p2 - p1, axis=1)
    valid = lengths > 1.0e-9
    return p1[valid], p2[valid]


def sample_l_map(p1: np.ndarray, p2: np.ndarray, step_m: float) -> np.ndarray:
    samples: list[np.ndarray] = []
    for a, b in zip(p1, p2):
        length = float(np.linalg.norm(b - a))
        n = max(2, int(math.ceil(length / step_m)) + 1)
        t = np.linspace(0.0, 1.0, n, dtype=np.float64)[:, None]
        samples.append(a[None, :] * (1.0 - t) + b[None, :] * t)
    return np.vstack(samples) if samples else np.empty((0, 2), dtype=np.float64)


def downsample_xy(points_xy: np.ndarray, voxel_m: float) -> np.ndarray:
    if points_xy.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    finite_mask = np.isfinite(points_xy).all(axis=1)
    keys = np.floor(points_xy[finite_mask] / voxel_m).astype(np.int64)
    unique = np.unique(keys, axis=0)
    return (unique.astype(np.float64) + 0.5) * voxel_m


def nearest_point_distances(query_xy: np.ndarray, ref_xy: np.ndarray, chunk: int = 256) -> np.ndarray:
    if query_xy.size == 0 or ref_xy.size == 0:
        return np.full((query_xy.shape[0],), math.nan, dtype=np.float64)
    out = np.empty((query_xy.shape[0],), dtype=np.float64)
    for start in range(0, query_xy.shape[0], chunk):
        q = query_xy[start : start + chunk]
        diff = q[:, None, :] - ref_xy[None, :, :]
        out[start : start + chunk] = np.sqrt(np.min(np.einsum("ijk,ijk->ij", diff, diff), axis=1))
    return out


def point_to_segment_distances(query_xy: np.ndarray, p1: np.ndarray, p2: np.ndarray, chunk: int = 2048) -> np.ndarray:
    if query_xy.size == 0 or p1.size == 0:
        return np.full((query_xy.shape[0],), math.nan, dtype=np.float64)
    seg = p2 - p1
    seg_len2 = np.einsum("ij,ij->i", seg, seg)
    out = np.empty((query_xy.shape[0],), dtype=np.float64)
    for start in range(0, query_xy.shape[0], chunk):
        q = query_xy[start : start + chunk]
        rel = q[:, None, :] - p1[None, :, :]
        t = np.einsum("ijk,jk->ij", rel, seg) / seg_len2[None, :]
        t = np.clip(t, 0.0, 1.0)
        closest = p1[None, :, :] + t[:, :, None] * seg[None, :, :]
        diff = q[:, None, :] - closest
        out[start : start + chunk] = np.sqrt(np.min(np.einsum("ijk,ijk->ij", diff, diff), axis=1))
    return out


def distance_stats(values: np.ndarray, thresholds: tuple[float, ...] = (0.10, 0.20, 0.25, 0.50)) -> dict:
    finite_values_arr = values[np.isfinite(values)]
    stats = {
        "count": int(finite_values_arr.size),
        "mean_m": float(np.mean(finite_values_arr)) if finite_values_arr.size else math.nan,
        "median_m": float(np.median(finite_values_arr)) if finite_values_arr.size else math.nan,
        "p90_m": percentile_or_nan(finite_values_arr, 90),
        "p95_m": percentile_or_nan(finite_values_arr, 95),
        "max_m": float(np.max(finite_values_arr)) if finite_values_arr.size else math.nan,
    }
    for threshold in thresholds:
        key = f"ratio_le_{str(threshold).replace('.', 'p')}_m"
        stats[key] = float(np.mean(finite_values_arr <= threshold)) if finite_values_arr.size else math.nan
    return stats


def semantic_metrics(bim_dir: Path, m3_rows: list[dict], sem_voxel_m: float, lmap_sample_step_m: float) -> dict:
    sem_path = bim_dir / "M_sem.npz"
    sem = np.load(sem_path)
    xyz = np.asarray(sem["xyz"], dtype=np.float64)
    labels = np.asarray(sem["label"]).astype(str)
    element_index = np.asarray(sem["element_index"], dtype=np.int64)
    stability_id = np.asarray(sem["stability_id"], dtype=np.uint8)

    label_counts = Counter(labels.tolist())
    p1, p2 = load_l_map_segments(bim_dir)
    lmap_samples = sample_l_map(p1, p2, lmap_sample_step_m)

    per_label: dict[str, dict] = {}
    downsampled_by_label: dict[str, np.ndarray] = {}
    for label in sorted(label_counts):
        mask = labels == label
        pts = xyz[mask]
        xy_cells = downsample_xy(pts[:, :2], sem_voxel_m)
        downsampled_by_label[label] = xy_cells
        per_label[label] = {
            "points": int(mask.sum()),
            "elements": int(len(set(element_index[mask].tolist()))),
            "stable_points": int(np.count_nonzero(stability_id[mask] > 0)),
            "xy_cells": int(xy_cells.shape[0]),
            "z_min_m": float(np.min(pts[:, 2])) if pts.size else math.nan,
            "z_max_m": float(np.max(pts[:, 2])) if pts.size else math.nan,
        }

    wall_xy = downsampled_by_label.get("wall", np.empty((0, 2), dtype=np.float64))
    column_xy = downsampled_by_label.get("column", np.empty((0, 2), dtype=np.float64))
    wall_column_xy = np.vstack([arr for arr in (wall_xy, column_xy) if arr.size]) if (wall_xy.size or column_xy.size) else np.empty((0, 2), dtype=np.float64)

    lmap_to_sem_wall = nearest_point_distances(lmap_samples, wall_xy)
    sem_wall_to_lmap = point_to_segment_distances(wall_xy, p1, p2)
    sem_column_to_lmap = point_to_segment_distances(column_xy, p1, p2)

    success_rows = [row for row in m3_rows if row["status"] == "SUCCESS"]
    pose_xy = np.asarray([[row["x"], row["y"]] for row in success_rows], dtype=np.float64)
    pose_to_sem_wall = nearest_point_distances(pose_xy, wall_xy)
    pose_to_sem_wall_column = nearest_point_distances(pose_xy, wall_column_xy)
    pose_to_lmap = point_to_segment_distances(pose_xy, p1, p2)

    return {
        "m_sem_path": str(sem_path),
        "m_sem_keys": list(sem.files),
        "total_points": int(xyz.shape[0]),
        "xyz_min": [float(v) for v in np.min(xyz, axis=0)],
        "xyz_max": [float(v) for v in np.max(xyz, axis=0)],
        "label_counts": dict(label_counts),
        "per_label": per_label,
        "semantic_voxel_m": sem_voxel_m,
        "l_map_segments": int(p1.shape[0]),
        "l_map_sample_step_m": lmap_sample_step_m,
        "l_map_sample_count": int(lmap_samples.shape[0]),
        "lmap_samples_to_sem_wall": distance_stats(lmap_to_sem_wall),
        "sem_wall_cells_to_lmap": distance_stats(sem_wall_to_lmap),
        "sem_column_cells_to_lmap": distance_stats(sem_column_to_lmap),
        "column_cells_far_from_lmap_gt_0p50_ratio": float(np.mean(sem_column_to_lmap > 0.50))
        if sem_column_to_lmap.size
        else math.nan,
        "trajectory_success_pose_to_lmap": distance_stats(pose_to_lmap),
        "trajectory_success_pose_to_sem_wall": distance_stats(pose_to_sem_wall),
        "trajectory_success_pose_to_sem_wall_column": distance_stats(pose_to_sem_wall_column),
    }


def load_summary_json(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        return json.loads(path.read_text())
    except json.JSONDecodeError:
        return None


def load_fast_lio(path: Path) -> list[dict]:
    rows: list[dict] = []
    with path.open(newline="") as stream:
        for raw in csv.DictReader(stream):
            stamp = safe_float(raw.get("stamp_sec"))
            x = safe_float(raw.get("x"))
            y = safe_float(raw.get("y"))
            yaw = safe_float(raw.get("yaw_rad"))
            if all(finite(v) for v in (stamp, x, y, yaw)):
                rows.append({"stamp_sec": stamp, "x": x, "y": y, "yaw_rad": yaw})
    rows.sort(key=lambda row: row["stamp_sec"])
    return rows


def nearest_row_by_time(rows: list[dict], stamp: float) -> dict | None:
    if not rows:
        return None
    stamps = np.asarray([row["stamp_sec"] for row in rows], dtype=np.float64)
    idx = int(np.searchsorted(stamps, stamp))
    candidates = []
    if idx < len(rows):
        candidates.append(rows[idx])
    if idx > 0:
        candidates.append(rows[idx - 1])
    return min(candidates, key=lambda row: abs(row["stamp_sec"] - stamp)) if candidates else None


def fast_lio_alignment(m3_rows: list[dict], fast_lio_path: Path, max_dt_s: float) -> dict | None:
    if not fast_lio_path.exists():
        return None
    fast_rows = load_fast_lio(fast_lio_path)
    m3_success = [row for row in m3_rows if row["status"] == "SUCCESS"]
    if not fast_rows or not m3_success:
        return None

    first_fast = fast_rows[0]
    first_m3 = nearest_row_by_time(m3_success, first_fast["stamp_sec"])
    if first_m3 is None:
        return None

    yaw_offset = angle_delta(first_m3["yaw_rad"], first_fast["yaw_rad"])
    rot = yaw_rot(yaw_offset)
    first_fast_aligned = rot @ np.asarray([first_fast["x"], first_fast["y"]], dtype=np.float64)
    translation = np.asarray([first_m3["x"], first_m3["y"]], dtype=np.float64) - first_fast_aligned

    errors: list[float] = []
    time_diffs: list[float] = []
    final_error = math.nan
    for fast in fast_rows:
        m3 = nearest_row_by_time(m3_success, fast["stamp_sec"])
        if m3 is None:
            continue
        dt = abs(m3["stamp_sec"] - fast["stamp_sec"])
        if dt > max_dt_s:
            continue
        aligned = rot @ np.asarray([fast["x"], fast["y"]], dtype=np.float64) + translation
        error = float(np.linalg.norm(aligned - np.asarray([m3["x"], m3["y"]], dtype=np.float64)))
        errors.append(error)
        time_diffs.append(dt)
        final_error = error

    errors_arr = np.asarray(errors, dtype=np.float64)
    return {
        "fast_lio": str(fast_lio_path),
        "pairs": int(errors_arr.size),
        "max_time_diff_s": max_dt_s,
        "yaw_offset_rad": yaw_offset,
        "translation_xy_m": [float(translation[0]), float(translation[1])],
        "fast_lio_path_length_m": motion_stats(fast_rows)["path_length_m"],
        "fast_lio_net_displacement_m": motion_stats(fast_rows)["net_displacement_m"],
        "xy_error_mean_m": float(np.mean(errors_arr)) if errors_arr.size else math.nan,
        "xy_error_median_m": float(np.median(errors_arr)) if errors_arr.size else math.nan,
        "xy_error_p95_m": percentile_or_nan(errors_arr, 95),
        "xy_error_max_m": float(np.max(errors_arr)) if errors_arr.size else math.nan,
        "xy_error_final_m": final_error,
        "time_diff_median_s": float(np.median(time_diffs)) if time_diffs else math.nan,
    }


def make_markdown(summary: dict) -> str:
    tracking = summary["tracking"]
    success_motion = tracking["success_motion"]
    semantic = summary["semantic"]
    clearance = summary["self_check_success"]
    fast = summary.get("fast_lio_alignment")
    baselines = summary.get("baseline_summaries", {})

    wall = semantic["per_label"].get("wall", {})
    column = semantic["per_label"].get("column", {})
    lmap_to_sem = semantic["lmap_samples_to_sem_wall"]
    sem_wall_to_lmap = semantic["sem_wall_cells_to_lmap"]
    sem_column_to_lmap = semantic["sem_column_cells_to_lmap"]

    lines = [
        "# Running2 Semantic Ablation Summary",
        "",
        "Scope: offline CSV-only diagnostic. This does not replay the localizer and does not create a new semantic ICP trajectory.",
        "",
        "## Inputs",
        "",
        f"- M3 CSV: `{summary['m3_csv']}`",
        f"- BIM dir: `{summary['bim_dir']}`",
        f"- M_sem: `{semantic['m_sem_path']}`",
        f"- FAST-LIO CSV: `{fast['fast_lio'] if fast else 'not used'}`",
        "",
        "## M_sem Availability",
        "",
        "| label | points | elements | stable points | xy cells @ {:.2f} m | z min/max |".format(
            semantic["semantic_voxel_m"]
        ),
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for label in sorted(semantic["per_label"]):
        item = semantic["per_label"][label]
        lines.append(
            f"| {label} | {item['points']} | {item['elements']} | {item['stable_points']} | "
            f"{item['xy_cells']} | {fmt(item['z_min_m'], 2)} / {fmt(item['z_max_m'], 2)} m |"
        )

    lines += [
        "",
        "Wall and column semantic layers are present. The useful semantic candidates for a Yin-style filter are:",
        "",
        f"- wall: {wall.get('points', 0)} points, {wall.get('elements', 0)} elements",
        f"- column: {column.get('points', 0)} points, {column.get('elements', 0)} elements",
        "",
        "## Current M3 Baseline",
        "",
        "| metric | value |",
        "| --- | ---: |",
        f"| frames | {tracking['frames']} |",
        f"| SUCCESS / AMBIGUOUS / FAILURE | {tracking['status_counts'].get('SUCCESS', 0)} / {tracking['status_counts'].get('AMBIGUOUS', 0)} / {tracking['status_counts'].get('FAILURE', 0)} |",
        f"| SUCCESS path length | {fmt(success_motion.get('path_length_m', math.nan), 2)} m |",
        f"| max step / max speed | {fmt(success_motion.get('max_step_m', math.nan), 3)} m / {fmt(success_motion.get('max_speed_mps', math.nan), 2)} m/s |",
        f"| residual mean / median | {fmt(tracking['residual_mean_m'])} / {fmt(tracking['residual_median_m'])} m |",
        f"| inlier ratio mean | {fmt(tracking['inlier_ratio_mean'])} |",
        f"| free-space consistency mean | {fmt(tracking['free_space_consistency_mean'])} |",
        f"| median correspondences | {fmt(tracking['correspondences_median'], 1)} |",
        "",
    ]

    if baselines:
        lines += [
            "Existing running2 path-length context:",
            "",
            "| variant | success path length | residual mean | inlier mean | free-space mean |",
            "| --- | ---: | ---: | ---: | ---: |",
        ]
        for name, item in baselines.items():
            if not item:
                continue
            path = item.get("success_travel_length_m", item.get("travel_length_m", math.nan))
            lines.append(
                f"| {name} | {fmt(path, 2)} m | {fmt(item.get('residual_mean_m', math.nan))} | "
                f"{fmt(item.get('inlier_ratio_mean', math.nan))} | {fmt(item.get('free_space_consistency_mean', math.nan))} |"
            )
        lines.append("")

    lines += [
        "## Semantic-vs-Line Map Diagnostics",
        "",
        "| diagnostic | value | interpretation |",
        "| --- | ---: | --- |",
        f"| L_map samples within 0.25 m of M_sem wall | {fmt(lmap_to_sem['ratio_le_0p25_m'])} | semantic wall supports the existing wall-line map where this is high |",
        f"| L_map to M_sem wall p50 / p90 | {fmt(lmap_to_sem['median_m'])} / {fmt(lmap_to_sem['p90_m'])} m | lower means wall semantics duplicate L_map geometry |",
        f"| M_sem wall cells within 0.25 m of L_map | {fmt(sem_wall_to_lmap['ratio_le_0p25_m'])} | lower values indicate wall surface/centerline offsets or extra wall surfaces |",
        f"| M_sem wall to L_map p50 / p90 | {fmt(sem_wall_to_lmap['median_m'])} / {fmt(sem_wall_to_lmap['p90_m'])} m | wall semantic consistency with L_map |",
        f"| column cells farther than 0.50 m from L_map | {fmt(semantic['column_cells_far_from_lmap_gt_0p50_ratio'])} | possible extra anchors not represented by wall-line ICP |",
        f"| M_sem column to L_map p50 / p90 | {fmt(sem_column_to_lmap['median_m'])} / {fmt(sem_column_to_lmap['p90_m'])} m | columns are mostly independent if these are large |",
        "",
        "## Self-Check And FAST-LIO",
        "",
        "| metric | value |",
        "| --- | ---: |",
        f"| pose clearance min / p05 / median | {fmt(clearance['pose_clearance_min_m'])} / {fmt(clearance['pose_clearance_p05_m'])} / {fmt(clearance['pose_clearance_median_m'])} m |",
        f"| pose samples under 0.20 m radius | {clearance['pose_clearance_under_radius_count']} |",
        f"| segment collision samples | {clearance['segment_collision_sample_count']} / {clearance['segment_sample_count']} |",
        f"| bad segments | {clearance['bad_segment_count']} |",
    ]
    if fast:
        lines += [
            f"| FAST-LIO aligned pairs | {fast['pairs']} |",
            f"| FAST-LIO xy path length | {fmt(fast['fast_lio_path_length_m'], 2)} m |",
            f"| M3-to-FAST-LIO xy error mean / median / p95 | {fmt(fast['xy_error_mean_m'])} / {fmt(fast['xy_error_median_m'])} / {fmt(fast['xy_error_p95_m'])} m |",
            f"| M3-to-FAST-LIO final xy error | {fmt(fast['xy_error_final_m'])} m |",
        ]
    lines += [
        "",
        "## Conclusion",
        "",
        "- M_sem contains enough `wall` and `column` data to support a future semantic-filter or semantic-map experiment.",
        "- In this CSV-only ablation, the semantic wall layer is mainly a consistency check against L_map, not an independent localization improvement. The current M3 run already has high wall ICP inlier ratio and low residual.",
        "- Columns are the only clearly new semantic geometry, but exploiting them requires scan-point semantic classification or a robust geometric column detector. Adding M_sem columns directly to the current wall ICP would be a different correspondence model and is not justified by this CSV-only evidence.",
        "- Recommendation: do not merge semantic ICP into the main localizer yet. Keep it as a follow-up offline raw-frame replay if column-specific correspondences can be tested against FAST-LIO without increasing path jitter.",
        "",
        "## Limitations",
        "",
        "- This run uses existing M3 debug CSV and BIM artifacts only; it does not reprocess LiDAR scans and cannot measure a true semantic-filtered trajectory.",
        "- The M3 CSV has ICP aggregate metrics but not per-point correspondences, so semantic filtering is evaluated through map availability, L_map/M_sem consistency, trajectory self-checks, and FAST-LIO alignment.",
        "",
    ]
    return "\n".join(lines)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--m3-csv",
        type=Path,
        default=Path("outputs123/m3_icp_eval/running2_opt_init/imu_yaw_deskew_motion_prior/m3_tracking.csv"),
    )
    parser.add_argument("--bim-dir", type=Path, default=Path("bim_offline/output"))
    parser.add_argument("--out-dir", type=Path, default=Path("outputs123/m3_icp_eval/running2_opt_init/semantic_ablation"))
    parser.add_argument("--fast-lio-csv", type=Path, default=Path("outputs123/fast_lio/running2_timestamp/fast_lio_odom.csv"))
    parser.add_argument("--semantic-voxel", type=float, default=0.10)
    parser.add_argument("--lmap-sample-step", type=float, default=0.10)
    parser.add_argument("--robot-radius", type=float, default=0.20)
    parser.add_argument("--segment-step", type=float, default=0.05)
    parser.add_argument("--fast-lio-max-dt", type=float, default=0.075)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    m3_rows = load_tracking_csv(args.m3_csv)
    success_rows = [row for row in m3_rows if row["status"] == "SUCCESS"]
    maps = GridMaps(args.bim_dir)

    baseline_root = Path("outputs123/m3_icp_eval/running2_opt_init")
    baseline_summaries = {
        "ray_clearance": load_summary_json(baseline_root / "ray_clearance/summary.json"),
        "imu_yaw_deskew": load_summary_json(baseline_root / "imu_yaw_deskew/summary.json"),
        "imu_yaw_deskew_motion_prior": load_summary_json(baseline_root / "imu_yaw_deskew_motion_prior/summary.json"),
    }

    summary = {
        "m3_csv": str(args.m3_csv),
        "bim_dir": str(args.bim_dir),
        "tracking": summarize_tracking(m3_rows),
        "self_check_success": clearance_summary(success_rows, maps, args.robot_radius, args.segment_step),
        "semantic": semantic_metrics(args.bim_dir, m3_rows, args.semantic_voxel, args.lmap_sample_step),
        "fast_lio_alignment": fast_lio_alignment(m3_rows, args.fast_lio_csv, args.fast_lio_max_dt),
        "baseline_summaries": baseline_summaries,
        "mode": "offline_csv_only",
        "limitation": "No rosbag replay; no per-point semantic filtering; diagnostics use M3 aggregate CSV plus BIM semantic map consistency.",
    }
    (args.out_dir / "semantic_ablation_summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True))
    (args.out_dir / "semantic_ablation_summary.md").write_text(make_markdown(summary))
    print(args.out_dir / "semantic_ablation_summary.md")


if __name__ == "__main__":
    main()
