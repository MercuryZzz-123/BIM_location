#!/usr/bin/env python3
"""No-GT self checks for an M3 trajectory CSV against BIM distance/occupancy maps."""

from __future__ import annotations

import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np


def f(value: str) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def fmt(value: float, digits: int = 3) -> str:
    return "n/a" if not math.isfinite(value) else f"{value:.{digits}f}"


class GridMaps:
    def __init__(self, bim_dir: Path) -> None:
        dist = np.load(bim_dir / "G_dist.npz")
        self.dist = np.asarray(dist["dist_m"], dtype=float)
        self.dist_origin = np.asarray(dist["origin"], dtype=float)
        self.dist_res = float(dist["resolution"])
        self.occ = np.load(bim_dir / "G_occ.npy")
        self.occ_meta = json.loads((bim_dir / "G_occ_meta.json").read_text())
        self.occ_origin = np.asarray(self.occ_meta["origin"], dtype=float)
        self.occ_res = float(self.occ_meta["resolution"])

    def dist_at(self, x: float, y: float) -> float:
        col = math.floor((x - float(self.dist_origin[0])) / self.dist_res)
        row = math.floor((y - float(self.dist_origin[1])) / self.dist_res)
        if row < 0 or col < 0 or row >= self.dist.shape[0] or col >= self.dist.shape[1]:
            return math.nan
        value = float(self.dist[row, col])
        return value if math.isfinite(value) else math.nan

    def occ_free(self, x: float, y: float) -> bool:
        col = math.floor((x - float(self.occ_origin[0])) / self.occ_res)
        row = math.floor((y - float(self.occ_origin[1])) / self.occ_res)
        if row < 0 or col < 0 or row >= self.occ.shape[0] or col >= self.occ.shape[1]:
            return False
        return int(self.occ[row, col]) == 0


def load_rows(csv_path: Path) -> list[dict]:
    rows: list[dict] = []
    with csv_path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            x, y, yaw, stamp = f(row.get("x", "")), f(row.get("y", "")), f(row.get("yaw_rad", "")), f(row.get("stamp_sec", ""))
            if not all(math.isfinite(v) for v in (x, y, yaw, stamp)):
                continue
            row["x_f"] = x
            row["y_f"] = y
            row["yaw_f"] = yaw
            row["stamp_f"] = stamp
            rows.append(row)
    rows.sort(key=lambda row: row["stamp_f"])
    return rows


def angle_delta(to_angle: float, from_angle: float) -> float:
    return (to_angle - from_angle + math.pi) % (2.0 * math.pi) - math.pi


def sample_segment(a: dict, b: dict, step_m: float):
    dx = b["x_f"] - a["x_f"]
    dy = b["y_f"] - a["y_f"]
    length = math.hypot(dx, dy)
    n = max(1, math.ceil(length / step_m))
    for i in range(n + 1):
        t = i / n
        yield a["x_f"] + dx * t, a["y_f"] + dy * t


def summarize_motion(rows: list[dict]) -> dict:
    length = 0.0
    max_step = 0.0
    max_speed = 0.0
    max_yaw_step = 0.0
    max_yaw_rate = 0.0
    large_steps = 0
    for a, b in zip(rows, rows[1:]):
        dt = b["stamp_f"] - a["stamp_f"]
        step = math.hypot(b["x_f"] - a["x_f"], b["y_f"] - a["y_f"])
        yaw_step = abs(angle_delta(b["yaw_f"], a["yaw_f"]))
        length += step
        max_step = max(max_step, step)
        max_yaw_step = max(max_yaw_step, yaw_step)
        if dt > 0:
            max_speed = max(max_speed, step / dt)
            max_yaw_rate = max(max_yaw_rate, yaw_step / dt)
        if step > 0.50 or math.degrees(yaw_step) > 20.0:
            large_steps += 1
    return {
        "path_length_m": length,
        "max_step_m": max_step,
        "max_speed_mps": max_speed,
        "max_yaw_step_deg": math.degrees(max_yaw_step),
        "max_yaw_rate_dps": math.degrees(max_yaw_rate),
        "large_step_count": large_steps,
    }


def clearance_summary(rows: list[dict], maps: GridMaps, radius: float, segment_step: float) -> dict:
    pose_dist = np.asarray([maps.dist_at(row["x_f"], row["y_f"]) for row in rows], dtype=float)
    finite_pose = pose_dist[np.isfinite(pose_dist)]
    pose_free = [maps.occ_free(row["x_f"], row["y_f"]) for row in rows]

    segment_min = math.inf
    segment_samples = 0
    segment_collisions = 0
    bad_segments = 0
    for a, b in zip(rows, rows[1:]):
        bad = False
        for x, y in sample_segment(a, b, segment_step):
            d = maps.dist_at(x, y)
            if not math.isfinite(d):
                bad = True
                continue
            segment_samples += 1
            segment_min = min(segment_min, d)
            if d < radius:
                segment_collisions += 1
                bad = True
        if bad:
            bad_segments += 1

    return {
        "pose_clearance_min_m": float(np.min(finite_pose)) if finite_pose.size else math.nan,
        "pose_clearance_p05_m": float(np.percentile(finite_pose, 5)) if finite_pose.size else math.nan,
        "pose_clearance_median_m": float(np.median(finite_pose)) if finite_pose.size else math.nan,
        "pose_clearance_under_radius_count": int(np.sum(finite_pose < radius)) if finite_pose.size else 0,
        "pose_occ_free_ratio": sum(pose_free) / len(pose_free) if pose_free else math.nan,
        "segment_clearance_min_m": segment_min if math.isfinite(segment_min) else math.nan,
        "segment_collision_sample_count": segment_collisions,
        "segment_sample_count": segment_samples,
        "bad_segment_count": bad_segments,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--bim-dir", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    parser.add_argument("--robot-radius", type=float, default=0.20)
    parser.add_argument("--segment-step", type=float, default=0.05)
    args = parser.parse_args()
    args.out_dir.mkdir(parents=True, exist_ok=True)

    all_rows = load_rows(args.csv)
    success_rows = [row for row in all_rows if row.get("status", "").upper() == "SUCCESS"]
    maps = GridMaps(args.bim_dir)
    all_motion = summarize_motion(all_rows)
    success_motion = summarize_motion(success_rows)
    all_clearance = clearance_summary(all_rows, maps, args.robot_radius, args.segment_step)
    success_clearance = clearance_summary(success_rows, maps, args.robot_radius, args.segment_step)
    statuses = Counter(row.get("status", "UNKNOWN") for row in all_rows)

    summary = {
        "csv": str(args.csv),
        "rows": len(all_rows),
        "success_rows": len(success_rows),
        "status_counts": dict(statuses),
        "robot_radius_m": args.robot_radius,
        "all_rows_motion": all_motion,
        "success_only_motion": success_motion,
        "all_rows_clearance": all_clearance,
        "success_only_clearance": success_clearance,
    }
    (args.out_dir / "self_check_summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True))

    verdict = "needs_review"
    if (
        success_clearance["pose_clearance_under_radius_count"] == 0
        and success_clearance["segment_collision_sample_count"] == 0
        and success_motion["max_speed_mps"] <= 2.0
        and success_motion["large_step_count"] <= 1
    ):
        verdict = "self_consistent"

    lines = [
        "# No-GT Trajectory Self Check",
        "",
        f"CSV: `{args.csv}`",
        f"Robot radius used for clearance: {args.robot_radius:.2f} m",
        "",
        "## Status",
        "",
    ]
    for status, count in sorted(statuses.items()):
        lines.append(f"- {status}: {count}")
    lines += [
        "",
        "## Success-Only Motion",
        "",
        f"- Path length: {fmt(success_motion['path_length_m'], 2)} m",
        f"- Max step: {fmt(success_motion['max_step_m'], 3)} m",
        f"- Max speed: {fmt(success_motion['max_speed_mps'], 2)} m/s",
        f"- Max yaw step: {fmt(success_motion['max_yaw_step_deg'], 2)} deg",
        f"- Max yaw rate: {fmt(success_motion['max_yaw_rate_dps'], 1)} deg/s",
        f"- Large step count: {success_motion['large_step_count']}",
        "",
        "## Map Clearance",
        "",
        f"- Pose clearance min / p05 / median: {fmt(success_clearance['pose_clearance_min_m'])} / {fmt(success_clearance['pose_clearance_p05_m'])} / {fmt(success_clearance['pose_clearance_median_m'])} m",
        f"- Pose samples under radius: {success_clearance['pose_clearance_under_radius_count']}",
        f"- Occupancy-free pose ratio: {fmt(success_clearance['pose_occ_free_ratio'])}",
        f"- Segment clearance min: {fmt(success_clearance['segment_clearance_min_m'])} m",
        f"- Segment collision samples: {success_clearance['segment_collision_sample_count']} / {success_clearance['segment_sample_count']}",
        f"- Bad segments: {success_clearance['bad_segment_count']}",
        "",
        "## Verdict",
        "",
        f"- {verdict}",
        "",
    ]
    (args.out_dir / "self_check.md").write_text("\n".join(lines))


if __name__ == "__main__":
    main()
