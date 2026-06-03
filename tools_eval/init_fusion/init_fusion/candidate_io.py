from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable

import numpy as np


@dataclass
class Candidate:
    rank: int
    source: str
    x: float
    y: float
    yaw_rad: float
    yaw_deg: float
    source_score: float = float("nan")
    support_count: float = float("nan")
    support_coverage: float = float("nan")
    consistency_bonus: float = 0.0
    raw_fields: dict[str, Any] = field(default_factory=dict)


def normalize_angle(angle: float) -> float:
    angle = math.fmod(angle + math.pi, 2.0 * math.pi)
    if angle < 0.0:
        angle += 2.0 * math.pi
    return angle - math.pi


def angle_delta(to_angle: float, from_angle: float) -> float:
    return normalize_angle(to_angle - from_angle)


def finite_or_nan(value: Any) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return float("nan")
    return result if math.isfinite(result) else float("nan")


def _first_float(row: dict[str, str], names: Iterable[str]) -> float:
    for name in names:
        if name in row and row[name] != "":
            value = finite_or_nan(row[name])
            if math.isfinite(value):
                return value
    return float("nan")


def _first_text(row: dict[str, str], names: Iterable[str]) -> str | None:
    for name in names:
        if name in row and row[name] != "":
            return row[name]
    return None


def _json_dumps(value: Any) -> str:
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"))


def candidate_raw_json(candidate: Candidate) -> str:
    return _json_dumps(candidate.raw_fields)


def load_candidates(path: Path | str | None, source: str) -> list[Candidate]:
    if path is None:
        return []
    csv_path = Path(path)
    if not csv_path.exists():
        return []

    candidates: list[Candidate] = []
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        for idx, row in enumerate(reader, start=1):
            x = _first_float(row, ["x", "pose_x", "map_x", "tx"])
            y = _first_float(row, ["y", "pose_y", "map_y", "ty"])
            yaw_rad = _first_float(row, ["yaw_rad", "yaw", "theta", "theta_rad", "yaw_radian"])
            if not math.isfinite(yaw_rad):
                yaw_deg = _first_float(row, ["yaw_deg", "theta_deg"])
                yaw_rad = math.radians(yaw_deg) if math.isfinite(yaw_deg) else float("nan")
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw_rad)):
                continue

            rank_text = _first_text(row, ["rank", "candidate_rank", "id"])
            try:
                rank = int(float(rank_text)) if rank_text is not None else idx
            except ValueError:
                rank = idx

            source_score = _first_float(
                row,
                [
                    "source_score",
                    "confidence",
                    "final_confidence",
                    "score",
                    "hough_score",
                    "votes",
                    "geometric_score",
                ],
            )
            support_count = _first_float(
                row,
                ["support_count", "support", "votes", "inliers", "num_inliers", "correspondences"],
            )
            support_coverage = _first_float(
                row, ["support_coverage", "wall_inlier_ratio", "inlier_ratio", "coverage"]
            )
            yaw_rad = normalize_angle(yaw_rad)
            candidates.append(
                Candidate(
                    rank=rank,
                    source=source.upper(),
                    x=x,
                    y=y,
                    yaw_rad=yaw_rad,
                    yaw_deg=math.degrees(yaw_rad),
                    source_score=source_score,
                    support_count=support_count,
                    support_coverage=support_coverage,
                    raw_fields={"path": str(csv_path), "row": row},
                )
            )
    return candidates


def load_verification_points(
    plane_debug_dir: Path | str | None, max_points: int | None = None
) -> tuple[np.ndarray, Path | None, int]:
    if plane_debug_dir is None:
        return np.empty((0, 2), dtype=np.float64), None, 0
    csv_path = Path(plane_debug_dir) / "accumulated_points_map.csv"
    if not csv_path.exists():
        return np.empty((0, 2), dtype=np.float64), csv_path, 0

    points: list[tuple[float, float]] = []
    with csv_path.open("r", newline="") as f:
        reader = csv.DictReader(f)
        if not {"local_x", "local_y"}.issubset(set(reader.fieldnames or [])):
            return np.empty((0, 2), dtype=np.float64), csv_path, 0
        for row in reader:
            x = finite_or_nan(row.get("local_x"))
            y = finite_or_nan(row.get("local_y"))
            if math.isfinite(x) and math.isfinite(y):
                points.append((x, y))

    total = len(points)
    if max_points is not None and max_points > 0 and len(points) > max_points:
        stride = int(math.ceil(len(points) / max_points))
        points = points[::stride][:max_points]
    return np.asarray(points, dtype=np.float64), csv_path, total


def _candidate_sort_key(candidate: Candidate) -> tuple[int, float, int]:
    score = candidate.source_score if math.isfinite(candidate.source_score) else -math.inf
    return (0 if math.isfinite(candidate.source_score) else 1, -score, candidate.rank)


def _pose_close(a: Candidate, b: Candidate, trans_thresh_m: float, yaw_thresh_rad: float) -> bool:
    return (
        math.hypot(a.x - b.x, a.y - b.y) < trans_thresh_m
        and abs(angle_delta(a.yaw_rad, b.yaw_rad)) < yaw_thresh_rad
    )


def _weighted_pose(candidates: list[Candidate]) -> tuple[float, float, float]:
    finite_scores = [c.source_score for c in candidates if math.isfinite(c.source_score) and c.source_score > 0.0]
    if not finite_scores:
        best = sorted(candidates, key=_candidate_sort_key)[0]
        return best.x, best.y, best.yaw_rad

    weights = np.asarray(
        [c.source_score if math.isfinite(c.source_score) and c.source_score > 0.0 else 0.0 for c in candidates],
        dtype=np.float64,
    )
    if float(weights.sum()) <= 0.0:
        best = sorted(candidates, key=_candidate_sort_key)[0]
        return best.x, best.y, best.yaw_rad
    xs = np.asarray([c.x for c in candidates], dtype=np.float64)
    ys = np.asarray([c.y for c in candidates], dtype=np.float64)
    yaws = np.asarray([c.yaw_rad for c in candidates], dtype=np.float64)
    x = float(np.average(xs, weights=weights))
    y = float(np.average(ys, weights=weights))
    yaw = math.atan2(float(np.average(np.sin(yaws), weights=weights)), float(np.average(np.cos(yaws), weights=weights)))
    return x, y, normalize_angle(yaw)


def _finite_max(values: Iterable[float]) -> float:
    finite = [v for v in values if math.isfinite(v)]
    return max(finite) if finite else float("nan")


def _finite_sum(values: Iterable[float]) -> float:
    finite = [v for v in values if math.isfinite(v)]
    return float(sum(finite)) if finite else float("nan")


def merge_candidate_cluster(cluster: list[Candidate]) -> Candidate:
    best = sorted(cluster, key=_candidate_sort_key)[0]
    sources = {c.source for c in cluster}
    is_fused = "HOUGH" in sources and "PLANE" in sources

    if is_fused:
        x, y, yaw = _weighted_pose(cluster)
        source = "FUSED"
        consistency_bonus = 1.0
        support_count = _finite_sum(c.support_count for c in cluster)
    else:
        x, y, yaw = best.x, best.y, best.yaw_rad
        source = best.source
        consistency_bonus = 0.0
        support_count = _finite_max(c.support_count for c in cluster)

    raw_fields = {
        "cluster_size": len(cluster),
        "sources": sorted(sources),
        "members": [
            {
                "rank": c.rank,
                "source": c.source,
                "x": c.x,
                "y": c.y,
                "yaw_rad": c.yaw_rad,
                "source_score": c.source_score,
                "support_count": c.support_count,
                "support_coverage": c.support_coverage,
                "raw_fields": c.raw_fields,
            }
            for c in cluster
        ],
    }

    return Candidate(
        rank=best.rank,
        source=source,
        x=x,
        y=y,
        yaw_rad=yaw,
        yaw_deg=math.degrees(yaw),
        source_score=_finite_max(c.source_score for c in cluster),
        support_count=support_count,
        support_coverage=_finite_max(c.support_coverage for c in cluster),
        consistency_bonus=consistency_bonus,
        raw_fields=raw_fields,
    )


def fuse_candidates(
    candidates: list[Candidate],
    trans_thresh_m: float = 0.30,
    yaw_thresh_deg: float = 3.0,
) -> list[Candidate]:
    yaw_thresh_rad = math.radians(yaw_thresh_deg)
    clusters: list[list[Candidate]] = []
    for candidate in sorted(candidates, key=_candidate_sort_key):
        for cluster in clusters:
            if _pose_close(candidate, cluster[0], trans_thresh_m, yaw_thresh_rad):
                cluster.append(candidate)
                break
        else:
            clusters.append([candidate])

    merged = [merge_candidate_cluster(cluster) for cluster in clusters]
    for idx, candidate in enumerate(merged, start=1):
        candidate.rank = idx
    return merged


def write_candidates_csv(path: Path | str, rows: list[dict[str, Any]]) -> None:
    csv_path = Path(path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    base_fields = [
        "rank",
        "source",
        "x",
        "y",
        "yaw_rad",
        "yaw_deg",
        "refined_x",
        "refined_y",
        "refined_yaw_rad",
        "refined_yaw_deg",
        "source_score",
        "support_count",
        "support_coverage",
        "consistency_bonus",
        "origin_valid",
        "wall_inlier_ratio",
        "mean_residual",
        "sampled_points",
        "inliers",
        "icp_success",
        "icp_iterations",
        "final_confidence",
        "passes",
        "failure_reason",
        "raw_fields_json",
    ]
    extra_fields = sorted({key for row in rows for key in row.keys()} - set(base_fields))
    fieldnames = base_fields + extra_fields
    with csv_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow({field: row.get(field, "") for field in fieldnames})

