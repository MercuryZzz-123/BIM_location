#!/usr/bin/env python3
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Any


TOOL_ROOT = Path(__file__).resolve().parents[1]
if str(TOOL_ROOT) not in sys.path:
    sys.path.insert(0, str(TOOL_ROOT))

from init_fusion.candidate_io import (  # noqa: E402
    fuse_candidates,
    load_candidates,
    load_verification_points,
    write_candidates_csv,
)
from init_fusion.report import write_report_md, write_summary_yaml  # noqa: E402
from init_fusion.verifier import BimVerifier  # noqa: E402
from init_fusion.viz import draw_overlay  # noqa: E402


def _safe_float(value: Any, default: float = 0.0) -> float:
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    return result if math.isfinite(result) else default


def _sort_verified_rows(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    def key(row: dict[str, Any]) -> tuple[int, float, float]:
        passes = bool(int(row.get("passes", 0)))
        score = _safe_float(row.get("final_confidence"), 0.0)
        residual = _safe_float(row.get("mean_residual"), float("inf"))
        return (0 if passes else 1, -score, residual)

    return sorted(rows, key=key)


def _status_from_rows(rows: list[dict[str, Any]]) -> tuple[str, dict[str, Any] | None]:
    if not rows:
        return "FAILURE", None
    passed = [row for row in rows if bool(int(row.get("passes", 0)))]
    best = rows[0]
    if not passed:
        return "FAILURE", best
    best_passed = passed[0]
    best_score = _safe_float(best_passed.get("final_confidence"), 0.0)
    if best_score < 0.25:
        return "FAILURE", best_passed
    if len(passed) > 1:
        second_score = _safe_float(passed[1].get("final_confidence"), 0.0)
        if best_score - second_score < 0.08:
            return "AMBIGUOUS", best_passed
    return "SUCCESS", best_passed


def _as_report_best(row: dict[str, Any] | None) -> dict[str, Any] | None:
    if row is None:
        return None
    keys = [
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
        "final_confidence",
        "wall_inlier_ratio",
        "mean_residual",
        "passes",
        "failure_reason",
    ]
    return {key: row.get(key) for key in keys}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Offline Hough + RANSAC three-plane init fusion evaluator.")
    parser.add_argument("--plane-candidates", required=True, help="Plane-init candidates.csv")
    parser.add_argument("--plane-debug-dir", required=True, help="Plane debug directory containing accumulated_points_map.csv")
    parser.add_argument("--hough-candidates", default=None, help="Optional Hough candidates CSV")
    parser.add_argument("--bim-data-dir", required=True, help="Directory containing L_map.npz, G_occ.npy/meta, G_dist.npz")
    parser.add_argument("--output-dir", required=True, help="Output directory for fusion artifacts")
    parser.add_argument("--max-points", type=int, default=20000, help="Deterministic stride cap for verifier points")
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    plane_candidates_path = Path(args.plane_candidates)
    plane_debug_dir = Path(args.plane_debug_dir)
    hough_candidates_path = Path(args.hough_candidates) if args.hough_candidates else None
    bim_data_dir = Path(args.bim_data_dir)
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    if not plane_candidates_path.exists():
        raise FileNotFoundError(f"plane candidates not found: {plane_candidates_path}")

    plane_candidates = load_candidates(plane_candidates_path, "PLANE")
    hough_missing = hough_candidates_path is None or not hough_candidates_path.exists()
    hough_candidates = [] if hough_missing else load_candidates(hough_candidates_path, "HOUGH")

    points_base, points_path, total_points = load_verification_points(plane_debug_dir, max_points=args.max_points)
    candidate_pool = hough_candidates + plane_candidates
    fused_candidates = fuse_candidates(candidate_pool)

    verifier = BimVerifier(bim_data_dir, points_base)
    verified_rows = [verifier.verify(candidate) for candidate in fused_candidates]
    verified_rows = _sort_verified_rows(verified_rows)
    for idx, row in enumerate(verified_rows, start=1):
        row["rank"] = idx

    plane_baseline_candidates = fuse_candidates(plane_candidates)
    plane_baseline_rows = _sort_verified_rows(
        [verifier.verify(candidate) for candidate in plane_baseline_candidates]
    )
    for idx, row in enumerate(plane_baseline_rows, start=1):
        row["rank"] = idx

    status, best_row = _status_from_rows(verified_rows)
    _, best_plane_row = _status_from_rows(plane_baseline_rows)
    has_hough_plane_consistency = any(row.get("source") == "FUSED" for row in verified_rows)
    best_plane_confidence = (
        _safe_float(best_plane_row.get("final_confidence"), 0.0) if best_plane_row else None
    )
    best_confidence = _safe_float(best_row.get("final_confidence"), 0.0) if best_row else None
    fusion_better_than_plane = (
        not hough_missing
        and best_plane_confidence is not None
        and best_confidence is not None
        and best_confidence > best_plane_confidence
        and (best_row or {}).get("source") != "PLANE"
    )

    csv_path = output_dir / "fused_candidates.csv"
    summary_path = output_dir / "fusion_summary.yaml"
    overlay_path = output_dir / "fusion_overlay.png"
    report_path = output_dir / "report.md"

    write_candidates_csv(csv_path, verified_rows)
    overlay_ok = draw_overlay(
        overlay_path,
        bim_data_dir / "L_map.npz",
        verified_rows,
        best_row,
        points_base,
    )

    summary = {
        "status": status,
        "plane_candidates_path": str(plane_candidates_path),
        "plane_debug_dir": str(plane_debug_dir),
        "hough_candidates_path": str(hough_candidates_path) if hough_candidates_path is not None else None,
        "hough_missing": bool(hough_missing),
        "bim_data_dir": str(bim_data_dir),
        "verification_points_path": str(points_path) if points_path is not None else None,
        "verification_points_total": int(total_points),
        "verification_points_used": int(points_base.shape[0]),
        "plane_candidate_count": len(plane_candidates),
        "hough_candidate_count": len(hough_candidates),
        "candidate_pool_count": len(candidate_pool),
        "fused_candidate_count": len(fused_candidates),
        "plane_baseline_candidate_count": len(plane_baseline_candidates),
        "num_passed": sum(1 for row in verified_rows if bool(int(row.get("passes", 0)))),
        "has_hough_plane_consistency": bool(has_hough_plane_consistency),
        "best_plane_confidence": best_plane_confidence,
        "best_plane": _as_report_best(best_plane_row),
        "fusion_better_than_plane": bool(fusion_better_than_plane),
        "best": _as_report_best(best_row),
        "fused_candidates_csv": str(csv_path),
        "fusion_summary_yaml": str(summary_path),
        "fusion_overlay_png": str(overlay_path),
        "report_md": str(report_path),
        "overlay_generated": bool(overlay_ok),
        "free_space_conflict": "reserved_not_implemented",
    }
    write_summary_yaml(summary_path, summary)
    write_report_md(report_path, summary)

    print(f"status: {status}")
    if best_row is not None:
        print(
            "best: "
            f"source={best_row.get('source')} "
            f"x={float(best_row['refined_x']):.6f} "
            f"y={float(best_row['refined_y']):.6f} "
            f"yaw_rad={float(best_row['refined_yaw_rad']):.6f} "
            f"confidence={float(best_row['final_confidence']):.6f}"
        )
    print(f"wrote: {csv_path}")
    print(f"wrote: {summary_path}")
    print(f"wrote: {overlay_path}")
    print(f"wrote: {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
