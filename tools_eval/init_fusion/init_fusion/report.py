from __future__ import annotations

import json
from pathlib import Path
from typing import Any


def write_summary_yaml(path: Path | str, summary: dict[str, Any]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    try:
        import yaml

        text = yaml.safe_dump(summary, allow_unicode=True, sort_keys=False)
    except Exception:
        text = json.dumps(summary, ensure_ascii=False, indent=2, sort_keys=False)
    output.write_text(text, encoding="utf-8")


def write_report_md(path: Path | str, summary: dict[str, Any]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)

    best = summary.get("best") or {}
    best_pose = "n/a"
    if best:
        best_pose = (
            f"x={best.get('refined_x', best.get('x')):.6f}, "
            f"y={best.get('refined_y', best.get('y')):.6f}, "
            f"yaw_rad={best.get('refined_yaw_rad', best.get('yaw_rad')):.6f}, "
            f"yaw_deg={best.get('refined_yaw_deg', best.get('yaw_deg')):.6f}"
        )

    if summary.get("hough_missing"):
        conclusion = (
            "Hough candidates were missing, so this run validates the fusion framework "
            "and Plane verifier regression only. It cannot determine whether fusion is "
            "better than Plane alone."
        )
    elif summary.get("fusion_better_than_plane"):
        conclusion = "The fused candidate ranking is better than the best Plane-only candidate in this run."
    else:
        conclusion = "The fused ranking did not beat the best Plane-only candidate in this run."

    lines = [
        "# Init Fusion Report",
        "",
        "## Inputs",
        "",
        f"- plane_candidates: `{summary.get('plane_candidates_path')}`",
        f"- plane_debug_dir: `{summary.get('plane_debug_dir')}`",
        f"- hough_candidates: `{summary.get('hough_candidates_path')}`",
        f"- hough_missing: `{str(summary.get('hough_missing')).lower()}`",
        f"- bim_data_dir: `{summary.get('bim_data_dir')}`",
        f"- verification_points: `{summary.get('verification_points_path')}`",
        "",
        "## Counts",
        "",
        f"- plane_candidates: `{summary.get('plane_candidate_count')}`",
        f"- hough_candidates: `{summary.get('hough_candidate_count')}`",
        f"- fused_candidates: `{summary.get('fused_candidate_count')}`",
        f"- hough_plane_consistency: `{str(summary.get('has_hough_plane_consistency')).lower()}`",
        "",
        "## Best",
        "",
        f"- status: `{summary.get('status')}`",
        f"- best_source: `{best.get('source', 'n/a')}`",
        f"- best_pose: `{best_pose}`",
        f"- confidence: `{best.get('final_confidence', 'n/a')}`",
        f"- wall_inlier_ratio: `{best.get('wall_inlier_ratio', 'n/a')}`",
        f"- mean_residual: `{best.get('mean_residual', 'n/a')}`",
        "",
        "## Outputs",
        "",
        f"- fused_candidates_csv: `{summary.get('fused_candidates_csv')}`",
        f"- fusion_summary_yaml: `{summary.get('fusion_summary_yaml')}`",
        f"- fusion_overlay_png: `{summary.get('fusion_overlay_png')}`",
        "",
        "![fusion overlay](fusion_overlay.png)",
        "",
        "## Conclusion",
        "",
        conclusion,
        "",
        "Note: `free_space_conflict` is reserved in this first offline version and is not implemented.",
        "",
    ]
    output.write_text("\n".join(lines), encoding="utf-8")

