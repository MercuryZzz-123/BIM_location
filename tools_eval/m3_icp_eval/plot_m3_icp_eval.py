#!/usr/bin/env python3
"""Post-process M3 ICP debug CSV into plots and a no-GT quality report."""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


STATUS_FROM_CODE = {
    1: "SUCCESS",
    2: "AMBIGUOUS",
    3: "FAILURE",
}

STATUS_COLORS = {
    "SUCCESS": (0, 114, 178),
    "AMBIGUOUS": (230, 159, 0),
    "FAILURE": (213, 94, 0),
    "UNKNOWN": (120, 120, 120),
}


def safe_float(value: str | None) -> float:
    if value is None or value == "":
        return math.nan
    try:
        return float(value)
    except ValueError:
        return math.nan


def finite(value: float) -> bool:
    return math.isfinite(value)


def load_font(size: int) -> ImageFont.ImageFont:
    for name in ("DejaVuSans.ttf", "Arial.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default()


def parse_rows(csv_path: Path) -> list[dict]:
    rows: list[dict] = []
    with csv_path.open(newline="") as f:
        reader = csv.DictReader(f)
        for raw in reader:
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
            row = {
                "stamp_sec": stamp,
                "x": x,
                "y": y,
                "yaw_rad": yaw,
                "status": status if status in STATUS_COLORS else "UNKNOWN",
                "status_code": safe_float(raw.get("status_code")),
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
            rows.append(row)
    rows.sort(key=lambda r: r["stamp_sec"])
    if not rows:
        raise RuntimeError(f"no usable rows in {csv_path}")
    t0 = rows[0]["stamp_sec"]
    for row in rows:
        row["t_rel"] = row["stamp_sec"] - t0
    return rows


def world_transform(points: list[tuple[float, float]], width: int, height: int, margin: int):
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    dx = max(max_x - min_x, 1.0)
    dy = max(max_y - min_y, 1.0)
    scale = min((width - 2 * margin) / dx, (height - 2 * margin) / dy)

    def to_px(x: float, y: float) -> tuple[int, int]:
        px = margin + int((x - min_x) * scale)
        py = height - margin - int((y - min_y) * scale)
        return px, py

    return to_px


def draw_trajectory_overlay(rows: list[dict], bim_dir: Path, out_path: Path) -> None:
    l_map = np.load(bim_dir / "L_map.npz")
    p1 = np.asarray(l_map["p1"], dtype=float)
    p2 = np.asarray(l_map["p2"], dtype=float)

    traj = [(r["x"], r["y"]) for r in rows]
    map_points = [(float(a[0]), float(a[1])) for a in p1] + [(float(b[0]), float(b[1])) for b in p2]
    to_px = world_transform(map_points + traj, 1400, 1400, 70)

    img = Image.new("RGB", (1400, 1400), (250, 250, 248))
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(16)

    for a, b in zip(p1, p2):
        draw.line([to_px(float(a[0]), float(a[1])), to_px(float(b[0]), float(b[1]))], fill=(70, 70, 70), width=2)

    for prev, cur in zip(rows, rows[1:]):
        color = STATUS_COLORS.get(cur["status"], STATUS_COLORS["UNKNOWN"])
        draw.line([to_px(prev["x"], prev["y"]), to_px(cur["x"], cur["y"])], fill=color, width=4)

    sx, sy = to_px(rows[0]["x"], rows[0]["y"])
    ex, ey = to_px(rows[-1]["x"], rows[-1]["y"])
    draw.ellipse((sx - 8, sy - 8, sx + 8, sy + 8), fill=(0, 158, 115))
    draw.ellipse((ex - 8, ey - 8, ex + 8, ey + 8), fill=(204, 0, 0))
    draw.text((30, 24), "M3 ICP trajectory over BIM L_map", fill=(20, 20, 20), font=font)
    draw.text((30, 54), "blue=SUCCESS, orange=AMBIGUOUS, red=FAILURE, green=start", fill=(70, 70, 70), font=small)
    img.save(out_path)


def value_range(values: list[float], fixed: tuple[float, float] | None) -> tuple[float, float]:
    if fixed is not None:
        return fixed
    lo, hi = min(values), max(values)
    if math.isclose(lo, hi):
        pad = max(abs(lo) * 0.1, 0.1)
    else:
        pad = (hi - lo) * 0.12
    return lo - pad, hi + pad


def draw_line_chart(
    rows: list[dict],
    key: str,
    out_path: Path,
    title: str,
    y_label: str,
    fixed_y: tuple[float, float] | None = None,
) -> None:
    width, height = 1200, 520
    ml, mr, mt, mb = 86, 35, 55, 65
    img = Image.new("RGB", (width, height), (255, 255, 255))
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(15)
    axis = (70, 70, 70)

    samples = [(r["t_rel"], r[key]) for r in rows if finite(r.get(key, math.nan))]
    draw.text((ml, 18), title, fill=(20, 20, 20), font=font)
    draw.line((ml, mt, ml, height - mb), fill=axis, width=2)
    draw.line((ml, height - mb, width - mr, height - mb), fill=axis, width=2)

    if not samples:
        draw.text((ml + 20, mt + 40), f"no finite {key} samples", fill=(120, 120, 120), font=font)
        img.save(out_path)
        return

    x_min = 0.0
    x_max = max(r["t_rel"] for r in rows)
    if x_max <= x_min:
        x_max = x_min + 1.0
    y_min, y_max = value_range([v for _, v in samples], fixed_y)
    if y_max <= y_min:
        y_max = y_min + 1.0

    def xy(t: float, v: float) -> tuple[int, int]:
        px = ml + int((t - x_min) / (x_max - x_min) * (width - ml - mr))
        py = height - mb - int((v - y_min) / (y_max - y_min) * (height - mt - mb))
        return px, py

    for i in range(6):
        yv = y_min + (y_max - y_min) * i / 5.0
        _, py = xy(0, yv)
        draw.line((ml, py, width - mr, py), fill=(232, 232, 232), width=1)
        draw.text((8, py - 8), f"{yv:.3g}", fill=axis, font=small)
    for i in range(6):
        tv = x_min + (x_max - x_min) * i / 5.0
        px, _ = xy(tv, y_min)
        draw.line((px, height - mb, px, height - mb + 5), fill=axis, width=1)
        draw.text((px - 18, height - mb + 12), f"{tv:.1f}", fill=axis, font=small)

    points = [xy(t, v) for t, v in samples]
    if len(points) == 1:
        x, y = points[0]
        draw.ellipse((x - 4, y - 4, x + 4, y + 4), fill=(0, 114, 178))
    else:
        draw.line(points, fill=(0, 114, 178), width=3)
    draw.text((width // 2 - 35, height - 30), "time (s)", fill=axis, font=small)
    draw.text((8, 18), y_label, fill=axis, font=small)
    img.save(out_path)


def draw_status_timeline(rows: list[dict], out_path: Path) -> None:
    width, height = 1200, 280
    ml, mr, mt, mb = 80, 35, 68, 70
    img = Image.new("RGB", (width, height), (255, 255, 255))
    draw = ImageDraw.Draw(img)
    font = load_font(22)
    small = load_font(15)
    draw.text((ml, 20), "Localization status timeline", fill=(20, 20, 20), font=font)
    t_max = max(rows[-1]["t_rel"], 1.0)

    def tx(t: float) -> int:
        return ml + int(t / t_max * (width - ml - mr))

    y0, y1 = mt + 35, mt + 95
    if len(rows) == 1:
        draw.rectangle((ml, y0, width - mr, y1), fill=STATUS_COLORS.get(rows[0]["status"], STATUS_COLORS["UNKNOWN"]))
    else:
        for cur, nxt in zip(rows, rows[1:]):
            x0 = tx(cur["t_rel"])
            x1 = max(x0 + 1, tx(nxt["t_rel"]))
            color = STATUS_COLORS.get(cur["status"], STATUS_COLORS["UNKNOWN"])
            draw.rectangle((x0, y0, x1, y1), fill=color)
    draw.rectangle((ml, y0, width - mr, y1), outline=(80, 80, 80), width=2)
    for i in range(6):
        t = t_max * i / 5.0
        x = tx(t)
        draw.line((x, y1, x, y1 + 6), fill=(70, 70, 70), width=1)
        draw.text((x - 18, y1 + 12), f"{t:.1f}", fill=(70, 70, 70), font=small)
    draw.text((width // 2 - 35, height - 30), "time (s)", fill=(70, 70, 70), font=small)
    lx = ml
    for status in ("SUCCESS", "AMBIGUOUS", "FAILURE", "UNKNOWN"):
        draw.rectangle((lx, height - 58, lx + 18, height - 40), fill=STATUS_COLORS[status])
        draw.text((lx + 25, height - 60), status, fill=(50, 50, 50), font=small)
        lx += 155
    img.save(out_path)


def angle_delta(to_angle: float, from_angle: float) -> float:
    return (to_angle - from_angle + math.pi) % (2.0 * math.pi) - math.pi


def load_occ_checker(bim_dir: Path):
    occ_path = bim_dir / "G_occ.npy"
    meta_path = bim_dir / "G_occ_meta.json"
    if not occ_path.exists() or not meta_path.exists():
        return None
    occ = np.load(occ_path)
    meta = json.loads(meta_path.read_text())
    origin = meta["origin"]
    resolution = float(meta["resolution"])

    def is_free(x: float, y: float) -> bool:
        col = int(math.floor((x - float(origin[0])) / resolution))
        row = int(math.floor((y - float(origin[1])) / resolution))
        if row < 0 or col < 0 or row >= occ.shape[0] or col >= occ.shape[1]:
            return False
        return int(occ[row, col]) == 0

    return is_free


def finite_values(rows: list[dict], key: str) -> list[float]:
    return [float(r[key]) for r in rows if finite(float(r.get(key, math.nan)))]


def mean_or_nan(values: list[float]) -> float:
    return statistics.fmean(values) if values else math.nan


def median_or_nan(values: list[float]) -> float:
    return statistics.median(values) if values else math.nan


def fmt(value: float, digits: int = 3) -> str:
    if not finite(value):
        return "n/a"
    return f"{value:.{digits}f}"


def compute_summary(rows: list[dict], bim_dir: Path) -> dict:
    counts = Counter(r["status"] for r in rows)
    n = len(rows)
    conf = finite_values(rows, "confidence")
    residual = finite_values(rows, "mean_residual_m")
    inliers = finite_values(rows, "inlier_ratio")
    free_space = finite_values(rows, "free_space_consistency")
    corr = finite_values(rows, "num_correspondences")

    def motion_stats(sample_rows: list[dict]) -> dict:
        steps = []
        speeds = []
        yaw_steps = []
        length = 0.0
        for prev, cur in zip(sample_rows, sample_rows[1:]):
            dt = cur["stamp_sec"] - prev["stamp_sec"]
            step = math.hypot(cur["x"] - prev["x"], cur["y"] - prev["y"])
            yaw_step = abs(angle_delta(cur["yaw_rad"], prev["yaw_rad"]))
            length += step
            steps.append(step)
            yaw_steps.append(yaw_step)
            if dt > 0:
                speeds.append(step / dt)
        return {
            "travel_length_m": length,
            "max_step_m": max(steps) if steps else 0.0,
            "max_speed_mps": max(speeds) if speeds else 0.0,
            "max_yaw_step_deg": math.degrees(max(yaw_steps)) if yaw_steps else 0.0,
            "large_jump_count": sum(1 for step, yaw in zip(steps, yaw_steps) if step > 0.50 or math.degrees(yaw) > 20.0),
        }

    all_motion = motion_stats(rows)
    success_rows = [r for r in rows if r["status"] == "SUCCESS"]
    success_motion = motion_stats(success_rows)

    steps = []
    for prev, cur in zip(rows, rows[1:]):
        dt = cur["stamp_sec"] - prev["stamp_sec"]
        step = math.hypot(cur["x"] - prev["x"], cur["y"] - prev["y"])
        steps.append(step)

    occ_checker = load_occ_checker(bim_dir)
    pose_free_ratio = math.nan
    if occ_checker is not None:
        free_poses = sum(1 for r in rows if occ_checker(r["x"], r["y"]))
        pose_free_ratio = free_poses / n

    failure_reasons = Counter(r["failure_reason"] for r in rows if r["failure_reason"])
    return {
        "frames": n,
        "duration_s": rows[-1]["t_rel"],
        "status_counts": dict(counts),
        "success_ratio": counts["SUCCESS"] / n,
        "ambiguous_ratio": counts["AMBIGUOUS"] / n,
        "failure_ratio": counts["FAILURE"] / n,
        "confidence_mean": mean_or_nan(conf),
        "confidence_median": median_or_nan(conf),
        "confidence_min": min(conf) if conf else math.nan,
        "residual_mean_m": mean_or_nan(residual),
        "residual_median_m": median_or_nan(residual),
        "inlier_ratio_mean": mean_or_nan(inliers),
        "free_space_consistency_mean": mean_or_nan(free_space),
        "correspondences_median": median_or_nan(corr),
        **all_motion,
        "success_travel_length_m": success_motion["travel_length_m"],
        "success_max_step_m": success_motion["max_step_m"],
        "success_max_speed_mps": success_motion["max_speed_mps"],
        "success_max_yaw_step_deg": success_motion["max_yaw_step_deg"],
        "success_large_jump_count": success_motion["large_jump_count"],
        "pose_free_ratio": pose_free_ratio,
        "failure_reasons": dict(failure_reasons.most_common()),
    }


def write_report(summary: dict, out_path: Path, csv_path: Path) -> None:
    verdict = "unstable"
    if summary["success_ratio"] >= 0.80 and summary["failure_ratio"] <= 0.05 and summary["large_jump_count"] == 0:
        verdict = "mostly stable"
    elif summary["success_ratio"] >= 0.50 and summary["failure_ratio"] <= 0.20:
        verdict = "partially stable"

    lines = [
        "# M3 ICP running2 tracking evaluation",
        "",
        "No ground truth trajectory was provided, so this report uses internal consistency checks.",
        "",
        "## Inputs",
        "",
        f"- Debug CSV: `{csv_path}`",
        f"- Frames: {summary['frames']}",
        f"- Duration: {fmt(summary['duration_s'], 2)} s",
        "",
        "## Status",
        "",
    ]
    for status in ("SUCCESS", "AMBIGUOUS", "FAILURE", "UNKNOWN"):
        count = summary["status_counts"].get(status, 0)
        if count:
            lines.append(f"- {status}: {count} ({count / summary['frames']:.1%})")
    lines += [
        "",
        "## Quality",
        "",
        f"- Confidence mean/median/min: {fmt(summary['confidence_mean'])} / {fmt(summary['confidence_median'])} / {fmt(summary['confidence_min'])}",
        f"- Mean residual mean/median: {fmt(summary['residual_mean_m'])} m / {fmt(summary['residual_median_m'])} m",
        f"- Inlier ratio mean: {fmt(summary['inlier_ratio_mean'])}",
        f"- Free-space consistency mean: {fmt(summary['free_space_consistency_mean'])}",
        f"- Pose centers in G_occ free cells: {fmt(summary['pose_free_ratio'])}",
        f"- Median correspondences: {fmt(summary['correspondences_median'], 1)}",
        "",
        "## Motion Consistency",
        "",
        f"- SUCCESS-only travel length: {fmt(summary['success_travel_length_m'], 2)} m",
        f"- SUCCESS-only max step: {fmt(summary['success_max_step_m'], 3)} m",
        f"- SUCCESS-only max speed estimate: {fmt(summary['success_max_speed_mps'], 2)} m/s",
        f"- SUCCESS-only max yaw step: {fmt(summary['success_max_yaw_step_deg'], 2)} deg",
        f"- SUCCESS-only large jump count (>0.50 m or >20 deg): {summary['success_large_jump_count']}",
        f"- Raw row max speed estimate: {fmt(summary['max_speed_mps'], 2)} m/s",
        "",
        "## Failure Reasons",
        "",
    ]
    if summary["failure_reasons"]:
        for reason, count in summary["failure_reasons"].items():
            lines.append(f"- {reason}: {count}")
    else:
        lines.append("- None")
    lines += [
        "",
        "## Conclusion",
        "",
        f"- No-GT verdict: **{verdict}**.",
        "- Use the generated overlay to inspect wall crossings visually. A GT or senior trajectory can be added later for ATE/RPE.",
        "",
    ]
    out_path.write_text("\n".join(lines))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--bim-dir", required=True, type=Path)
    parser.add_argument("--out-dir", required=True, type=Path)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    rows = parse_rows(args.csv)
    draw_trajectory_overlay(rows, args.bim_dir, args.out_dir / "trajectory_overlay.png")
    draw_line_chart(
        rows,
        "confidence",
        args.out_dir / "confidence_vs_time.png",
        "Confidence vs time",
        "confidence",
        fixed_y=(0.0, 1.0),
    )
    draw_line_chart(
        rows,
        "mean_residual_m",
        args.out_dir / "residual_or_quality_vs_time.png",
        "Mean residual vs time",
        "residual (m)",
    )
    draw_status_timeline(rows, args.out_dir / "status_timeline.png")
    summary = compute_summary(rows, args.bim_dir)
    (args.out_dir / "summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True))
    write_report(summary, args.out_dir / "report.md", args.csv)


if __name__ == "__main__":
    main()
