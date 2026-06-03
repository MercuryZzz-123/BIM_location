from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np

from .candidate_io import Candidate, angle_delta, candidate_raw_json, normalize_angle


K_MIN_ICP_CORRESPONDENCES = 50


def _rotate_points(points: np.ndarray, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    out = np.empty_like(points, dtype=np.float64)
    out[:, 0] = c * points[:, 0] - s * points[:, 1]
    out[:, 1] = s * points[:, 0] + c * points[:, 1]
    return out


def _rotate_one(point: np.ndarray, yaw: float) -> np.ndarray:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return np.asarray([c * point[0] - s * point[1], s * point[0] + c * point[1]], dtype=np.float64)


def _transform_points(points: np.ndarray, pose: tuple[float, float, float]) -> np.ndarray:
    if points.size == 0:
        return np.empty((0, 2), dtype=np.float64)
    x, y, yaw = pose
    return _rotate_points(points, yaw) + np.asarray([x, y], dtype=np.float64)


def _finite_score(value: float) -> float:
    return value if math.isfinite(value) else 0.0


class BimVerifier:
    def __init__(self, bim_data_dir: Path | str, points_base: np.ndarray):
        self.bim_data_dir = Path(bim_data_dir)
        self.points_base = np.asarray(points_base, dtype=np.float64)
        if self.points_base.ndim != 2 or self.points_base.shape[1] != 2:
            raise ValueError("points_base must have shape Nx2")

        self.max_correspondence_m = 0.50
        self.inlier_dist_m = 0.18
        self.icp_grid_cell_m = 0.50
        self.convergence_xy_m = 1.0e-4
        self.convergence_yaw_rad = 1.0e-4

        self._load_occ()
        self._load_dist()
        self._load_l_map()
        self._build_line_grid()

    def _load_occ(self) -> None:
        self.g_occ = np.load(self.bim_data_dir / "G_occ.npy")
        with (self.bim_data_dir / "G_occ_meta.json").open("r") as f:
            meta = json.load(f)
        self.occ_resolution = float(meta["resolution"])
        self.occ_origin = np.asarray(meta["origin"], dtype=np.float64)
        self.occ_height = int(self.g_occ.shape[0])
        self.occ_width = int(self.g_occ.shape[1])

    def _load_dist(self) -> None:
        archive = np.load(self.bim_data_dir / "G_dist.npz")
        self.g_dist = np.asarray(archive["dist_m"], dtype=np.float64)
        self.dist_origin = np.asarray(archive["origin"], dtype=np.float64)
        self.dist_resolution = float(np.asarray(archive["resolution"]).reshape(-1)[0])
        self.dist_height = int(self.g_dist.shape[0])
        self.dist_width = int(self.g_dist.shape[1])

    def _load_l_map(self) -> None:
        archive = np.load(self.bim_data_dir / "L_map.npz")
        p1 = np.asarray(archive["p1"], dtype=np.float64)
        p2 = np.asarray(archive["p2"], dtype=np.float64)
        valid_p1: list[np.ndarray] = []
        valid_p2: list[np.ndarray] = []
        normals: list[np.ndarray] = []
        lengths: list[float] = []
        for a, b in zip(p1, p2):
            d = b - a
            length = float(np.linalg.norm(d))
            if length <= np.finfo(float).eps:
                continue
            valid_p1.append(a)
            valid_p2.append(b)
            normals.append(np.asarray([-d[1], d[0]], dtype=np.float64) / length)
            lengths.append(length)
        if not valid_p1:
            raise ValueError("L_map contains no valid wall segments")
        self.line_p1 = np.vstack(valid_p1)
        self.line_p2 = np.vstack(valid_p2)
        self.line_normals = np.vstack(normals)
        self.line_lengths = np.asarray(lengths, dtype=np.float64)

    @staticmethod
    def _grid_index(value: float, cell_m: float) -> int:
        return int(math.floor(value / cell_m))

    def _cells_for_segment(self, p1: np.ndarray, p2: np.ndarray) -> list[tuple[int, int]]:
        cell_m = self.icp_grid_cell_m
        ix = self._grid_index(float(p1[0]), cell_m)
        iy = self._grid_index(float(p1[1]), cell_m)
        ix_end = self._grid_index(float(p2[0]), cell_m)
        iy_end = self._grid_index(float(p2[1]), cell_m)
        cells = [(ix, iy)]

        dx = float(p2[0] - p1[0])
        dy = float(p2[1] - p1[1])
        step_x = 1 if dx > 0.0 else (-1 if dx < 0.0 else 0)
        step_y = 1 if dy > 0.0 else (-1 if dy < 0.0 else 0)
        inf = float("inf")
        t_delta_x = inf if step_x == 0 else abs(cell_m / dx)
        t_delta_y = inf if step_y == 0 else abs(cell_m / dy)

        next_x_boundary = (float(ix) + 1.0) * cell_m if step_x > 0 else float(ix) * cell_m
        next_y_boundary = (float(iy) + 1.0) * cell_m if step_y > 0 else float(iy) * cell_m
        t_max_x = inf if step_x == 0 else (next_x_boundary - float(p1[0])) / dx
        t_max_y = inf if step_y == 0 else (next_y_boundary - float(p1[1])) / dy

        guard = 0
        while (ix != ix_end or iy != iy_end) and guard < 10000:
            guard += 1
            if t_max_x < t_max_y:
                ix += step_x
                t_max_x += t_delta_x
            else:
                iy += step_y
                t_max_y += t_delta_y
            if not cells or cells[-1] != (ix, iy):
                cells.append((ix, iy))
        return cells

    def _build_line_grid(self) -> None:
        self.line_grid: dict[tuple[int, int], list[int]] = {}
        for idx, (p1, p2) in enumerate(zip(self.line_p1, self.line_p2)):
            for cell in self._cells_for_segment(p1, p2):
                bucket = self.line_grid.setdefault(cell, [])
                if idx not in bucket:
                    bucket.append(idx)

    def origin_valid(self, x: float, y: float) -> bool:
        if self.occ_resolution <= 0.0:
            return False
        col = int(math.floor((x - float(self.occ_origin[0])) / self.occ_resolution))
        row = int(math.floor((y - float(self.occ_origin[1])) / self.occ_resolution))
        if row < 0 or col < 0 or row >= self.occ_height or col >= self.occ_width:
            return False
        # The fusion verifier follows the task definition: valid means in range and not occupied.
        return int(self.g_occ[row, col]) != 1

    def query_dist(self, points_map: np.ndarray) -> np.ndarray:
        if points_map.size == 0:
            return np.empty((0,), dtype=np.float64)
        cols = np.floor((points_map[:, 0] - float(self.dist_origin[0])) / self.dist_resolution).astype(np.int64)
        rows = np.floor((points_map[:, 1] - float(self.dist_origin[1])) / self.dist_resolution).astype(np.int64)
        valid = (rows >= 0) & (cols >= 0) & (rows < self.dist_height) & (cols < self.dist_width)
        dists = np.full((points_map.shape[0],), float("inf"), dtype=np.float64)
        dists[valid] = self.g_dist[rows[valid], cols[valid]]
        return dists

    def wall_alignment(self, pose: tuple[float, float, float]) -> dict[str, Any]:
        sampled = int(self.points_base.shape[0])
        if sampled == 0:
            return {
                "wall_inlier_ratio": 0.0,
                "mean_residual": float("inf"),
                "sampled_points": 0,
                "inliers": 0,
            }
        points_map = _transform_points(self.points_base, pose)
        dists = self.query_dist(points_map)
        inlier_mask = dists < self.inlier_dist_m
        inliers = int(np.count_nonzero(inlier_mask))
        mean_residual = float(np.mean(dists[inlier_mask])) if inliers > 0 else float("inf")
        return {
            "wall_inlier_ratio": float(inliers) / float(sampled),
            "mean_residual": mean_residual,
            "sampled_points": sampled,
            "inliers": inliers,
        }

    def _nearest_line(self, point: np.ndarray) -> tuple[int, float] | None:
        ix = self._grid_index(float(point[0]), self.icp_grid_cell_m)
        iy = self._grid_index(float(point[1]), self.icp_grid_cell_m)
        candidates: list[int] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                candidates.extend(self.line_grid.get((ix + dx, iy + dy), []))
        if not candidates:
            return None
        candidates = sorted(set(candidates))

        selected = -1
        selected_signed = 0.0
        best_abs = float("inf")
        for idx in candidates:
            signed = float(np.dot(self.line_normals[idx], point - self.line_p1[idx]))
            abs_distance = abs(signed)
            if abs_distance < best_abs:
                best_abs = abs_distance
                selected = idx
                selected_signed = signed
        if selected < 0 or best_abs > self.max_correspondence_m:
            return None
        return selected, selected_signed

    def _build_icp_system(self, pose: tuple[float, float, float]) -> dict[str, Any]:
        x, y, yaw = pose
        hessian = np.zeros((3, 3), dtype=np.float64)
        gradient = np.zeros((3,), dtype=np.float64)
        abs_residuals: list[float] = []
        sum_sq_residual = 0.0

        for p_lidar in self.points_base:
            p_map = _rotate_one(p_lidar, yaw) + np.asarray([x, y], dtype=np.float64)
            nearest = self._nearest_line(p_map)
            if nearest is None:
                continue
            line_index, residual = nearest
            yaw_term = _rotate_one(p_lidar, yaw + math.pi * 0.5)
            jacobian = np.asarray(
                [
                    self.line_normals[line_index, 0],
                    self.line_normals[line_index, 1],
                    float(np.dot(self.line_normals[line_index], yaw_term)),
                ],
                dtype=np.float64,
            )
            hessian += np.outer(jacobian, jacobian)
            gradient += jacobian * residual
            sum_sq_residual += residual * residual
            abs_residuals.append(abs(residual))

        correspondences = len(abs_residuals)
        mean_abs = float(np.mean(abs_residuals)) if correspondences > 0 else float("inf")
        return {
            "correspondences": correspondences,
            "mean_abs_residual": mean_abs,
            "sum_sq_residual": sum_sq_residual,
            "hessian": hessian,
            "gradient": gradient,
            "abs_residuals": abs_residuals,
        }

    def run_icp(
        self, initial_pose: tuple[float, float, float], max_iter: int = 10
    ) -> dict[str, Any]:
        pose = (float(initial_pose[0]), float(initial_pose[1]), normalize_angle(float(initial_pose[2])))
        result: dict[str, Any] = {
            "success": False,
            "pose": pose,
            "input_points": int(self.points_base.shape[0]),
            "correspondences": 0,
            "iterations": 0,
            "mean_abs_residual": float("inf"),
            "abs_residuals": [],
            "failure_reason": "",
        }
        if self.points_base.shape[0] == 0:
            result["failure_reason"] = "missing_verification_points"
            return result

        previous_mean = float("inf")
        for iteration in range(max_iter):
            stats = self._build_icp_system(pose)
            if stats["correspondences"] < K_MIN_ICP_CORRESPONDENCES:
                result.update(
                    {
                        "pose": pose,
                        "correspondences": stats["correspondences"],
                        "failure_reason": "icp_too_few_correspondences",
                    }
                )
                return result
            try:
                delta = np.linalg.solve(stats["hessian"], -stats["gradient"])
            except np.linalg.LinAlgError:
                result.update(
                    {
                        "pose": pose,
                        "correspondences": stats["correspondences"],
                        "failure_reason": "icp_singular",
                    }
                )
                return result
            if not np.all(np.isfinite(delta)):
                result.update(
                    {
                        "pose": pose,
                        "correspondences": stats["correspondences"],
                        "failure_reason": "icp_nonfinite_delta",
                    }
                )
                return result

            pose = (
                float(pose[0] + delta[0]),
                float(pose[1] + delta[1]),
                normalize_angle(float(pose[2] + delta[2])),
            )
            result["iterations"] = iteration + 1

            delta_converged = (
                math.hypot(float(delta[0]), float(delta[1])) < self.convergence_xy_m
                and abs(float(delta[2])) < self.convergence_yaw_rad
            )
            residual_converged = math.isfinite(previous_mean) and abs(
                previous_mean - stats["mean_abs_residual"]
            ) <= max(1.0e-12, abs(previous_mean) * 0.01)
            previous_mean = stats["mean_abs_residual"]
            if delta_converged or residual_converged:
                break

        final_stats = self._build_icp_system(pose)
        result.update(
            {
                "pose": pose,
                "correspondences": final_stats["correspondences"],
                "mean_abs_residual": final_stats["mean_abs_residual"],
                "abs_residuals": final_stats["abs_residuals"],
            }
        )
        if final_stats["correspondences"] < K_MIN_ICP_CORRESPONDENCES:
            result["failure_reason"] = "icp_too_few_correspondences"
            return result
        try:
            np.linalg.solve(final_stats["hessian"], np.eye(3, dtype=np.float64))
        except np.linalg.LinAlgError:
            result["failure_reason"] = "icp_singular"
            return result
        result["success"] = True
        return result

    def verify(self, candidate: Candidate) -> dict[str, Any]:
        initial_pose = (candidate.x, candidate.y, candidate.yaw_rad)
        origin_valid = self.origin_valid(candidate.x, candidate.y)
        initial_alignment = self.wall_alignment(initial_pose)
        icp = self.run_icp(initial_pose, max_iter=10)
        refined_pose = icp["pose"] if icp["success"] else initial_pose
        refined_alignment = self.wall_alignment(refined_pose)

        wall_inlier_ratio = float(refined_alignment["wall_inlier_ratio"])
        mean_residual = float(refined_alignment["mean_residual"])
        if math.isfinite(mean_residual):
            final_confidence = wall_inlier_ratio * math.exp(-mean_residual / 0.10)
        else:
            final_confidence = 0.0
        if candidate.source == "FUSED":
            final_confidence *= 1.2

        failures: list[str] = []
        if not origin_valid:
            failures.append("origin_invalid")
        if wall_inlier_ratio < 0.35:
            failures.append("wall_inlier_ratio")
        if not (mean_residual <= 0.18):
            failures.append("mean_residual")
        if not icp["success"] and failures:
            failures.append(str(icp["failure_reason"] or "icp_failed"))
        passes = not failures

        refined_x, refined_y, refined_yaw = refined_pose
        return {
            "rank": candidate.rank,
            "source": candidate.source,
            "x": candidate.x,
            "y": candidate.y,
            "yaw_rad": candidate.yaw_rad,
            "yaw_deg": math.degrees(candidate.yaw_rad),
            "refined_x": refined_x,
            "refined_y": refined_y,
            "refined_yaw_rad": refined_yaw,
            "refined_yaw_deg": math.degrees(refined_yaw),
            "source_score": candidate.source_score,
            "support_count": candidate.support_count,
            "support_coverage": candidate.support_coverage,
            "consistency_bonus": candidate.consistency_bonus,
            "origin_valid": int(origin_valid),
            "initial_wall_inlier_ratio": initial_alignment["wall_inlier_ratio"],
            "initial_mean_residual": initial_alignment["mean_residual"],
            "wall_inlier_ratio": wall_inlier_ratio,
            "mean_residual": mean_residual,
            "sampled_points": refined_alignment["sampled_points"],
            "inliers": refined_alignment["inliers"],
            "icp_success": int(bool(icp["success"])),
            "icp_iterations": icp["iterations"],
            "icp_correspondences": icp["correspondences"],
            "icp_mean_abs_residual": icp["mean_abs_residual"],
            "free_space_conflict": float("nan"),
            "final_confidence": final_confidence,
            "passes": int(passes),
            "failure_reason": ";".join(failures),
            "raw_fields_json": candidate_raw_json(candidate),
            "yaw_delta_icp_rad": angle_delta(refined_yaw, candidate.yaw_rad),
        }

