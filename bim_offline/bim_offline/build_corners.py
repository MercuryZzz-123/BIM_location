"""build_corners — build C_map (2D corner points) from L_map.

Inputs:
  output/L_map.npz

Outputs:
  output/C_map.npz

Purpose:
  Convert wall line segments from L_map into merged corner points, and record
  which wall segments are incident to each corner.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import io_utils


@dataclass(frozen=True)
class Candidate:
    """A raw corner candidate before spatial merging.

    作用：
      记录一个候选角点的位置，以及它来自哪一条 L_map 墙线。

    输入：
      xy: 候选角点坐标，[2]，world xy，单位 m。
      wall_id: 关联的 L_map 行索引。
      source: 候选来源，"endpoint" 或 "intersection"。
    """

    xy: np.ndarray
    wall_id: int
    source: str


def main() -> None:
    """命令行入口。

    作用：
      读取 L_map.npz 和 c_map 配置，调用 build_c_map() 生成角点地图，
      并保存为 output/C_map.npz。
    """
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["c_map"]

    out_dir = Path(paths["output_dir"])
    l_map = io_utils.load_l_map(out_dir / "L_map.npz")
    c_map = build_c_map(l_map, cfg)

    out_path = out_dir / "C_map.npz"
    io_utils.save_c_map(out_path, c_map)
    print(f"C_map: {len(c_map)} corners -> {out_path}")


def segment_intersection(
    p1a: np.ndarray,
    p2a: np.ndarray,
    p1b: np.ndarray,
    p2b: np.ndarray,
    *,
    within_segment: bool = True,
    tol_a: float = 0.0,
    tol_b: float = 0.0,
    eps: float = 1e-9,
) -> tuple[np.ndarray, float, float] | None:
    """计算两条二维线段或直线的交点。

    作用：
      给定 A 段 p1a->p2a 和 B 段 p1b->p2b，求它们所在直线的交点。
      如果 within_segment=True，则只保留落在两个线段范围内的交点。

    输入：
      p1a, p2a: 第一条线段端点，[2]，单位 m。
      p1b, p2b: 第二条线段端点，[2]，单位 m。
      within_segment: 是否要求交点位于线段内部。
      tol_a, tol_b: 参数空间容差，允许交点略超出端点。
      eps: 平行判断阈值。

    输出：
      (xy, t_a, t_b) 或 None。
      xy 是交点坐标；t_a/t_b 是交点在线段参数方程中的位置。
    """
    a0 = np.asarray(p1a, dtype=np.float64)
    a1 = np.asarray(p2a, dtype=np.float64)
    b0 = np.asarray(p1b, dtype=np.float64)
    b1 = np.asarray(p2b, dtype=np.float64)

    d_a = a1 - a0
    d_b = b1 - b0
    cross = d_a[0] * d_b[1] - d_a[1] * d_b[0]
    if abs(float(cross)) < eps:
        return None

    diff = b0 - a0
    t_a = (diff[0] * d_b[1] - diff[1] * d_b[0]) / cross
    t_b = (diff[0] * d_a[1] - diff[1] * d_a[0]) / cross

    if within_segment:
        if not (-tol_a <= t_a <= 1.0 + tol_a):
            return None
        if not (-tol_b <= t_b <= 1.0 + tol_b):
            return None

    xy = a0 + t_a * d_a
    return xy.astype(np.float32), float(t_a), float(t_b)


def gather_candidates(l_map: io_utils.LMap, cfg: dict) -> list[Candidate]:
    """收集所有原始角点候选。

    作用：
      对每条墙线加入两个端点候选；再对每对墙线求交点，加入交点候选。

    输入：
      l_map: 上游生成的墙线地图。
      cfg: extraction.yaml 中的 c_map 配置。

    输出：
      list[Candidate]，尚未合并的候选角点。
    """
    p1 = l_map.p1
    p2 = l_map.p2
    length = l_map.length
    candidates: list[Candidate] = []

    for wall_id in range(len(l_map)):
        candidates.append(Candidate(p1[wall_id].copy(), wall_id, "endpoint"))
        candidates.append(Candidate(p2[wall_id].copy(), wall_id, "endpoint"))

    endpoint_extension = float(cfg["endpoint_extension_m"])
    within_segment = bool(cfg["intersection_within_segment"])

    for i in range(len(l_map)):
        for j in range(i + 1, len(l_map)):
            tol_i = endpoint_extension / max(float(length[i]), 1e-9)
            tol_j = endpoint_extension / max(float(length[j]), 1e-9)
            res = segment_intersection(
                p1[i],
                p2[i],
                p1[j],
                p2[j],
                within_segment=within_segment,
                tol_a=tol_i,
                tol_b=tol_j,
            )
            if res is None:
                continue

            xy, _, _ = res
            candidates.append(Candidate(xy, i, "intersection"))
            candidates.append(Candidate(xy.copy(), j, "intersection"))

    return candidates


def merge_candidates(
    candidates: list[Candidate],
    eps: float,
) -> tuple[np.ndarray, list[list[int]]]:
    """把距离接近的候选角点合并成最终角点。

    作用：
      使用二维网格哈希找出距离小于 eps 的候选点对，再用 Union-Find 合并。
      这样不依赖 SciPy，避免环境里的二进制版本问题。

    输入：
      candidates: gather_candidates() 产生的候选角点。
      eps: 合并半径，单位 m。

    输出：
      merged_xy: [M, 2]，每个合并簇的平均坐标。
      clusters: 长度 M 的列表，clusters[k] 是第 k 个角点包含的候选索引。
    """
    if not candidates:
        return np.zeros((0, 2), dtype=np.float32), []

    xys = np.asarray([c.xy for c in candidates], dtype=np.float32)
    parent = list(range(len(candidates)))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a: int, b: int) -> None:
        root_a = find(a)
        root_b = find(b)
        if root_a != root_b:
            parent[root_a] = root_b

    eps = float(eps)
    if eps > 0.0:
        eps2 = eps * eps
        cells: dict[tuple[int, int], list[int]] = defaultdict(list)
        for idx, xy in enumerate(xys):
            cell = (int(np.floor(xy[0] / eps)), int(np.floor(xy[1] / eps)))
            cells[cell].append(idx)

        for idx, xy in enumerate(xys):
            cx = int(np.floor(xy[0] / eps))
            cy = int(np.floor(xy[1] / eps))
            for nx in range(cx - 1, cx + 2):
                for ny in range(cy - 1, cy + 2):
                    for other_idx in cells.get((nx, ny), []):
                        if other_idx <= idx:
                            continue
                        delta = xys[other_idx] - xy
                        if float(delta @ delta) <= eps2:
                            union(idx, other_idx)

    groups: dict[int, list[int]] = defaultdict(list)
    for idx in range(len(candidates)):
        groups[find(idx)].append(idx)

    clusters = list(groups.values())
    merged_xy = np.asarray(
        [xys[cluster].mean(axis=0) for cluster in clusters],
        dtype=np.float32,
    )
    return merged_xy, clusters


def compute_incident_angles(
    candidates: list[Candidate],
    clusters: list[list[int]],
    merged_xy: np.ndarray,
    l_map: io_utils.LMap,
) -> tuple[list[list[int]], list[list[float]]]:
    """计算每个角点的入射墙和入射方向角。

    作用：
      对每个合并后的角点，统计它关联了哪些 L_map 墙线，并计算从角点
      指向该墙远端的方向角。

    输入：
      candidates: 原始候选角点。
      clusters: merge_candidates() 返回的候选索引簇。
      merged_xy: 合并后的角点坐标，[M, 2]，单位 m。
      l_map: 上游生成的墙线地图。

    输出：
      walls_per_corner: 每个角点关联的墙索引列表。
      angles_per_corner: 与 walls_per_corner 对齐的方向角列表，范围 [-pi, pi]。
    """
    walls_per_corner: list[list[int]] = []
    angles_per_corner: list[list[float]] = []

    for corner_id, candidate_ids in enumerate(clusters):
        c_xy = merged_xy[corner_id]
        wall_to_angle: dict[int, float] = {}

        for candidate_id in candidate_ids:
            wall_id = candidates[candidate_id].wall_id
            if wall_id in wall_to_angle:
                continue

            d1 = float(np.linalg.norm(l_map.p1[wall_id] - c_xy))
            d2 = float(np.linalg.norm(l_map.p2[wall_id] - c_xy))
            far = l_map.p2[wall_id] if d2 > d1 else l_map.p1[wall_id]
            angle = np.arctan2(far[1] - c_xy[1], far[0] - c_xy[0])
            wall_to_angle[wall_id] = float(angle)

        walls = sorted(wall_to_angle.keys())
        walls_per_corner.append(walls)
        angles_per_corner.append([wall_to_angle[wall_id] for wall_id in walls])

    return walls_per_corner, angles_per_corner


def classify_corner_type(num_incident_walls: int) -> int:
    """根据入射墙数量给角点分类。

    作用：
      生成 C_map.corner_type 字段。

    输入：
      num_incident_walls: 当前角点关联的不同墙线数量。

    输出：
      uint8 可表示的整数：
        1 = endpoint
        2 = corner
        3 = T-junction
        4 = cross or higher-order junction
    """
    if num_incident_walls <= 1:
        return 1
    if num_incident_walls == 2:
        return 2
    if num_incident_walls == 3:
        return 3
    return 4


def to_csr(
    walls_per_corner: list[list[int]],
    angles_per_corner: list[list[float]],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """把变长的入射墙列表打包成 CSR 格式。

    作用：
      C_map 中每个角点关联的墙数量不同，因此用 offsets + values 保存。

    输入：
      walls_per_corner: 每个角点的入射墙索引列表。
      angles_per_corner: 每个角点的入射墙方向角列表。

    输出：
      incident_walls_offsets: [M+1] int32。
      incident_walls: [K] int32。
      incident_angles: [K] float32。
    """
    if len(walls_per_corner) != len(angles_per_corner):
        raise ValueError("walls_per_corner and angles_per_corner length mismatch.")

    offsets = np.zeros(len(walls_per_corner) + 1, dtype=np.int32)
    for idx, walls in enumerate(walls_per_corner):
        if len(walls) != len(angles_per_corner[idx]):
            raise ValueError("Incident wall and angle count mismatch.")
        offsets[idx + 1] = offsets[idx] + len(walls)

    total = int(offsets[-1])
    if total == 0:
        return (
            offsets,
            np.zeros(0, dtype=np.int32),
            np.zeros(0, dtype=np.float32),
        )

    incident_walls = np.fromiter(
        (wall_id for walls in walls_per_corner for wall_id in walls),
        dtype=np.int32,
        count=total,
    )
    incident_angles = np.fromiter(
        (angle for angles in angles_per_corner for angle in angles),
        dtype=np.float32,
        count=total,
    )
    return offsets, incident_walls, incident_angles


def build_c_map(l_map: io_utils.LMap, cfg: dict) -> io_utils.CMap:
    """构建角点地图 C_map。

    作用：
      从 L_map 的墙线端点和两两交点生成候选角点，合并近邻候选，
      统计每个角点的入射墙，最后组装为 io_utils.CMap。

    输入：
      l_map: 上游生成的墙线地图。
      cfg: extraction.yaml 中的 c_map 配置。

    输出：
      io_utils.CMap，包含 xy、corner_type、incident_walls 和 incident_angles。
    """
    candidates = gather_candidates(l_map, cfg)
    merged_xy, clusters = merge_candidates(
        candidates,
        eps=float(cfg["corner_merge_eps_m"]),
    )
    if len(merged_xy) == 0:
        raise ValueError("No corner candidates were generated from L_map.")

    walls_per_corner, angles_per_corner = compute_incident_angles(
        candidates,
        clusters,
        merged_xy,
        l_map,
    )
    corner_type = np.asarray(
        [classify_corner_type(len(walls)) for walls in walls_per_corner],
        dtype=np.uint8,
    )
    offsets, incident_walls, incident_angles = to_csr(
        walls_per_corner,
        angles_per_corner,
    )

    print(
        f"  {len(l_map)} walls -> {len(candidates)} candidates "
        f"-> {len(merged_xy)} merged corners"
    )
    for type_id, label in ((1, "endpoint"), (2, "corner"), (3, "T"), (4, "cross")):
        print(f"  type {type_id} ({label}): {int(np.sum(corner_type == type_id))}")
    print(
        "  CSR check: "
        f"offsets[-1]={int(offsets[-1])} == len(incident_walls)={len(incident_walls)}"
    )

    return io_utils.CMap(
        xy=merged_xy.astype(np.float32),
        corner_type=corner_type,
        incident_walls_offsets=offsets.astype(np.int32),
        incident_walls=incident_walls.astype(np.int32),
        incident_angles=incident_angles.astype(np.float32),
    )


if __name__ == "__main__":
    main()
