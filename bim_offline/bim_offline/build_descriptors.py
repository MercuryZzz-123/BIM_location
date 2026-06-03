"""build_descriptors — build D_map (corner triplet geometric descriptors).

Inputs:  output/C_map.npz
Outputs: output/D_map.npz + output/D_map_index.json  (see INTERFACES.md §6)

Strategy:
  1. Enumerate triplets:
       - If extraction.yaml::d_map.knn_for_triplets > 0, for each corner take
         its K nearest neighbors and form triplets within that neighborhood.
       - Else enumerate all C(M, 3) triplets (only feasible for M ≲ 200).
  2. For each triplet (i, j, k):
       - side_lengths = sorted([|ij|, |jk|, |ik|])  (ascending)
       - perimeter = sum(side_lengths); drop if outside [min_perim, max_perim]
       - hash = pack quantized side_lengths into uint64 (see helper)
  3. Build an inverted index hash → [triplet_id, ...] for M2 fast lookup.
  4. Report unique_hash_ratio = len(hash_to_triplets) / total_triplets.
     Target ≥ 0.7; if lower, decrease bin_size_m or extend hash with angles.

Hash layout (side_lengths_only_v1):
  Let q_i = round(side_lengths[i] / bin_size_m), clipped to 21 bits.
  hash = (q0 << 42) | (q1 << 21) | q2
"""

from __future__ import annotations

import argparse
import itertools
import time
import warnings
from collections import defaultdict
from pathlib import Path

import numpy as np

from . import io_utils


def enumerate_triplets_knn(xy: np.ndarray, k: int) -> np.ndarray:
    """For each corner, build triplets with its k nearest neighbors.

    Returns [T, 3] int32 with sorted (i < j < k) to avoid duplicates.
    """
    num_corners = int(xy.shape[0])
    if num_corners < 3:
        return np.zeros((0, 3), dtype=np.int32)
    if k < 2:
        raise ValueError("knn_for_triplets must be >= 2 when KNN mode is used.")

    neighbor_count = min(k, num_corners - 1)
    xy64 = xy.astype(np.float64, copy=False)
    diff = xy64[:, None, :] - xy64[None, :, :]
    dist2 = np.einsum("ijk,ijk->ij", diff, diff)
    np.fill_diagonal(dist2, np.inf)

    nbrs = np.argpartition(dist2, kth=neighbor_count - 1, axis=1)[:, :neighbor_count]
    nbr_d2 = np.take_along_axis(dist2, nbrs, axis=1)
    order = np.argsort(nbr_d2, axis=1, kind="mergesort")
    nbrs = np.take_along_axis(nbrs, order, axis=1)

    triplet_set: set[tuple[int, int, int]] = set()
    for center_idx in range(num_corners):
        neighbors = [int(n) for n in nbrs[center_idx] if int(n) != center_idx]
        for j, k_idx in itertools.combinations(neighbors, 2):
            triplet_set.add(tuple(sorted((center_idx, j, k_idx))))

    if not triplet_set:
        return np.zeros((0, 3), dtype=np.int32)
    return np.asarray(sorted(triplet_set), dtype=np.int32)


def enumerate_triplets_full(num_corners: int) -> np.ndarray:
    """All C(M, 3) triplets. Only feasible for small M."""
    if num_corners < 3:
        return np.zeros((0, 3), dtype=np.int32)
    if num_corners > 200:
        warnings.warn(
            f"Full triplet enumeration for {num_corners} corners may be slow; "
            "prefer d_map.knn_for_triplets > 0.",
            RuntimeWarning,
        )
    return np.asarray(
        list(itertools.combinations(range(num_corners), 3)),
        dtype=np.int32,
    )


def triplet_geometry(xy: np.ndarray, triplets: np.ndarray) -> np.ndarray:
    """Return side_lengths [T, 3] ascending-sorted."""
    if triplets.size == 0:
        return np.zeros((0, 3), dtype=np.float32)

    p0 = xy[triplets[:, 0]].astype(np.float64, copy=False)
    p1 = xy[triplets[:, 1]].astype(np.float64, copy=False)
    p2 = xy[triplets[:, 2]].astype(np.float64, copy=False)
    sides = np.stack(
        [
            np.linalg.norm(p1 - p0, axis=1),
            np.linalg.norm(p2 - p1, axis=1),
            np.linalg.norm(p2 - p0, axis=1),
        ],
        axis=1,
    )
    sides.sort(axis=1)
    return sides.astype(np.float32)


def quantize_and_hash(side_lengths: np.ndarray, bin_size_m: float) -> np.ndarray:
    """Pack quantized side lengths into uint64 per the v1 scheme."""
    if bin_size_m <= 0.0:
        raise ValueError("d_map.bin_size_m must be positive.")
    if side_lengths.size == 0:
        return np.zeros(0, dtype=np.uint64)

    max_21bit = (1 << 21) - 1
    q = np.rint(side_lengths.astype(np.float64) / float(bin_size_m))
    q = np.clip(q, 0, max_21bit).astype(np.uint64)
    return (q[:, 0] << np.uint64(42)) | (q[:, 1] << np.uint64(21)) | q[:, 2]


def build_inverted_index(hashes: np.ndarray) -> dict[str, list[int]]:
    """hash → list of triplet indices. JSON-serializable (str keys)."""
    index: dict[str, list[int]] = defaultdict(list)
    for triplet_id, hash_value in enumerate(hashes):
        index[str(int(hash_value))].append(int(triplet_id))
    return dict(index)


def select_triplets(xy: np.ndarray, cfg: dict) -> np.ndarray:
    """Choose KNN or full enumeration according to extraction.yaml::d_map."""
    knn = int(cfg.get("knn_for_triplets", 0))
    if knn > 0:
        return enumerate_triplets_knn(xy, knn)
    return enumerate_triplets_full(int(xy.shape[0]))


def filter_by_perimeter(
    triplets: np.ndarray,
    side_lengths: np.ndarray,
    *,
    min_perimeter_m: float,
    max_perimeter_m: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Apply the descriptor perimeter gate and return filtered arrays."""
    perimeter = side_lengths.sum(axis=1, dtype=np.float64).astype(np.float32)
    mask = (perimeter >= min_perimeter_m) & (perimeter <= max_perimeter_m)
    return triplets[mask], side_lengths[mask], perimeter[mask]


def default_wall_angles(num_triplets: int) -> np.ndarray:
    """Return the optional wall_angles field for side_lengths_only_v1."""
    return np.zeros((num_triplets, 3), dtype=np.float32)


def build_d_map(c_map: io_utils.CMap, cfg: dict) -> tuple[io_utils.DMap, dict[str, list[int]]]:
    """Build D_map descriptors and the hash inverted index."""
    xy = c_map.xy.astype(np.float32, copy=False)
    if xy.ndim != 2 or xy.shape[1] != 2:
        raise ValueError(f"C_map.xy must have shape [M, 2], got {xy.shape}.")

    raw_triplets = select_triplets(xy, cfg)
    raw_side_lengths = triplet_geometry(xy, raw_triplets)
    triplets, side_lengths, perimeter = filter_by_perimeter(
        raw_triplets,
        raw_side_lengths,
        min_perimeter_m=float(cfg["min_triangle_perimeter_m"]),
        max_perimeter_m=float(cfg["max_triangle_perimeter_m"]),
    )
    hashes = quantize_and_hash(side_lengths, float(cfg["bin_size_m"]))
    inverted_index = build_inverted_index(hashes)

    d_map = io_utils.DMap(
        triplet=triplets.astype(np.int32),
        side_lengths=side_lengths.astype(np.float32),
        wall_angles=default_wall_angles(len(triplets)),
        perimeter=perimeter.astype(np.float32),
        hash=hashes.astype(np.uint64),
    )

    print(f"  corners: {len(c_map)}")
    print(f"  raw triplets: {len(raw_triplets)}")
    print(
        "  perimeter filter: "
        f"{len(triplets)} kept in "
        f"[{float(cfg['min_triangle_perimeter_m']):.2f}, "
        f"{float(cfg['max_triangle_perimeter_m']):.2f}] m"
    )
    if len(d_map) == 0:
        warnings.warn("D_map has zero triplets after filtering.", RuntimeWarning)
    else:
        unique_hash_ratio = len(inverted_index) / len(d_map)
        avg_collision = len(d_map) / len(inverted_index)
        print(f"  unique hash ratio: {unique_hash_ratio:.3f}")
        print(f"  average collision count: {avg_collision:.3f}")
        if unique_hash_ratio < 0.7:
            warnings.warn(
                "Unique hash ratio below 0.7; consider decreasing "
                "d_map.bin_size_m or extending the hash.",
                RuntimeWarning,
            )

    return d_map, inverted_index


def make_index_json(
    cfg: dict,
    d_map: io_utils.DMap,
    inverted_index: dict[str, list[int]],
) -> dict:
    """Assemble D_map_index.json metadata and inverted lists."""
    total = len(d_map)
    unique_hash_ratio = (len(inverted_index) / total) if total else 0.0
    avg_collision = (total / len(inverted_index)) if inverted_index else 0.0
    return {
        "bin_size_m": float(cfg["bin_size_m"]),
        "hash_strategy": str(cfg["hash_strategy"]),
        "hash_to_triplets": inverted_index,
        "unique_hash_ratio": float(unique_hash_ratio),
        "avg_collision_count": float(avg_collision),
        "total_triplets": int(total),
    }


def time_hash_lookup(inverted_index: dict[str, list[int]], sample_count: int = 1000) -> float:
    """Return average dict lookup time in milliseconds for sampled hashes."""
    if not inverted_index:
        return 0.0

    keys = list(inverted_index.keys())
    repeats = min(sample_count, len(keys))
    sampled_keys = keys[:repeats]
    start = time.perf_counter()
    for key in sampled_keys:
        _ = inverted_index.get(key)
    elapsed_s = time.perf_counter() - start
    return (elapsed_s / repeats) * 1000.0


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["d_map"]

    if cfg.get("hash_strategy") != "side_lengths_only_v1":
        raise ValueError(
            f"Unsupported d_map.hash_strategy={cfg.get('hash_strategy')!r}; "
            "expected 'side_lengths_only_v1'."
        )

    out_dir = Path(paths["output_dir"])
    c_map = io_utils.load_c_map(out_dir / "C_map.npz")
    d_map, inverted_index = build_d_map(c_map, cfg)

    d_map_path = out_dir / "D_map.npz"
    index_path = out_dir / "D_map_index.json"
    io_utils.save_d_map(d_map_path, d_map)
    io_utils.save_json(index_path, make_index_json(cfg, d_map, inverted_index))

    print(f"  lookup time: {time_hash_lookup(inverted_index):.6f} ms/query")
    print(f"D_map: {len(d_map)} triplets -> {d_map_path}")
    print(f"D_map index: {len(inverted_index)} hashes -> {index_path}")


if __name__ == "__main__":
    main()
