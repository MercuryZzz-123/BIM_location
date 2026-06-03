"""build_dist_field — compute G_dist from G_occ.

Inputs:
  output/G_occ.npy + output/G_occ_meta.json

Outputs:
  output/G_dist.npz

The distance transform is exact Euclidean distance in grid cells, converted to
meters. A pure Python/Numpy EDT is used because scipy.ndimage is ABI-broken in
the current NumPy 2 environment.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from . import io_utils


def _edt_1d_squared(f: np.ndarray) -> np.ndarray:
    """Felzenszwalb-Huttenlocher 1D squared distance transform."""
    n = int(f.shape[0])
    d = np.empty(n, dtype=np.float64)
    v = np.zeros(n, dtype=np.int32)
    z = np.empty(n + 1, dtype=np.float64)
    k = 0
    v[0] = 0
    z[0] = -np.inf
    z[1] = np.inf

    for q in range(1, n):
        while True:
            p = int(v[k])
            s = ((f[q] + q * q) - (f[p] + p * p)) / (2.0 * q - 2.0 * p)
            if s > z[k]:
                break
            k -= 1
        k += 1
        v[k] = q
        z[k] = s
        z[k + 1] = np.inf

    k = 0
    for q in range(n):
        while z[k + 1] < q:
            k += 1
        p = int(v[k])
        d[q] = (q - p) * (q - p) + f[p]
    return d


def edt_2d(mask: np.ndarray) -> np.ndarray:
    """Exact EDT where mask=True cells measure distance to nearest False cell."""
    if mask.ndim != 2:
        raise ValueError(f"Expected 2D mask, got shape {mask.shape}.")
    if not np.any(~mask):
        raise ValueError("Cannot compute distance field: no occupied cells found.")

    height, width = mask.shape
    inf = float(height * height + width * width + 1)
    f = np.where(mask, inf, 0.0).astype(np.float64)

    tmp = np.empty_like(f)
    for row in range(height):
        tmp[row, :] = _edt_1d_squared(f[row, :])

    dist2 = np.empty_like(f)
    for col in range(width):
        dist2[:, col] = _edt_1d_squared(tmp[:, col])

    return np.sqrt(dist2)


def compute_distance_field(
    g_occ: np.ndarray,
    resolution: float,
    occupied_value: int = 1,
    unknown_value: int = 255,
    unknown_as_free: bool = True,
) -> np.ndarray:
    """Return distance to nearest occupied cell in meters."""
    if resolution <= 0.0:
        raise ValueError("resolution must be positive.")
    if unknown_as_free:
        mask = g_occ != occupied_value
    else:
        mask = (g_occ != occupied_value) & (g_occ != unknown_value)
    dist_cells = edt_2d(mask)
    return (dist_cells * float(resolution)).astype(np.float32)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    cfg = io_utils.load_yaml(args.extraction)["g_dist"]
    out_dir = Path(paths["output_dir"])

    g_occ = io_utils.load_g_occ(out_dir / "G_occ.npy", out_dir / "G_occ_meta.json")
    unknown_as_free = str(cfg.get("unknown_treated_as", "free")).lower() == "free"
    dist_m = compute_distance_field(
        g_occ.grid,
        g_occ.resolution,
        occupied_value=int(cfg.get("occupied_value", 1)),
        unknown_value=255,
        unknown_as_free=unknown_as_free,
    )
    g_dist = io_utils.GDist(
        dist_m=dist_m,
        origin=g_occ.origin.astype(np.float32),
        resolution=float(g_occ.resolution),
    )

    out_path = out_dir / "G_dist.npz"
    io_utils.save_g_dist(out_path, g_dist)

    occupied_dist_max = float(dist_m[g_occ.grid == int(cfg.get("occupied_value", 1))].max())
    print(f"G_dist: shape={dist_m.shape} -> {out_path}")
    print(f"  resolution={g_occ.resolution:.3f} origin={g_occ.origin.round(6).tolist()}")
    print(f"  min={float(dist_m.min()):.6f} max={float(dist_m.max()):.6f} mean={float(dist_m.mean()):.6f}")
    print(f"  occupied max distance={occupied_dist_max:.6g}")


if __name__ == "__main__":
    main()
