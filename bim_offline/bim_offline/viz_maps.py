"""viz_maps — PNG overlays and M1 report without matplotlib.

The system matplotlib build is ABI-incompatible with NumPy 2 in this
environment, so this module uses PIL + NumPy for deterministic acceptance
visuals.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from . import io_utils
from .build_occupancy import connected_components


OCC_COLORS = {
    0: (250, 250, 250),      # free
    1: (25, 25, 25),         # occupied
    255: (165, 165, 165),    # unknown
}

LABEL_COLORS = {
    "wall": (196, 56, 46),
    "column": (226, 140, 42),
    "floor": (110, 120, 132),
    "ceiling": (125, 103, 185),
    "door": (45, 118, 205),
    "slab_other": (135, 135, 135),
    "unknown": (80, 80, 80),
}

CORNER_COLORS = {
    1: (95, 95, 95),       # endpoint
    2: (35, 105, 215),     # corner
    3: (36, 145, 73),      # T
    4: (215, 40, 40),      # cross
}


def map_extent(g_occ: io_utils.GOcc) -> tuple[float, float, float, float]:
    height, width = g_occ.grid.shape
    x_min = float(g_occ.origin[0])
    y_min = float(g_occ.origin[1])
    return (
        x_min,
        x_min + width * float(g_occ.resolution),
        y_min,
        y_min + height * float(g_occ.resolution),
    )


def world_to_pixel(g_occ: io_utils.GOcc, xy: np.ndarray, scale: int = 1) -> np.ndarray:
    """World xy -> image pixel xy, with map y-up rendered into image y-down."""
    xy = np.asarray(xy, dtype=np.float64)
    height, _width = g_occ.grid.shape
    px = (xy[..., 0] - float(g_occ.origin[0])) / float(g_occ.resolution)
    py = (height - 1.0) - (xy[..., 1] - float(g_occ.origin[1])) / float(g_occ.resolution)
    return np.stack([px * scale, py * scale], axis=-1)


def occupancy_rgb(g_occ: io_utils.GOcc) -> np.ndarray:
    rgb = np.zeros((*g_occ.grid.shape, 3), dtype=np.uint8)
    for value, color in OCC_COLORS.items():
        rgb[g_occ.grid == value] = color
    return np.flipud(rgb)


def resize_nearest(image: Image.Image, scale: int) -> Image.Image:
    if scale == 1:
        return image
    return image.resize((image.width * scale, image.height * scale), Image.Resampling.NEAREST)


def base_occ_image(g_occ: io_utils.GOcc, scale: int = 4) -> Image.Image:
    return resize_nearest(Image.fromarray(occupancy_rgb(g_occ), mode="RGB"), scale)


def save_image(image: Image.Image, out_path: str | Path) -> None:
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    image.save(out_path)


def plot_g_occ(g_occ: io_utils.GOcc, out_path, scale: int = 4) -> None:
    save_image(base_occ_image(g_occ, scale=scale), out_path)


def plot_l_map_over_g_occ(g_occ: io_utils.GOcc, l_map: io_utils.LMap, out_path, scale: int = 4) -> None:
    image = base_occ_image(g_occ, scale=scale)
    draw = ImageDraw.Draw(image)
    for p1, p2 in zip(l_map.p1, l_map.p2):
        p = world_to_pixel(g_occ, np.stack([p1, p2]), scale=scale)
        draw.line([tuple(p[0]), tuple(p[1])], fill=(225, 35, 35), width=max(2, scale))
    save_image(image, out_path)


def plot_c_map(
    g_occ: io_utils.GOcc,
    l_map: io_utils.LMap,
    c_map: io_utils.CMap,
    out_path,
    scale: int = 4,
) -> None:
    image = base_occ_image(g_occ, scale=scale)
    draw = ImageDraw.Draw(image)
    for p1, p2 in zip(l_map.p1, l_map.p2):
        p = world_to_pixel(g_occ, np.stack([p1, p2]), scale=scale)
        draw.line([tuple(p[0]), tuple(p[1])], fill=(190, 75, 75), width=max(1, scale // 2))

    radius = max(4, scale + 2)
    pixels = world_to_pixel(g_occ, c_map.xy, scale=scale)
    for point, corner_type in zip(pixels, c_map.corner_type):
        color = CORNER_COLORS.get(int(corner_type), CORNER_COLORS[4])
        x, y = float(point[0]), float(point[1])
        draw.ellipse((x - radius, y - radius, x + radius, y + radius), fill=color, outline=(255, 255, 255), width=1)
    save_image(image, out_path)


def jet_colormap(values: np.ndarray) -> np.ndarray:
    """Small jet-like colormap, input in [0, 1]."""
    x = np.clip(values, 0.0, 1.0)
    r = np.clip(1.5 - np.abs(4.0 * x - 3.0), 0.0, 1.0)
    g = np.clip(1.5 - np.abs(4.0 * x - 2.0), 0.0, 1.0)
    b = np.clip(1.5 - np.abs(4.0 * x - 1.0), 0.0, 1.0)
    return np.stack([r, g, b], axis=-1)


def plot_g_dist(g_dist: io_utils.GDist, out_path, scale: int = 4) -> None:
    max_dist = max(float(np.nanmax(g_dist.dist_m)), 1e-6)
    normalized = np.flipud(g_dist.dist_m.astype(np.float32) / max_dist)
    rgb = (jet_colormap(normalized) * 255.0).astype(np.uint8)
    image = resize_nearest(Image.fromarray(rgb, mode="RGB"), scale)
    save_image(image, out_path)


def plot_m_sem_topdown(
    m_sem: dict[str, np.ndarray],
    g_occ: io_utils.GOcc,
    out_path,
    scale: int = 4,
) -> None:
    rgb = occupancy_rgb(g_occ)
    xyz = m_sem["xyz"]
    labels = m_sem["label"]
    pixels = world_to_pixel(g_occ, xyz[:, :2], scale=1)
    px = np.rint(pixels[:, 0]).astype(np.int32)
    py = np.rint(pixels[:, 1]).astype(np.int32)
    height, width = g_occ.grid.shape
    inside = (px >= 0) & (px < width) & (py >= 0) & (py < height)
    px = px[inside]
    py = py[inside]
    labels = labels[inside]

    for label, color in LABEL_COLORS.items():
        mask = labels == label
        if np.any(mask):
            rgb[py[mask], px[mask]] = color

    image = resize_nearest(Image.fromarray(rgb, mode="RGB"), scale)
    save_image(image, out_path)


def add_title(image: Image.Image, title: str) -> Image.Image:
    font = ImageFont.load_default()
    bar_h = 26
    titled = Image.new("RGB", (image.width, image.height + bar_h), (245, 245, 245))
    titled.paste(image, (0, bar_h))
    draw = ImageDraw.Draw(titled)
    draw.text((8, 7), title, fill=(20, 20, 20), font=font)
    return titled


def make_summary_panel(lines: list[str], size: tuple[int, int]) -> Image.Image:
    image = Image.new("RGB", size, (250, 250, 250))
    draw = ImageDraw.Draw(image)
    font = ImageFont.load_default()
    y = 12
    for line in lines:
        draw.text((12, y), line, fill=(20, 20, 20), font=font)
        y += 18
        if y > size[1] - 20:
            break
    return image


def make_combined(
    image_paths: list[tuple[str, Path]],
    summary_lines: list[str],
    out_path: Path,
    tile_size: tuple[int, int] = (760, 610),
) -> None:
    tiles: list[Image.Image] = []
    for title, path in image_paths:
        image = Image.open(path).convert("RGB")
        image.thumbnail((tile_size[0], tile_size[1] - 26), Image.Resampling.BILINEAR)
        tile = Image.new("RGB", (tile_size[0], tile_size[1] - 26), (255, 255, 255))
        tile.paste(image, ((tile.width - image.width) // 2, (tile.height - image.height) // 2))
        tiles.append(add_title(tile, title))
    tiles.append(add_title(make_summary_panel(summary_lines, (tile_size[0], tile_size[1] - 26)), "M1 Summary"))

    combined = Image.new("RGB", (tile_size[0] * 3, tile_size[1] * 2), (238, 238, 238))
    for idx, tile in enumerate(tiles[:6]):
        row = idx // 3
        col = idx % 3
        combined.paste(tile, (col * tile_size[0], row * tile_size[1]))
    save_image(combined, out_path)


def cell_distance_for_world_points(g_dist: io_utils.GDist, xy: np.ndarray) -> np.ndarray:
    ij = np.empty((len(xy), 2), dtype=np.int32)
    ij[:, 1] = np.rint((xy[:, 0] - float(g_dist.origin[0])) / float(g_dist.resolution) - 0.5).astype(np.int32)
    ij[:, 0] = np.rint((xy[:, 1] - float(g_dist.origin[1])) / float(g_dist.resolution) - 0.5).astype(np.int32)
    height, width = g_dist.dist_m.shape
    inside = (ij[:, 0] >= 0) & (ij[:, 0] < height) & (ij[:, 1] >= 0) & (ij[:, 1] < width)
    distances = np.full(len(xy), np.nan, dtype=np.float32)
    distances[inside] = g_dist.dist_m[ij[inside, 0], ij[inside, 1]]
    return distances


def format_counts(values: np.ndarray) -> str:
    unique, counts = np.unique(values, return_counts=True)
    return ", ".join(f"{str(k)}={int(v)}" for k, v in zip(unique, counts))


def collect_report(products: dict[str, Any]) -> tuple[str, list[str], dict[str, Any]]:
    m_sem = products["m_sem"]
    g_occ: io_utils.GOcc = products["g_occ"]
    r_map = products["r_map"]
    l_map: io_utils.LMap = products["l_map"]
    c_map: io_utils.CMap = products["c_map"]
    d_map: io_utils.DMap = products["d_map"]
    d_index = products["d_index"]
    g_dist: io_utils.GDist = products["g_dist"]

    normal_norm = np.linalg.norm(m_sem["normals"], axis=1)
    occ_ratio = float((g_occ.grid == 1).mean())
    unknown_ratio = float((g_occ.grid == 255).mean())
    _free_labels, free_sizes = connected_components(g_occ.grid == 0)
    unique_hash_ratio = len(d_index["hash_to_triplets"]) / max(1, len(d_map))
    avg_collision = len(d_map) / max(1, len(d_index["hash_to_triplets"]))
    endpoint_xy = np.concatenate([l_map.p1, l_map.p2], axis=0)
    endpoint_dist = cell_distance_for_world_points(g_dist, endpoint_xy)
    endpoint_ratio = float(np.nanmean(endpoint_dist < 0.2))
    occupied_max = float(g_dist.dist_m[g_occ.grid == 1].max())

    checks = {
        "M_sem points >= 200k": int(m_sem["xyz"].shape[0]) >= 200_000,
        "M_sem labels include wall/floor/column/door": {"wall", "floor", "column", "door"} <= set(m_sem["label"].tolist()),
        "M_sem normal max error < 1e-3": float(np.max(np.abs(normal_norm - 1.0))) < 1e-3,
        "G_occ shape == (351, 451)": tuple(g_occ.grid.shape) == (351, 451),
        "G_occ occupied ratio in [0.05, 0.30]": 0.05 <= occ_ratio <= 0.30,
        "G_occ unknown ratio < 0.50": unknown_ratio < 0.50,
        "G_occ free components == 1": len(free_sizes) == 1,
        "L_map endpoint distance ratio > 0.90": endpoint_ratio > 0.90,
        "C_map CSR consistent": int(c_map.incident_walls_offsets[-1]) == len(c_map.incident_walls),
        "D_map unique hash ratio >= 0.70": unique_hash_ratio >= 0.70,
        "D_map avg collision < 5": avg_collision < 5.0,
        "G_dist occupied max == 0": occupied_max < 1e-6,
    }

    lines = [
        "=== M1 Report ===",
        "",
        "[M_sem]",
        f"  total points: {m_sem['xyz'].shape[0]}",
        f"  labels: {format_counts(m_sem['label'])}",
        f"  normal max error: {float(np.max(np.abs(normal_norm - 1.0))):.9f}",
        f"  z range: [{float(m_sem['xyz'][:, 2].min()):.6f}, {float(m_sem['xyz'][:, 2].max()):.6f}]",
        f"  xy bbox: x[{float(m_sem['xyz'][:, 0].min()):.6f}, {float(m_sem['xyz'][:, 0].max()):.6f}], "
        f"y[{float(m_sem['xyz'][:, 1].min()):.6f}, {float(m_sem['xyz'][:, 1].max()):.6f}]",
        "",
        "[G_occ]",
        f"  shape: {g_occ.grid.shape[0]} x {g_occ.grid.shape[1]}",
        f"  resolution: {g_occ.resolution:.6f} m",
        f"  origin: [{float(g_occ.origin[0]):.6f}, {float(g_occ.origin[1]):.6f}]",
        f"  occupied: {occ_ratio * 100:.3f}% / unknown: {unknown_ratio * 100:.3f}% / free: {float((g_occ.grid == 0).mean()) * 100:.3f}%",
        f"  free components: {len(free_sizes)}",
        "",
        "[R_map]",
        f"  rooms: {len(r_map['rooms'])}",
        f"  doors: {len(r_map['doors'])}",
        f"  door connects: {format_counts(np.asarray([len(d['connects']) for d in r_map['doors']], dtype=np.int32))}",
        "",
        "[L_map]",
        f"  segments: {len(l_map)}",
        f"  length: min={float(l_map.length.min()):.6f}, mean={float(l_map.length.mean()):.6f}, max={float(l_map.length.max()):.6f}",
        f"  thickness: median={float(np.median(l_map.thickness)):.6f}, range=[{float(l_map.thickness.min()):.6f}, {float(l_map.thickness.max()):.6f}]",
        f"  endpoints within 0.2m occupied: {endpoint_ratio * 100:.3f}%",
        "",
        "[C_map]",
        f"  corners: {len(c_map)}",
        f"  corner_type: {format_counts(c_map.corner_type)}",
        f"  CSR: offsets[-1]={int(c_map.incident_walls_offsets[-1])}, incident_walls={len(c_map.incident_walls)}",
        "",
        "[D_map]",
        f"  triplets: {len(d_map)}",
        f"  unique hashes: {len(d_index['hash_to_triplets'])}",
        f"  unique hash ratio: {unique_hash_ratio:.6f}",
        f"  avg collisions: {avg_collision:.6f}",
        f"  perimeter: min={float(d_map.perimeter.min()):.6f}, max={float(d_map.perimeter.max()):.6f}",
        "",
        "[G_dist]",
        f"  shape: {g_dist.dist_m.shape[0]} x {g_dist.dist_m.shape[1]}",
        f"  max distance: {float(g_dist.dist_m.max()):.6f} m",
        f"  mean distance: {float(g_dist.dist_m.mean()):.6f} m",
        f"  occupied max value: {occupied_max:.9f}",
        "",
        "[Checks]",
    ]
    for name, ok in checks.items():
        lines.append(f"  [{'OK' if ok else 'FAIL'}] {name}")

    summary = [
        f"M_sem: {m_sem['xyz'].shape[0]} pts",
        f"G_occ: {g_occ.grid.shape[0]}x{g_occ.grid.shape[1]}, occ {occ_ratio * 100:.2f}%",
        f"R_map: {len(r_map['rooms'])} rooms, {len(r_map['doors'])} doors",
        f"L_map: {len(l_map)} segments",
        f"C_map: {len(c_map)} corners",
        f"D_map: {len(d_map)} triplets",
        f"unique hash ratio: {unique_hash_ratio:.3f}",
        f"G_dist max: {float(g_dist.dist_m.max()):.3f} m",
        f"Checks: {sum(checks.values())}/{len(checks)} OK",
    ]
    return "\n".join(lines) + "\n", summary, checks


def write_acceptance_report(products: dict, out_path) -> None:
    report_text, _summary, _checks = collect_report(products)
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    Path(out_path).write_text(report_text, encoding="utf-8")


def load_products(paths: dict, extraction: dict) -> dict[str, Any]:
    out_dir = Path(paths["output_dir"])
    return {
        "m_sem": io_utils.load_m_sem(out_dir / "M_sem.npz"),
        "g_occ": io_utils.load_g_occ(out_dir / "G_occ.npy", out_dir / "G_occ_meta.json"),
        "r_map": io_utils.load_json(out_dir / "R_map.json"),
        "l_map": io_utils.load_l_map(out_dir / "L_map.npz"),
        "c_map": io_utils.load_c_map(out_dir / "C_map.npz"),
        "d_map": io_utils.load_d_map(out_dir / "D_map.npz"),
        "d_index": io_utils.load_json(out_dir / "D_map_index.json"),
        "g_dist": io_utils.load_g_dist(out_dir / "G_dist.npz"),
        "viz_cfg": extraction["viz"],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default="configs/bim_paths.yaml")
    parser.add_argument("--extraction", default="configs/extraction.yaml")
    args = parser.parse_args()

    paths = io_utils.load_yaml(args.config)
    extraction = io_utils.load_yaml(args.extraction)
    products = load_products(paths, extraction)
    save_dir = Path(extraction["viz"]["save_dir"])
    save_dir.mkdir(parents=True, exist_ok=True)

    scale = 4
    plot_g_occ(products["g_occ"], save_dir / "01_g_occ.png", scale=scale)
    plot_l_map_over_g_occ(products["g_occ"], products["l_map"], save_dir / "02_l_map_over_g_occ.png", scale=scale)
    plot_c_map(products["g_occ"], products["l_map"], products["c_map"], save_dir / "03_c_map_over_l_map.png", scale=scale)
    plot_g_dist(products["g_dist"], save_dir / "04_g_dist.png", scale=scale)
    plot_m_sem_topdown(products["m_sem"], products["g_occ"], save_dir / "05_m_sem_topdown.png", scale=scale)

    report_text, summary_lines, checks = collect_report(products)
    (save_dir / "report.txt").write_text(report_text, encoding="utf-8")
    make_combined(
        [
            ("G_occ", save_dir / "01_g_occ.png"),
            ("L_map over G_occ", save_dir / "02_l_map_over_g_occ.png"),
            ("C_map over L_map", save_dir / "03_c_map_over_l_map.png"),
            ("G_dist", save_dir / "04_g_dist.png"),
            ("M_sem topdown", save_dir / "05_m_sem_topdown.png"),
        ],
        summary_lines,
        save_dir / "06_combined.png",
    )

    ok_count = sum(bool(v) for v in checks.values())
    print(f"viz output -> {save_dir}")
    print(f"  wrote 01_g_occ.png ... 06_combined.png and report.txt")
    print(f"  checks: {ok_count}/{len(checks)} OK")
    if ok_count != len(checks):
        failed = [name for name, ok in checks.items() if not ok]
        print(f"  failed checks: {failed}")


if __name__ == "__main__":
    main()
