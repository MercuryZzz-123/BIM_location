"""2D debug visualization for simulated scans."""

from __future__ import annotations

from pathlib import Path
import contextlib
import io
import math
import struct
import zlib

import numpy as np


def scan_to_map_xy(scan_xyz: np.ndarray, pose: tuple[float, float, float], sensor: dict) -> np.ndarray:
    x, y, yaw = pose
    c = math.cos(float(yaw))
    s = math.sin(float(yaw))
    rot = np.array([[c, -s], [s, c]], dtype=np.float32)
    scan_xy = np.asarray(scan_xyz, dtype=np.float32)[:, :2] @ rot.T
    scan_xy += np.array([x, y], dtype=np.float32)
    return scan_xy


def render_scan_overlay(
    m_sem_xyz: np.ndarray,
    scan_xyz: np.ndarray,
    pose: tuple[float, float, float],
    output_path: str,
    sensor: dict,
) -> str:
    """Render a top-down M_sem/scan/pose overlay to a PNG path."""

    output = Path(output_path)
    output.parent.mkdir(parents=True, exist_ok=True)
    scan_xy = scan_to_map_xy(scan_xyz, pose, sensor)

    if _render_with_matplotlib(m_sem_xyz, scan_xy, pose, output):
        return str(output)
    _render_with_png_writer(m_sem_xyz, scan_xy, pose, output)
    return str(output)


def _render_with_matplotlib(
    m_sem_xyz: np.ndarray,
    scan_xy: np.ndarray,
    pose: tuple[float, float, float],
    output: Path,
) -> bool:
    try:
        with contextlib.redirect_stderr(io.StringIO()):
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
    except Exception:
        return False

    bg = np.asarray(m_sem_xyz, dtype=np.float32)
    step = max(1, bg.shape[0] // 60000)
    fig, ax = plt.subplots(figsize=(10, 8), dpi=150)
    ax.scatter(bg[::step, 0], bg[::step, 1], s=0.3, c="#808080", alpha=0.10, linewidths=0)
    if scan_xy.size:
        ax.scatter(scan_xy[:, 0], scan_xy[:, 1], s=1.0, c="#d62728", alpha=0.85, linewidths=0)
    _draw_pose_matplotlib(ax, pose)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.2, linewidth=0.5)
    fig.tight_layout()
    fig.savefig(output)
    plt.close(fig)
    return True


def _draw_pose_matplotlib(ax, pose: tuple[float, float, float]) -> None:
    x, y, yaw = pose
    ax.scatter([x], [y], marker="x", s=60, c="#1f77b4", linewidths=1.5)
    ax.arrow(
        x,
        y,
        math.cos(float(yaw)),
        math.sin(float(yaw)),
        color="#1f77b4",
        width=0.025,
        head_width=0.28,
        length_includes_head=True,
    )


def _render_with_png_writer(
    m_sem_xyz: np.ndarray,
    scan_xy: np.ndarray,
    pose: tuple[float, float, float],
    output: Path,
) -> None:
    bg = np.asarray(m_sem_xyz, dtype=np.float32)[:, :2]
    points = bg
    if scan_xy.size:
        points = np.vstack([points, scan_xy])
    x, y, yaw = pose
    arrow_tip = np.array([[x + math.cos(float(yaw)), y + math.sin(float(yaw))]], dtype=np.float32)
    points = np.vstack([points, np.array([[x, y]], dtype=np.float32), arrow_tip])

    min_xy = points.min(axis=0)
    max_xy = points.max(axis=0)
    span = np.maximum(max_xy - min_xy, 1e-3)
    pad = np.maximum(span * 0.05, 1.0)
    min_xy -= pad
    max_xy += pad

    width = 1500
    height = 1100
    image = np.full((height, width, 3), 255, dtype=np.uint8)

    def to_px(xy: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        scale_x = (width - 1) / (max_xy[0] - min_xy[0])
        scale_y = (height - 1) / (max_xy[1] - min_xy[1])
        scale = min(scale_x, scale_y)
        draw_w = (max_xy[0] - min_xy[0]) * scale
        draw_h = (max_xy[1] - min_xy[1]) * scale
        offset_x = (width - draw_w) * 0.5
        offset_y = (height - draw_h) * 0.5
        px = np.rint((xy[:, 0] - min_xy[0]) * scale + offset_x).astype(np.int32)
        py = np.rint(height - 1 - ((xy[:, 1] - min_xy[1]) * scale + offset_y)).astype(np.int32)
        return px, py

    step = max(1, bg.shape[0] // 80000)
    _draw_points(image, *to_px(bg[::step]), color=np.array([160, 160, 160], dtype=np.uint8), alpha=0.18, radius=0)
    if scan_xy.size:
        _draw_points(image, *to_px(scan_xy), color=np.array([210, 30, 30], dtype=np.uint8), alpha=0.85, radius=1)

    origin_px = to_px(np.array([[x, y]], dtype=np.float32))
    tip_px = to_px(arrow_tip)
    ox = int(origin_px[0][0])
    oy = int(origin_px[1][0])
    tx = int(tip_px[0][0])
    ty = int(tip_px[1][0])
    _draw_line(image, ox - 8, oy - 8, ox + 8, oy + 8, np.array([20, 90, 210], dtype=np.uint8))
    _draw_line(image, ox - 8, oy + 8, ox + 8, oy - 8, np.array([20, 90, 210], dtype=np.uint8))
    _draw_line(image, ox, oy, tx, ty, np.array([20, 90, 210], dtype=np.uint8))
    _write_png(output, image)


def _draw_points(
    image: np.ndarray,
    px: np.ndarray,
    py: np.ndarray,
    color: np.ndarray,
    alpha: float,
    radius: int,
) -> None:
    height, width = image.shape[:2]
    valid = (px >= 0) & (px < width) & (py >= 0) & (py < height)
    px = px[valid]
    py = py[valid]
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            xx = np.clip(px + dx, 0, width - 1)
            yy = np.clip(py + dy, 0, height - 1)
            base = image[yy, xx].astype(np.float32)
            image[yy, xx] = (base * (1.0 - alpha) + color.astype(np.float32) * alpha).astype(np.uint8)


def _draw_line(image: np.ndarray, x0: int, y0: int, x1: int, y1: int, color: np.ndarray) -> None:
    height, width = image.shape[:2]
    dx = abs(x1 - x0)
    dy = -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    x = x0
    y = y0
    while True:
        if 0 <= x < width and 0 <= y < height:
            image[max(0, y - 1) : min(height, y + 2), max(0, x - 1) : min(width, x + 2)] = color
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


def _write_png(path: Path, image: np.ndarray) -> None:
    height, width = image.shape[:2]

    def chunk(name: bytes, data: bytes) -> bytes:
        return (
            struct.pack(">I", len(data))
            + name
            + data
            + struct.pack(">I", zlib.crc32(name + data) & 0xFFFFFFFF)
        )

    raw = b"".join(b"\x00" + image[row].tobytes() for row in range(height))
    png = [
        b"\x89PNG\r\n\x1a\n",
        chunk("IHDR".encode("ascii"), struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)),
        chunk("IDAT".encode("ascii"), zlib.compress(raw, level=6)),
        chunk("IEND".encode("ascii"), b""),
    ]
    path.write_bytes(b"".join(png))
