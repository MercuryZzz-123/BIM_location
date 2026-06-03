"""Multi-frame raycast scan windows."""

from __future__ import annotations

import time

from .raycast import simulate_scan
from .sensor_model import MID360


def simulate_window(
    pose: tuple[float, float, float],
    duration_s: float,
    m_sem_xyz,
    m_sem_normals,
    sensor: dict = MID360,
    seed: int | None = None,
) -> list[dict]:
    """Simulate a static multi-frame scan window."""

    frame_hz = float(sensor["frame_hz"])
    num_frames = int(round(float(duration_s) * frame_hz))
    period_ns = int(round(1_000_000_000 / frame_hz))
    start_ns = int(time.time() * 1_000_000_000)

    scans: list[dict] = []
    for frame_idx in range(num_frames):
        frame_seed = None if seed is None else int(seed) + frame_idx
        scan = simulate_scan(pose, m_sem_xyz, m_sem_normals, sensor=sensor, seed=frame_seed)
        scan["stamp_ns"] = start_ns + frame_idx * period_ns
        scans.append(scan)
    return scans
